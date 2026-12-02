# Support for logging periodic statistics
#
# Copyright (C) 2018-2021  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import os
import time

from .danger_options import get_danger_options


def _stats_cb_token(name, label=""):
    tok = "_".join(name.split()).replace("=", "_")
    if label:
        verbs = ">".join(
            part.split()[0] for part in label.split(" > ") if part.split()
        )
        if verbs:
            tok = "%s[%s]" % (tok, verbs.replace("=", "_"))
    return tok


class PrinterSysStats:
    def __init__(self, config):
        printer = config.get_printer()
        self.reactor = printer.get_reactor()
        self.last_process_time = self.total_process_time = 0.0
        self.last_thread_time = time.thread_time()
        self.last_mono_time = None
        self.last_load_avg = 0.0
        self.last_mem_avail = 0
        self.last_cpu_stats = None
        self.mem_file = None
        try:
            self.mem_file = open("/proc/meminfo", "r")
        except:
            pass
        self.stat_fd = None
        try:
            self.stat_fd = os.open("/proc/stat", os.O_RDONLY)
        except OSError:
            pass
        printer.register_event_handler("klippy:disconnect", self._disconnect)

    def _disconnect(self):
        if self.mem_file is not None:
            self.mem_file.close()
            self.mem_file = None
        if self.stat_fd is not None:
            os.close(self.stat_fd)
            self.stat_fd = None

    @staticmethod
    def _parse_proc_stat(data):
        nl = data.rfind("\n")
        if nl < 0:
            return {}
        cpus = {}
        for line in data[:nl].split("\n"):
            if not line.startswith("cpu"):
                if cpus:
                    break
                continue
            parts = line.split()
            if len(parts) < 8:
                continue
            try:
                vals = [int(v) for v in parts[1:8]]
            except ValueError:
                continue
            # user, nice, system, idle, iowait, irq, softirq
            idle, iowait, irq = vals[3], vals[4], vals[5] + vals[6]
            busy = vals[0] + vals[1] + vals[2] + irq
            cpus[parts[0]] = (busy, idle, irq, iowait)
        return cpus

    def _read_cpu_stats(self):
        if self.stat_fd is None:
            return ""
        try:
            data = os.pread(self.stat_fd, 1024, 0).decode("ascii", "ignore")
        except OSError:
            return ""
        cur = self._parse_proc_stat(data)
        prev = self.last_cpu_stats
        self.last_cpu_stats = cur
        if not cur or not prev:
            return ""
        cores = [k for k in cur if k != "cpu"]
        keys = (
            cores if 1 <= len(cores) <= 4 else (["cpu"] if "cpu" in cur else [])
        )
        out = []
        for k in keys:
            old = prev.get(k)
            if old is None:
                continue
            busy, idle, irq, iowait = cur[k]
            db = max(0, busy - old[0])
            didle = max(0, idle - old[1])
            dirq = max(0, irq - old[2])
            dio = max(0, iowait - old[3])
            dt = db + didle + dio
            if dt <= 0:
                continue
            out.append(
                "%s=%.0f%%(irq=%.0f,io=%.0f)"
                % (k, db * 100.0 / dt, dirq * 100.0 / dt, dio * 100.0 / dt)
            )
        return " ".join(out)

    def stats(self, eventtime):
        # Get core usage stats
        ptime = time.process_time()
        pdiff = ptime - self.last_process_time
        self.last_process_time = ptime
        if pdiff > 0.0:
            self.total_process_time += pdiff
        now = time.monotonic()
        ttime = time.thread_time()
        tdiff = ttime - self.last_thread_time
        self.last_thread_time = ttime
        if self.last_mono_time is not None and now > self.last_mono_time:
            main_cpu = min(
                100.0, max(0.0, tdiff / (now - self.last_mono_time) * 100.0)
            )
        else:
            main_cpu = 0.0
        self.last_mono_time = now
        self.last_load_avg = os.getloadavg()[0]
        msg = "sysload=%.2f cputime=%.3f main_cpu=%.0f%%" % (
            self.last_load_avg,
            self.total_process_time,
            main_cpu,
        )
        cpu_str = self._read_cpu_stats()
        if cpu_str:
            msg = "%s %s" % (msg, cpu_str)
        max_dur, max_name, max_label, cb_sum, top_cbs = (
            self.reactor.pop_callback_stats()
        )
        top_parts = [
            "%s:%.0f" % (_stats_cb_token(name), dur * 1000.0)
            for name, dur in top_cbs
            if dur >= 0.0005
        ]
        cb_tot = (
            "%.0fms(%s)" % (cb_sum * 1000.0, ",".join(top_parts))
            if top_parts
            else "%.0fms" % (cb_sum * 1000.0,)
        )
        msg = "%s cb_tot=%s max_cb=%.0fms(%s)" % (
            msg,
            cb_tot,
            max_dur * 1000.0,
            _stats_cb_token(max_name, max_label),
        )
        # Get available system memory
        if self.mem_file is not None:
            try:
                self.mem_file.seek(0)
                data = self.mem_file.read()
                for line in data.split("\n"):
                    if line.startswith("MemAvailable:"):
                        self.last_mem_avail = int(line.split()[1])
                        msg = "%s memavail=%d" % (msg, self.last_mem_avail)
                        break
            except:
                pass
        return (False, msg)

    def get_status(self, eventtime):
        return {
            "sysload": self.last_load_avg,
            "cputime": self.total_process_time,
            "memavail": self.last_mem_avail,
        }


class PrinterStats:
    def __init__(self, config):
        self.printer = config.get_printer()
        reactor = self.printer.get_reactor()
        self.stats_timer = reactor.register_timer(self.generate_stats)
        self.stats_cb = []
        self.printer.register_event_handler("klippy:ready", self.handle_ready)

    def handle_ready(self):
        self.stats_cb = [
            o.stats
            for n, o in self.printer.lookup_objects()
            if hasattr(o, "stats")
        ]
        if self.printer.get_start_args().get("debugoutput") is None:
            reactor = self.printer.get_reactor()
            reactor.update_timer(self.stats_timer, reactor.NOW)

    def generate_stats(self, eventtime):
        stats = [cb(eventtime) for cb in self.stats_cb]
        if max([s[0] for s in stats]) and get_danger_options().log_statistics:
            stats_str = " ".join([s[1] for s in stats if s[1]])
            logging.info("Stats %.1f: %s", eventtime, stats_str)
        return eventtime + 1.0


def load_config(config):
    config.get_printer().add_object("system_stats", PrinterSysStats(config))
    return PrinterStats(config)
