# Code to implement asynchronous logging from a background thread
#
# Copyright (C) 2016-2019  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import logging.handlers
import os
import queue
import re
import threading
import time


# Class to forward all messages through a queue to a background thread
class QueueHandler(logging.Handler):
    def __init__(self, queue):
        logging.Handler.__init__(self)
        self.queue = queue

    def emit(self, record):
        try:
            self.format(record)
            record.msg = record.message
            record.args = None
            record.exc_info = None
            self.queue.put_nowait(record)
        except Exception:
            self.handleError(record)


# Rotated logs are kept until they exceed either limit, oldest deleted first
LOG_RETENTION_BYTES = 256 * 1024 * 1024
LOG_RETENTION_COUNT = 20
ROTATED_SUFFIX = re.compile(
    r"\.\d{4}-\d{2}-\d{2}(_\d{2}-\d{2}-\d{2})?$", re.ASCII
)


# Class to poll a queue in a background thread and log each message
class QueueListener(logging.handlers.TimedRotatingFileHandler):
    def __init__(self, filename, rotate_log_at_restart):
        # backupCount=0: old logs are pruned in prune_rotated_logs (size + count)
        if rotate_log_at_restart:
            logging.handlers.TimedRotatingFileHandler.__init__(
                self, filename, when="S", interval=60 * 60 * 24, backupCount=0
            )
        else:
            logging.handlers.TimedRotatingFileHandler.__init__(
                self, filename, when="midnight", backupCount=0
            )
        self.bg_queue = queue.Queue()
        self.bg_thread = threading.Thread(target=self._bg_thread)
        self.bg_thread.start()
        self.rollover_info = {}

    def _bg_thread(self):
        while True:
            record = self.bg_queue.get(True)
            if record is None:
                break
            self.handle(record)

    def stop(self):
        self.bg_queue.put_nowait(None)
        self.bg_thread.join()

    def set_rollover_info(self, name, info):
        if info is None:
            self.rollover_info.pop(name, None)
            return
        self.rollover_info[name] = info

    def clear_rollover_info(self):
        self.rollover_info.clear()

    def prune_rotated_logs(self, keep):
        # Keep the newest rotated logs within LOG_RETENTION_COUNT and
        # LOG_RETENTION_BYTES. The log just rotated (keep) always stays:
        # before NTP its mtime can be old.
        dirname, basename = os.path.split(self.baseFilename)
        rotated = []
        try:
            with os.scandir(dirname) as entries:
                for entry in entries:
                    suffix = entry.name[len(basename) :]
                    if not (
                        entry.name.startswith(basename)
                        and ROTATED_SUFFIX.fullmatch(suffix)
                    ):
                        continue
                    try:
                        if not entry.is_file(follow_symlinks=False):
                            continue
                        st = entry.stat(follow_symlinks=False)
                    except OSError:
                        continue
                    rotated.append((st.st_mtime_ns, entry.path, st.st_size))
        except OSError:
            return
        kept = sum(1 for _, path, _ in rotated if path == keep)
        total = sum(size for _, path, size in rotated if path == keep)
        for _, path, size in sorted(rotated, reverse=True):
            if path == keep:
                continue
            kept += 1
            total += size
            if kept > LOG_RETENTION_COUNT or total > LOG_RETENTION_BYTES:
                try:
                    os.remove(path)
                except OSError:
                    pass

    def rotate(self, source, dest):
        # Only called when a rollover really renames the log
        logging.handlers.TimedRotatingFileHandler.rotate(self, source, dest)
        self.prune_rotated_logs(keep=dest)

    def doRollover(self):
        before = self.rolloverAt
        logging.handlers.TimedRotatingFileHandler.doRollover(self)
        if self.rolloverAt <= before:
            return
        lines = [
            self.rollover_info[name] for name in sorted(self.rollover_info)
        ]
        lines.append(
            "=============== Log rollover at %s ==============="
            % (time.asctime(),)
        )
        self.emit(
            logging.makeLogRecord(
                {"msg": "\n".join(lines), "level": logging.INFO}
            )
        )


MainQueueHandler = None


def setup_bg_logging(filename, debuglevel, rotate_log_at_restart):
    global MainQueueHandler
    ql = QueueListener(
        filename=filename, rotate_log_at_restart=rotate_log_at_restart
    )
    MainQueueHandler = QueueHandler(ql.bg_queue)
    root = logging.getLogger()
    root.addHandler(MainQueueHandler)
    root.setLevel(debuglevel)
    return ql


def clear_bg_logging():
    global MainQueueHandler
    if MainQueueHandler is not None:
        root = logging.getLogger()
        root.removeHandler(MainQueueHandler)
        root.setLevel(logging.WARNING)
        MainQueueHandler = None
