# File descriptor and timer event helper
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections
import gc
import logging
import math
import os
import queue
import select
import time

import greenlet

from . import chelper, util

_NOW = 0.0
_NEVER = 9999999999999999.0
_SLOW_CB_THRESHOLD = 0.020
_LOG_CB_THRESHOLD = 0.100
_LOG_CB_COOLDOWN = 1.0
_MAX_TRACKED_CBS = 256


def _callback_name(cb):
    if isinstance(cb, str):
        return str.__str__(cb)
    try:
        self_obj = getattr(cb, "__self__", None)
        if type(self_obj) is ReactorCallback:
            cb = self_obj.callback
        name = getattr(cb, "__qualname__", None) or getattr(
            cb, "__name__", None
        )
        if isinstance(name, str) and name:
            return str.__str__(name)
    except Exception:
        pass
    return type(cb).__name__


class _CallbackStats:
    __slots__ = (
        "cb_cmd",
        "cb_cmd_dur",
        "max_dur",
        "max_name",
        "max_label",
        "buckets",
        "overflow",
        "slow_cbs",
        "slow_log_enabled",
        "mute_live",
        "slow_log_next",
    )

    def __init__(self):
        self.cb_cmd = ""
        self.cb_cmd_dur = 0.0
        self.max_dur = 0.0
        self.max_name = "-"
        self.max_label = ""
        self.buckets = {}
        self.overflow = [0.0, "<other>"]
        self.slow_cbs = collections.deque(maxlen=30)
        self.slow_log_enabled = False
        self.mute_live = False
        self.slow_log_next = 0.0


class ReactorError(Exception):
    pass


class ReactorTimer:
    def __init__(self, callback, waketime):
        self.callback = callback
        self.waketime = waketime
        self.timer_is_running = False
        self._cb = [0.0, _callback_name(callback)]


class ReactorCompletion:
    class sentinel:
        pass

    def __init__(self, reactor):
        self.reactor = reactor
        self.result = self.sentinel
        self.waiting = []

    def test(self):
        return self.result is not self.sentinel

    def complete(self, result):
        self.result = result
        for wait in self.waiting:
            self.reactor.update_timer(wait.timer, self.reactor.NOW)

    def wait(self, waketime=_NEVER, waketime_result=None):
        if self.result is self.sentinel:
            wait = greenlet.getcurrent()
            self.waiting.append(wait)
            self.reactor.pause(waketime)
            self.waiting.remove(wait)
            if self.result is self.sentinel:
                return waketime_result
        return self.result


class ReactorCallback:
    def __init__(self, reactor, callback, waketime):
        self.reactor = reactor
        self.callback = callback
        self.timer = reactor.register_timer(self.invoke, waketime)
        self.completion = ReactorCompletion(reactor)

    def invoke(self, eventtime):
        self.reactor.unregister_timer(self.timer)
        res = self.callback(eventtime)
        self.completion.complete(res)
        return self.reactor.NEVER


class ReactorFileHandler:
    def __init__(self, fd, read_callback, write_callback):
        self.fd = fd
        self.read_callback = read_callback
        self.write_callback = write_callback
        self._read_cb = [0.0, _callback_name(read_callback)]
        self._write_cb = (
            [0.0, _callback_name(write_callback)]
            if write_callback is not None
            else [0.0, ""]
        )


class ReactorGreenlet(greenlet.greenlet):
    def __init__(self, run):
        greenlet.greenlet.__init__(self, run=run)
        self.timer = None
        self._gcode_stack = []


class ReactorMutex:
    def __init__(self, reactor, is_locked):
        self.reactor = reactor
        self.is_locked = is_locked
        self.next_pending = False
        self.queue = []
        self.lock = self.__enter__
        self.unlock = self.__exit__

    def test(self):
        return self.is_locked

    def __enter__(self):
        if not self.is_locked:
            self.is_locked = True
            return
        g = greenlet.getcurrent()
        self.queue.append(g)
        while True:
            self.reactor.pause(self.reactor.NEVER)
            if self.next_pending and self.queue[0] is g:
                self.next_pending = False
                self.queue.pop(0)
                return

    def __exit__(self, type=None, value=None, tb=None):
        if not self.queue:
            self.is_locked = False
            return
        self.next_pending = True
        self.reactor.update_timer(self.queue[0].timer, self.reactor.NOW)


class ReactorPreventPause:
    def __init__(self, reactor):
        self.reactor = reactor

    def __enter__(self):
        self.reactor._prevent_pause_count += 1

    def __exit__(self, type=None, value=None, tb=None):
        self.reactor._prevent_pause_count -= 1


class SelectReactor:
    NOW = _NOW
    NEVER = _NEVER

    def __init__(self, gc_checking=False):
        # Main code
        self._process = False
        self.monotonic = chelper.get_ffi()[1].get_monotonic
        # Python garbage collection
        self._check_gc = gc_checking
        self._last_gc_times = [0.0, 0.0, 0.0]
        # Timers
        self._timers = []
        self._next_timer = self.NEVER
        # Callbacks
        self._pipe_fds = None
        self._async_queue = queue.Queue()
        # File descriptors
        self._dummy_fd_hdl = ReactorFileHandler(
            -1, (lambda e: None), (lambda e: None)
        )
        self._fds = {}
        self._read_fds = []
        self._write_fds = []
        self._READ = 1
        self._WRITE = 2
        # Greenlets
        self._g_dispatch = None
        self._greenlets = []
        self._all_greenlets = []
        self._prevent_pause_count = 0
        # Callback timing and slow-span diagnostics (keep hot attrs compact
        # so SelectReactor stays within CPython's inline-values fast path)
        self._cb_mono = time.monotonic
        self._cb = None
        self._cb_start = 0.0
        self._cb_thresh = 0.0
        self._pause_seq = 0
        self._cb_stats = _CallbackStats()
        self.label_fn = None

    def _get_cb(self, name):
        st = self._cb_stats
        cb = st.buckets.get(name)
        if cb is None:
            if len(st.buckets) < _MAX_TRACKED_CBS:
                cb = [0.0, name]
                st.buckets[name] = cb
            else:
                cb = st.overflow
        return cb

    def set_slow_log_enabled(self, enabled):
        st = self._cb_stats
        st.slow_log_enabled = bool(enabled)
        if enabled and self._cb is not None:
            st.mute_live = True
            self._cb_thresh = -1.0

    def note_gcode_span(self, dur, label):
        st = self._cb_stats
        if self._cb is not None and dur > st.cb_cmd_dur + 0.005:
            st.cb_cmd_dur = dur
            st.cb_cmd = label
            self._cb_thresh = -1.0

    def _cb_label(self, prefer_active=False):
        label, active_dur = "", 0.0
        fn = self.label_fn
        if fn is not None:
            try:
                label, active_dur = fn(self._cb_start, self._pause_seq)
            except Exception:
                label, active_dur = "", 0.0
        if prefer_active and label:
            return label
        st = self._cb_stats
        if st.cb_cmd and st.cb_cmd_dur > active_dur:
            return st.cb_cmd
        return label

    def _record_slow(self, name, dur):
        st = self._cb_stats
        mute = st.mute_live
        if mute:
            st.mute_live = False
        if dur > st.max_dur or dur >= _SLOW_CB_THRESHOLD:
            label = self._cb_label() if dur >= 0.005 else ""
            if dur > st.max_dur:
                st.max_dur = dur
                st.max_name = name
                st.max_label = label
            if dur >= _SLOW_CB_THRESHOLD:
                desc = "%s [%s]" % (name, label) if label else name
                st.slow_cbs.append((self.monotonic(), dur, desc))
                if (
                    dur >= _LOG_CB_THRESHOLD
                    and st.slow_log_enabled
                    and not mute
                ):
                    mono_now = self._cb_mono()
                    if mono_now >= st.slow_log_next:
                        st.slow_log_next = mono_now + _LOG_CB_COOLDOWN
                        logging.info(
                            "Slow reactor callback: %.0fms %s",
                            dur * 1000.0,
                            desc,
                        )
        st.cb_cmd = ""
        st.cb_cmd_dur = 0.0
        self._cb_thresh = (
            st.max_dur
            if st.max_dur < _SLOW_CB_THRESHOLD
            else _SLOW_CB_THRESHOLD
        )

    def _record_cb(self, name, dur):
        if dur < 0.0:
            dur = 0.0
        cb = self._get_cb(name)
        cb[0] += dur
        if dur >= self._cb_thresh:
            self._record_slow(name, dur)

    def pop_callback_stats(self, top_n=3):
        st = self._cb_stats
        max_dur, max_name, max_label = st.max_dur, st.max_name, st.max_label
        st.max_dur = 0.0
        st.max_name = "-"
        st.max_label = ""
        self._cb_thresh = -1.0 if (st.cb_cmd or st.mute_live) else 0.0
        cb_sum = st.overflow[0]
        st.overflow[0] = 0.0
        active = []
        for name, cb in st.buckets.items():
            v = cb[0]
            if v > 0.0:
                cb[0] = 0.0
                cb_sum += v
                active.append((name, v))
        active.sort(key=lambda kv: kv[1], reverse=True)
        return max_dur, max_name, max_label, cb_sum, active[:top_n]

    def log_slow_callbacks(self):
        st = self._cb_stats
        lines = [
            "  %.3f %6.1fms %s" % (t, d * 1000.0, s) for t, d, s in st.slow_cbs
        ]
        if self._cb is not None:
            in_dur = max(0.0, self._cb_mono() - self._cb_start)
            label = self._cb_label(prefer_active=True)
            name = self._cb[1]
            desc = "%s [%s]" % (name, label) if label else name
            lines.append("  in-flight %6.1fms %s" % (in_dur * 1000.0, desc))
        logging.info(
            "Recent slow reactor callbacks (>=20ms):\n%s",
            "\n".join(lines) or "  none",
        )

    def get_gc_stats(self):
        return tuple(self._last_gc_times)

    # Timers
    def update_timer(self, timer_handler, waketime):
        if timer_handler.timer_is_running:
            return
        timer_handler.waketime = waketime
        self._next_timer = min(self._next_timer, waketime)

    def register_timer(self, callback, waketime=NEVER):
        timer_handler = ReactorTimer(callback, waketime)
        timer_handler._cb = self._get_cb(timer_handler._cb[1])
        timers = list(self._timers)
        timers.append(timer_handler)
        self._timers = timers
        self._next_timer = min(self._next_timer, waketime)
        return timer_handler

    def unregister_timer(self, timer_handler):
        timer_handler.waketime = self.NEVER
        timers = list(self._timers)
        timers.pop(timers.index(timer_handler))
        self._timers = timers

    def _check_timers(self, eventtime, busy):
        mono = self._cb_mono
        if eventtime < self._next_timer:
            if busy:
                return 0.0
            if self._check_gc:
                gi = gc.get_count()
                if gi[0] >= 700:
                    # Reactor looks idle and gc is due - run it
                    gc_level = 0
                    if gi[1] >= 10:
                        gc_level = 1
                        if gi[2] >= 10:
                            gc_level = 2
                    self._last_gc_times[gc_level] = eventtime
                    t0 = mono()
                    gc.collect(gc_level)
                    self._record_cb("gc.collect(%d)" % (gc_level,), mono() - t0)
                    return 0.0
            return min(1.0, max(0.001, self._next_timer - eventtime))
        self._next_timer = self.NEVER
        g_dispatch = self._g_dispatch
        now = None
        for t in self._timers:
            waketime = t.waketime
            if eventtime >= waketime:
                t.waketime = self.NEVER
                t.timer_is_running = True
                cb = t._cb
                if cb is not None:
                    self._cb = cb
                    self._cb_start = mono() if now is None else now
                    try:
                        t.waketime = waketime = t.callback(eventtime)
                    finally:
                        if self._cb is not None:
                            now = mono()
                            dur = now - self._cb_start
                            self._cb = None
                            cb[0] += dur
                            if dur >= self._cb_thresh:
                                self._record_slow(cb[1], dur)
                                now = None
                        else:
                            now = None
                else:
                    t.waketime = waketime = t.callback(eventtime)
                    now = None
                t.timer_is_running = False
                if g_dispatch is not self._g_dispatch:
                    self._next_timer = min(self._next_timer, waketime)
                    self._end_greenlet(g_dispatch)
                    return 0.0
            self._next_timer = min(self._next_timer, waketime)
        return 0.0

    # Callbacks and Completions
    def completion(self):
        return ReactorCompletion(self)

    def register_callback(self, callback, waketime=NOW):
        rcb = ReactorCallback(self, callback, waketime)
        return rcb.completion

    # Asynchronous (from another thread) callbacks and completions
    def register_async_callback(self, callback, waketime=NOW):
        self._async_queue.put_nowait(
            (ReactorCallback, (self, callback, waketime))
        )
        try:
            os.write(self._pipe_fds[1], b".")
        except os.error:
            pass

    def async_complete(self, completion, result):
        self._async_queue.put_nowait((completion.complete, (result,)))
        try:
            os.write(self._pipe_fds[1], b".")
        except os.error:
            pass

    def _got_pipe_signal(self, eventtime):
        try:
            os.read(self._pipe_fds[0], 4096)
        except os.error:
            pass
        while True:
            try:
                func, args = self._async_queue.get_nowait()
            except queue.Empty:
                break
            func(*args)

    def _setup_async_callbacks(self):
        self._pipe_fds = os.pipe()
        util.set_nonblock(self._pipe_fds[0])
        util.set_nonblock(self._pipe_fds[1])
        self.register_fd(self._pipe_fds[0], self._got_pipe_signal)

    # Greenlets
    def _sys_pause(self, waketime):
        # Pause using system sleep for when reactor not running
        delay = waketime - self.monotonic()
        if delay > 0.0:
            time.sleep(delay)
        return self.monotonic()

    def pause(self, waketime):
        if self._g_dispatch is None:
            # The reactor is not running - use a system pause instead
            return self._sys_pause(waketime)
        if self._prevent_pause_count:
            self.verify_can_pause()
        cb = self._cb
        if cb is not None:
            dur = self._cb_mono() - self._cb_start
            self._cb = None
            cb[0] += dur
            if dur >= self._cb_thresh:
                self._record_slow(cb[1], dur)
        self._pause_seq += 1
        eventtime = self._pause(waketime)
        if cb is not None:
            self._cb = cb
            self._cb_start = self._cb_mono()
        return eventtime

    def _pause(self, waketime):
        # Determine if this greenlet is the main dispatch greenlet
        g = greenlet.getcurrent()
        if g is not self._g_dispatch:
            # This greenlet has called pause() before and has a timer setup,
            # so switch to _check_timers (via g.timer.callback return)
            return self._g_dispatch.switch(waketime)
        # Pausing the dispatch greenlet - setup timer to resume this greenlet
        g.timer = self.register_timer(g.switch, waketime)
        g.timer._cb = None
        self._next_timer = self.NOW
        if self._greenlets:
            # Switch to _end_greenlet to activate cached dispatch greenlet
            g_next = self._greenlets.pop()
            eventtime = g_next.switch()
        else:
            # No cached greenlets, switch to run() to create new dispatcher
            eventtime = g.parent.switch()
        # This greenlet activated from g.timer.callback (via _check_timers)
        return eventtime

    def delay_for_ms(self, milliseconds: float):
        self.pause(self.monotonic() + milliseconds / 1000.0)

    def _end_greenlet(self, g_old):
        # Cache this greenlet for later use
        self._greenlets.append(g_old)
        self.unregister_timer(g_old.timer)
        g_old.timer = None
        # Switch to _check_timers (via g_old.timer.callback return)
        self._g_dispatch.switch(self.NEVER)
        # This greenlet reactivated from pause() - return to main dispatch loop
        self._g_dispatch = g_old

    # Support for temporarily disabling pauses
    def assert_no_pause(self):
        return ReactorPreventPause(self)

    def verify_can_pause(self):
        if self._prevent_pause_count:
            raise ReactorError("Internal error - reactor pause disabled")

    # Mutexes
    def mutex(self, is_locked=False):
        return ReactorMutex(self, is_locked)

    # File descriptors
    def _new_fd_handler(self, fd, read_callback, write_callback):
        hdl = ReactorFileHandler(fd, read_callback, write_callback)
        hdl._read_cb = self._get_cb(hdl._read_cb[1])
        if write_callback is not None:
            hdl._write_cb = self._get_cb(hdl._write_cb[1])
        return hdl

    def register_fd(self, fd, read_callback, write_callback=None):
        file_handler = self._new_fd_handler(fd, read_callback, write_callback)
        self._fds[fd] = file_handler
        self.set_fd_wake(file_handler, True, False)
        return file_handler

    def unregister_fd(self, file_handler):
        self.set_fd_wake(file_handler, False, False)
        del self._fds[file_handler.fd]

    def set_fd_wake(self, file_handler, is_readable=True, is_writeable=False):
        fd = file_handler.fd
        if fd in self._read_fds:
            if not is_readable:
                self._read_fds.remove(fd)
        elif is_readable:
            self._read_fds.append(fd)
        if fd in self._write_fds:
            if not is_writeable:
                self._write_fds.remove(fd)
        elif is_writeable:
            self._write_fds.append(fd)

    def _check_fds(self, eventtime, hdls):
        g_dispatch = self._g_dispatch
        mono = self._cb_mono
        now = None
        for fd, event in hdls:
            hdl = self._fds.get(fd, self._dummy_fd_hdl)
            if event & self._READ:
                cb = hdl._read_cb
                self._cb = cb
                self._cb_start = mono() if now is None else now
                try:
                    hdl.read_callback(eventtime)
                finally:
                    if self._cb is not None:
                        now = mono()
                        dur = now - self._cb_start
                        self._cb = None
                        cb[0] += dur
                        if dur >= self._cb_thresh:
                            self._record_slow(cb[1], dur)
                            now = None
                    else:
                        now = None
                if g_dispatch is not self._g_dispatch:
                    self._end_greenlet(g_dispatch)
                    return self.monotonic()
            if event & self._WRITE:
                cb = hdl._write_cb
                self._cb = cb
                self._cb_start = mono() if now is None else now
                try:
                    hdl.write_callback(eventtime)
                finally:
                    if self._cb is not None:
                        now = mono()
                        dur = now - self._cb_start
                        self._cb = None
                        cb[0] += dur
                        if dur >= self._cb_thresh:
                            self._record_slow(cb[1], dur)
                            now = None
                    else:
                        now = None
                if g_dispatch is not self._g_dispatch:
                    self._end_greenlet(g_dispatch)
                    return self.monotonic()
        return eventtime

    # Main loop
    def _dispatch_loop(self):
        busy = True
        eventtime = self.monotonic()
        while self._process:
            timeout = self._check_timers(eventtime, busy)
            busy = False
            res = select.select(self._read_fds, self._write_fds, [], timeout)
            eventtime = self.monotonic()
            if res[0] or res[1]:
                busy = True
                hdls = [(fd, self._READ) for fd in res[0]] + [
                    (fd, self._WRITE) for fd in res[1]
                ]
                eventtime = self._check_fds(eventtime, hdls)

    def run(self):
        if self._pipe_fds is None:
            self._setup_async_callbacks()
        self._process = True
        self._prevent_pause_count = 0
        try:
            while self._process:
                # Create new greenlet to dispatch timers and events
                g_next = ReactorGreenlet(run=self._dispatch_loop)
                self._all_greenlets.append(g_next)
                self._g_dispatch = g_next
                g_next.switch()
                # Control returns here on end() request or switch from pause()
        finally:
            self._g_dispatch = None

    def end(self):
        self._process = False

    def finalize(self):
        self._g_dispatch = None
        self._cb = None
        st = self._cb_stats
        st.cb_cmd = ""
        st.cb_cmd_dur = 0.0
        st.mute_live = False
        self._cb_thresh = (
            st.max_dur
            if st.max_dur < _SLOW_CB_THRESHOLD
            else _SLOW_CB_THRESHOLD
        )
        self._greenlets = []
        for g in self._all_greenlets:
            try:
                g.throw()
            except:
                logging.exception("reactor finalize greenlet terminate")
        self._all_greenlets = []
        if self._pipe_fds is not None:
            os.close(self._pipe_fds[0])
            os.close(self._pipe_fds[1])
            self._pipe_fds = None


class PollReactor(SelectReactor):
    def __init__(self, gc_checking=False):
        SelectReactor.__init__(self, gc_checking)
        self._poll = select.poll()
        self._READ = select.POLLIN | select.POLLHUP
        self._WRITE = select.POLLOUT

    # File descriptors
    def register_fd(self, fd, read_callback, write_callback=None):
        file_handler = self._new_fd_handler(fd, read_callback, write_callback)
        self._fds[fd] = file_handler
        self._poll.register(file_handler.fd, select.POLLIN | select.POLLHUP)
        return file_handler

    def unregister_fd(self, file_handler):
        self._poll.unregister(file_handler.fd)
        del self._fds[file_handler.fd]

    def set_fd_wake(self, file_handler, is_readable=True, is_writeable=False):
        flags = select.POLLHUP
        if is_readable:
            flags |= select.POLLIN
        if is_writeable:
            flags |= select.POLLOUT
        self._poll.modify(file_handler.fd, flags)

    # Main loop
    def _dispatch_loop(self):
        busy = True
        eventtime = self.monotonic()
        while self._process:
            timeout = self._check_timers(eventtime, busy)
            busy = False
            res = self._poll.poll(int(math.ceil(timeout * 1000.0)))
            eventtime = self.monotonic()
            if res:
                busy = True
                eventtime = self._check_fds(eventtime, res)


class EPollReactor(SelectReactor):
    def __init__(self, gc_checking=False):
        SelectReactor.__init__(self, gc_checking)
        self._epoll = select.epoll()
        self._READ = select.EPOLLIN | select.EPOLLHUP
        self._WRITE = select.EPOLLOUT

    # File descriptors
    def register_fd(self, fd, read_callback, write_callback=None):
        file_handler = self._new_fd_handler(fd, read_callback, write_callback)
        self._fds[fd] = file_handler
        self._epoll.register(fd, select.EPOLLIN | select.EPOLLHUP)
        return file_handler

    def unregister_fd(self, file_handler):
        self._epoll.unregister(file_handler.fd)
        del self._fds[file_handler.fd]

    def set_fd_wake(self, file_handler, is_readable=True, is_writeable=False):
        flags = select.EPOLLHUP
        if is_readable:
            flags |= select.EPOLLIN
        if is_writeable:
            flags |= select.EPOLLOUT
        self._epoll.modify(file_handler.fd, flags)

    # Main loop
    def _dispatch_loop(self):
        busy = True
        eventtime = self.monotonic()
        while self._process:
            timeout = self._check_timers(eventtime, busy)
            busy = False
            res = self._epoll.poll(timeout)
            eventtime = self.monotonic()
            if res:
                busy = True
                eventtime = self._check_fds(eventtime, res)


# Use the poll based reactor if it is available
try:
    select.poll
    Reactor = PollReactor
except:
    Reactor = SelectReactor
