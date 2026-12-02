"""Reactor callback timing, G-code labels, and host CPU stats in klippy.log."""

import io
import logging
import os
from types import SimpleNamespace

import pytest

from klippy import gcode, reactor
from klippy import printer as klippy_printer
from klippy.extras import statistics


class _FakeClock:
    def __init__(self, start=100.0):
        self.t = start

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


class _FakePoll:
    def __init__(self, orig, clock):
        self._orig = orig
        self._clock = clock
        self.register = orig.register
        self.unregister = orig.unregister
        self.modify = orig.modify

    def poll(self, timeout_ms):
        if timeout_ms > 0:
            self._clock.advance(timeout_ms / 1000.0)
        return self._orig.poll(0)


@pytest.fixture
def fake_reactor(monkeypatch):
    clock = _FakeClock()
    monkeypatch.setattr(
        reactor.chelper,
        "get_ffi",
        lambda: (None, SimpleNamespace(get_monotonic=clock)),
    )
    r = reactor.PollReactor()
    r._cb_mono = clock
    r.monotonic = clock
    r._poll = _FakePoll(r._poll, clock)
    try:
        yield clock, r
    finally:
        r.finalize()


@pytest.fixture
def gcode_env(fake_reactor):
    clock, r = fake_reactor
    shutdowns = []
    printer = SimpleNamespace(
        get_reactor=lambda: r,
        get_start_args=lambda: {},
        register_event_handler=lambda *args: None,
        send_event=lambda *args: None,
        is_shutdown=lambda: bool(shutdowns),
        invoke_shutdown=lambda msg, details=None: (
            shutdowns.append(msg),
            r.log_slow_callbacks(),
        ),
    )
    gd = gcode.GCodeDispatch(printer)
    gd._handle_ready()
    return gd, clock, r, shutdowns


def test_callback_totals_max_and_unwrap(fake_reactor):
    clock, r = fake_reactor

    class Worker:
        def periodic(self, eventtime):
            clock.advance(0.012)
            return r.NEVER

        def oneshot(self, eventtime):
            clock.advance(0.008)

    w = Worker()
    r.register_timer(w.periodic, r.NOW)
    r.register_callback(w.oneshot, r.NOW)
    r.register_callback(w.oneshot, r.NOW)
    r.register_timer(lambda et: (r.end(), r.NEVER)[1], clock() + 0.001)
    r.run()

    max_dur, max_name, max_label, cb_sum, top = r.pop_callback_stats()
    assert max_dur == pytest.approx(0.012, abs=1e-6)
    assert "Worker.periodic" in max_name and max_label == ""
    assert cb_sum == pytest.approx(0.028, abs=1e-6)
    top_dict = dict(top)
    oneshot_keys = [k for k in top_dict if "Worker.oneshot" in k]
    assert len(oneshot_keys) == 1
    assert top_dict[oneshot_keys[0]] == pytest.approx(0.016, abs=1e-6)
    assert all("ReactorCallback.invoke" not in k for k in top_dict)
    assert r.pop_callback_stats() == (0.0, "-", "", 0.0, [])


def test_pause_resume_exception_and_finalize(fake_reactor):
    clock, r = fake_reactor

    def pausing_cb(eventtime):
        clock.advance(0.010)
        with r.assert_no_pause():
            with pytest.raises(reactor.ReactorError):
                r.pause(r.NOW)
        clock.advance(0.005)
        r.pause(clock() + 0.050)
        clock.advance(0.012)
        r.pause(clock() + 0.050)
        clock.advance(0.003)
        r.end()
        return r.NEVER

    r.register_timer(pausing_cb, r.NOW)
    r.register_timer(
        lambda et: (clock.advance(0.004), et + 0.025)[1], clock() + 0.020
    )
    r.run()

    max_dur, max_name, _, _, top = r.pop_callback_stats()
    top_dict = dict(top)
    key = [k for k in top_dict if "pausing_cb" in k][0]
    # 10+5 (unfragmented by refused pause) + 12 + 3 = 30ms; 100ms wait excluded
    assert top_dict[key] == pytest.approx(0.030, abs=1e-6)
    assert max_dur == pytest.approx(0.015, abs=1e-6)
    assert "pausing_cb" in max_name
    assert not any(k.endswith(".switch") for k in top_dict)

    def boom_cb(eventtime):
        clock.advance(0.025)
        raise RuntimeError("boom")

    r.register_timer(boom_cb, r.NOW)
    with pytest.raises(RuntimeError, match="boom"):
        r.run()
    assert r.pop_callback_stats()[0] == pytest.approx(0.025, abs=1e-6)

    # finalize() throws GreenletExit into parked greenlet without spurious span
    r.register_timer(
        lambda et: (clock.advance(0.009), r.pause(r.NEVER), r.NEVER)[2], r.NOW
    )
    r.register_timer(lambda et: (r.end(), r.NEVER)[1], clock() + 0.001)
    r.run()
    r.finalize()
    assert r.pop_callback_stats()[0] == pytest.approx(0.009, abs=1e-6)


def test_shutdown_latches_even_if_dump_fails(fake_reactor):
    _, r = fake_reactor
    rd, wr = os.pipe()
    try:
        p = klippy_printer.Printer(r, None, {"gcode_fd": rd})
        called = []
        p.register_event_handler("klippy:shutdown", lambda: called.append(True))

        def bad_dump():
            raise RuntimeError("bad")

        r.log_slow_callbacks = bad_dump
        r.set_slow_log_enabled(True)
        p.invoke_shutdown("test")
        assert p.is_shutdown() is True
        assert called == [True]
    finally:
        os.close(rd)
        os.close(wr)


def test_slow_log_boot_mute_and_rate_limit(fake_reactor, caplog):
    clock, r = fake_reactor
    with caplog.at_level(logging.INFO):
        r.register_timer(
            lambda et: (
                clock.advance(0.210),
                r.set_slow_log_enabled(True),
                r.end(),
                r.NEVER,
            )[3],
            r.NOW,
        )
        r.run()
        assert not any(
            "Slow reactor callback:" in rec.message for rec in caplog.records
        )

        r.register_timer(lambda et: (clock.advance(0.120), r.NEVER)[1], r.NOW)
        r.register_timer(
            lambda et: (clock.advance(0.130), r.end(), r.NEVER)[2],
            clock() + 0.200,
        )
        r.run()
        live = [
            rec.message
            for rec in caplog.records
            if "Slow reactor callback:" in rec.message
        ]
        assert len(live) == 1 and "120ms" in live[0]


def test_gcode_labels_attribution_and_isolation(gcode_env, caplog):
    gd, clock, r, _ = gcode_env
    seen = {}

    gd.register_command(
        "G1", lambda gcmd: seen.setdefault("g1", gd._command_label()[0])
    )
    gd.register_command("SLOW_SYNC", lambda gcmd: clock.advance(0.180))
    gd.register_command(
        "FAST_PAUSE",
        lambda gcmd: (
            clock.advance(0.001),
            r.pause(clock() + 0.050),
            clock.advance(0.030),
        ),
    )
    gd.register_command(
        "LF_PING",
        lambda gcmd: seen.setdefault("lf", gd._command_label()[0]),
        lockfree=True,
    )

    def cmd_crash(gcmd):
        clock.advance(0.010)
        raise ValueError("kaboom")

    gd.register_command("CRASH_CMD", cmd_crash)

    def run_sync(et):
        gd.run_script("G1 X10 Y10\n; comment\nSLOW_SYNC")
        return r.NEVER

    def run_then_pause(et):
        gd.run_script("SLOW_SYNC\nFAST_PAUSE")
        return r.NEVER

    def unrelated(et):
        seen["during_pause"] = gd._command_label()[0]
        gd.run_script("LF_PING")
        seen["after_lf"] = gd._command_label()[0]
        return r.NEVER

    def run_crash(et):
        with pytest.raises(ValueError, match="kaboom"):
            gd.run_script("SLOW_SYNC\nCRASH_CMD ARG=2")
        r.end()
        return r.NEVER

    r.register_timer(run_sync, r.NOW)
    r.register_timer(run_then_pause, clock() + 0.010)
    r.register_timer(unrelated, clock() + 0.020)
    r.register_timer(run_crash, clock() + 0.100)

    with caplog.at_level(logging.INFO):
        r.run()

    assert seen == {
        "g1": "",
        "during_pause": "",
        "lf": "LF_PING",
        "after_lf": "",
    }
    dumps = [
        rec.message
        for rec in caplog.records
        if "Recent slow reactor callbacks (>=20ms):" in rec.message
    ]
    assert len(dumps) == 1
    dump = dumps[0]
    assert "run_sync [SLOW_SYNC]" in dump
    assert "run_then_pause [SLOW_SYNC]" in dump
    assert "run_then_pause [FAST_PAUSE]" in dump
    inflight = dump.split("in-flight", 1)[1]
    assert "[CRASH_CMD ARG=2]" in inflight and "[SLOW_SYNC]" not in inflight


def test_sysstats_cpu_and_graphstats_safety(
    fake_reactor, monkeypatch, tmp_path
):
    clock, r = fake_reactor
    handlers = {}
    printer = SimpleNamespace(
        get_reactor=lambda: r,
        register_event_handler=lambda ev, cb: handlers.__setitem__(ev, cb),
    )
    config = SimpleNamespace(get_printer=lambda: printer)

    stat_path = tmp_path / "stat"
    stat_path.write_bytes(
        b"cpu  1000 0 500 8000 100 50 50 0 0 0\n"
        b"cpu0 500 0 200 4000 60 20 10 0 0 0\n"
        b"cpu1 500 0 300 4000 40 30 40 0 0 0\n"
    )
    sys_stats = statistics.PrinterSysStats(config)
    if sys_stats.stat_fd is not None:
        os.close(sys_stats.stat_fd)
    stat_fd = os.open(stat_path, os.O_RDONLY)
    sys_stats.stat_fd = stat_fd
    sys_stats.mem_file = io.StringIO("MemAvailable:   312456 kB\n")

    # Earlier 1.5s stall: eventtime +1.0s, real monotonic +2.5s -> main_cpu=60%
    wall = _FakeClock(10.0)
    tcpu = _FakeClock(1.0)
    monkeypatch.setattr(statistics.time, "monotonic", wall)
    monkeypatch.setattr(statistics.time, "thread_time", tcpu)

    def work_cb(et):
        clock.advance(0.210)
        r.end()
        return r.NEVER

    r.register_timer(work_cb, r.NOW)
    r.run()
    _, msg1 = sys_stats.stats(10.0)
    assert "main_cpu=0%" in msg1 and "cb_tot=210ms(" in msg1

    # cpu0: busy +20, idle +70, io +10, irq +2 -> 20%
    # cpu1: busy +20, idle +80, io -50 -> clamped dio=0, dt=100 -> 20%
    stat_path.write_bytes(
        b"cpu  1030 0 508 8150 60 51 51 0 0 0\n"
        b"cpu0 512 0 206 4070 70 21 11 0 0 0\n"
        b"cpu1 520 0 300 4080 0 30 40 0 0 0\n"
    )
    wall.advance(2.5)
    tcpu.advance(1.5)
    r.label_fn = lambda s, p: ("PAUSE sysload=broken x=1", 0.300)

    def pause_cb(et):
        clock.advance(0.300)
        r.end()
        return r.NEVER

    r.register_timer(pause_cb, r.NOW)
    r.run()
    _, msg2 = sys_stats.stats(11.0)
    assert "main_cpu=60%" in msg2
    assert "cpu0=20%(irq=2,io=10) cpu1=20%(irq=0,io=0)" in msg2
    assert "max_cb=300ms(" in msg2 and "[PAUSE])" in msg2

    # graphstats.py splits on whitespace and expects key=value tokens
    tokens = dict(tok.split("=", 1) for tok in msg2.split())
    assert float(tokens["sysload"]) >= 0.0

    handlers["klippy:disconnect"]()
    assert sys_stats.stat_fd is None
    with pytest.raises(OSError):
        os.fstat(stat_fd)
