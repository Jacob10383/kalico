# Pressure Advance calibration and tuning module
#
# Copyright (C) 2026  Dmitry Butyugin <dmbutyugin@google.com>
# Copyright (C) 2026  Jacob10383 <36573259+Jacob10383@users.noreply.github.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import array
import bisect
import collections
import importlib
import logging
import math
import multiprocessing
import os
import pickle
import sys
import time
import traceback

from klippy import chelper, queuelogger, toolhead

MoveData = collections.namedtuple(
    'MoveData', ('print_time', 'move_t', 'start_v', 'accel'))

ForceSamples = collections.namedtuple(
    'ForceSamples', ('times', 'forces', 'is_sorted'), defaults=(False,))

FitResult = collections.namedtuple(
    'FitResult', ('tau', 'status', 'mse', 'n_evals', 'n_fits', 'solutions'))

WindowData = collections.namedtuple(
    'WindowData',
    ('velocity', 'times', 'data', 'accel', 'idx', 'from_velocity'))

PATestVelocityResult = collections.namedtuple(
    'PATestVelocityResult', ('velocity', 'overshoot', 'ratios', 'n_overshoot'))

PATestResult = collections.namedtuple(
    'PATestResult', ('pressure_advance', 'overshoot', 'vel_results'))


PA_WARNING_LOW = 0.005  # warn if PA is below this (possible detection issue)
FORCE_EPS = 1e-5        # effective zero force signal
ACCEL_DURATION_SMOOTH_TIME_MULT = 1. # accel duration, in smooth_time units
FLOW_MATCH_TOL = 0.01   # flows closer than this (mm^3/s) are the same flow
# Flow at the corners of walls with the K2 Plus 0.4 profiles Orca users
# print with: 10 mm/s square corner velocity on 0.42-0.45 x 0.2 mm lines
DEFAULT_BASE_FLOW = 0.9
DEFAULT_MIN_FLOW = 2.   # lowest flow MAX_FLOW steps start from (mm^3/s)
MAX_FLOW_STEP_RATIO = 1.6  # rough ratio between MAX_FLOW steps
TRAPQ_POLL_TIME = 5.    # how often move history is read during a test (s)
CURVE_WARN_FRACTION = 0.15  # warn when a flow is this far off the fit curve


class _ExtrudeOnlyPAMove:
    # Presents an extrude-only move as having XY motion, so that the
    # extruder kinematics apply pressure advance to it
    def __init__(self, move):
        self._move = move
        self.axes_d = [1.] + list(move.axes_d[1:])
    def __getattr__(self, name):
        return getattr(self._move, name)


def _extrude_only_calc_junction(self, prev_move):
    # Like toolhead.Move.calc_junction, but also lets consecutive extrude-only
    # moves keep their velocity instead of stopping between them
    if self.is_kinematic_move or prev_move.is_kinematic_move:
        return _stock_calc_junction(self, prev_move)
    # Check if any of the extra_axes starts or stops moving
    if any((abs(axis_r) < .000000001) != (abs(prev_axis_r) < .000000001)
           for axis_r, prev_axis_r in zip(self.axes_r[3:],
                                          prev_move.axes_r[3:])):
        return
    ea_v2 = [ea.calc_junction(prev_move, self, e_index + 3)
             for e_index, ea in enumerate(self.toolhead.extra_axes)]
    max_start_v2 = min([self.max_cruise_v2,
                        prev_move.max_cruise_v2, prev_move.next_junction_v2,
                        prev_move.max_start_v2 + prev_move.delta_v2] + ea_v2)
    self.max_start_v2 = max_start_v2
    self.max_smoothed_v2 = min(
        max_start_v2, prev_move.max_smoothed_v2 + prev_move.smooth_delta_v2)

_stock_calc_junction = toolhead.Move.calc_junction


class ExtruderAdapter:
    # Extruder hooks needed by the tests, implemented on top of the stock
    # PrinterExtruder rather than by modifying kinematics/extruder.py
    def __init__(self, extruder):
        self._extruder = extruder
        self._pa_for_extrude_only = False
    def __getattr__(self, name):
        return getattr(self._extruder, name)
    def get_status(self, eventtime):
        status = dict(self._extruder.get_status(eventtime))
        status.setdefault('filament_diameter', 2. * math.sqrt(
            self._extruder.filament_area / math.pi))
        return status
    def set_enable_pa_for_extrude_only_moves(self, enable):
        was_enabled = self._pa_for_extrude_only
        extruder = self._extruder
        if enable and not was_enabled:
            process_move = extruder.process_move
            def pa_process_move(print_time, move, ea_index):
                process_move(print_time, _ExtrudeOnlyPAMove(move), ea_index)
            extruder.process_move = pa_process_move
        elif was_enabled and not enable:
            extruder.__dict__.pop('process_move', None)
        self._pa_for_extrude_only = enable
        return was_enabled
    def set_extrude_only_junctions(self, enable):
        # Kalico stops between consecutive extrude-only moves, which breaks
        # the velocity steps the tests rely on
        was_enabled = toolhead.Move.calc_junction is _extrude_only_calc_junction
        toolhead.Move.calc_junction = (_extrude_only_calc_junction if enable
                                       else _stock_calc_junction)
        return was_enabled
    def set_extrude_only_accel_limit(self, limit):
        prev_limit = self._extruder.max_e_accel
        self._extruder.max_e_accel = limit
        return prev_limit


class IntParam:
    def __init__(self, config, name, default=None, minval=None, maxval=None):
        self.name = name.upper()
        self._minval = minval
        self._maxval = maxval
        if default is None:
            self.config_value = config.getint(
                name, minval=self._minval, maxval=self._maxval)
        else:
            self.config_value = config.getint(
                name, default, minval=self._minval, maxval=self._maxval)
    def get(self, gcmd):
        return self.config_value if gcmd is None else \
                gcmd.get_int(self.name, self.config_value,
                             minval=self._minval, maxval=self._maxval)


class FloatParam:
    def __init__(self, config, name, default=None, minval=None, maxval=None,
                 above=None, below=None):
        self.name = name.upper()
        self._minval = minval
        self._maxval = maxval
        self._above = above
        self._below = below
        if default is None:
            self.config_value = config.getfloat(
                name, minval=self._minval, maxval=self._maxval,
                above=self._above, below=self._below)
        else:
            self.config_value = config.getfloat(
                name, default, minval=self._minval, maxval=self._maxval,
                above=self._above, below=self._below)
    def get(self, gcmd):
        return self.config_value if gcmd is None else \
                gcmd.get_float(self.name, self.config_value,
                               minval=self._minval, maxval=self._maxval,
                               above=self._above, below=self._below)


class PACalibrationExtruderTest:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.slow_flow = FloatParam(config, 'slow_flow', 2., above=0.)
        self.high_flow = FloatParam(config, 'high_flow', above=0.)
        self.purge_length = FloatParam(config, 'purge_length', above=0.)
        self.segment_time = FloatParam(config, 'segment_time', 0.5, above=0.)
        self.test_repetitions = IntParam(config, 'test_repetitions', 10,
                                         minval=1)
        self.base_flow = config.getfloat('base_flow', DEFAULT_BASE_FLOW,
                                         above=0.)

    def _flow_to_velocity(self, flow, filament_dia):
        area = math.pi * (filament_dia / 2.) ** 2
        return flow / area

    def get_slow_velocity(self, gcmd, filament_dia):
        return self._flow_to_velocity(self.slow_flow.get(gcmd), filament_dia)

    def get_fast_velocity(self, gcmd, filament_dia):
        return self._flow_to_velocity(self.high_flow.get(gcmd), filament_dia)

    def _gen_max_flows(self, gcmd, max_flow):
        # Steps from MIN_FLOW to MAX_FLOW at a roughly constant ratio, so
        # low flows, where PA changes fastest, get the closest steps
        min_flow = gcmd.get_float('MIN_FLOW', DEFAULT_MIN_FLOW, above=0.)
        if max_flow <= min_flow:
            raise gcmd.error("MAX_FLOW must be above MIN_FLOW (%.2f)"
                             % (min_flow,))
        ratio = max_flow / min_flow
        count = max(2, int(round(math.log(ratio)
                                 / math.log(MAX_FLOW_STEP_RATIO))) + 1)
        flows = set([min_flow, max_flow])
        for i in range(1, count - 1):
            f = min_flow * ratio ** (float(i) / (count - 1))
            f = round(f * 2.) / 2. if f < 10. else float(round(f))
            if min_flow < f < max_flow:
                flows.add(f)
        return sorted(flows)

    def get_flows(self, gcmd):
        # FLOWS=<flow>,<flow>,... tests every listed flow and MAX_FLOW=<flow>
        # picks steps up to it; otherwise the test alternates between
        # SLOW_FLOW and HIGH_FLOW
        raw = gcmd.get('FLOWS', None)
        max_flow = gcmd.get_float('MAX_FLOW', None, above=0.)
        if max_flow is not None:
            if raw is not None:
                raise gcmd.error("Use either FLOWS or MAX_FLOW, not both")
            return self._gen_max_flows(gcmd, max_flow)
        if raw is None:
            return None
        try:
            flows = sorted(set(float(v) for v in raw.split(',')))
        except ValueError:
            raise gcmd.error("FLOWS: invalid numeric value in '%s'" % raw)
        if not flows or flows[0] <= 0.:
            raise gcmd.error("FLOWS requires positive flow rates")
        return flows

    def get_base_flow(self, gcmd):
        # Each tested flow is stepped into from the base flow and back out
        # to it. The base should be close to the flow at corners, where a
        # printed feature starts and ends
        flows = self.get_flows(gcmd)
        if flows is None:
            return None
        base = gcmd.get_float('BASE_FLOW', self.base_flow, above=0.)
        if any(abs(f - base) < FLOW_MATCH_TOL for f in flows):
            raise gcmd.error("BASE_FLOW must differ from every tested flow")
        return base

    def _get_velocity_range(self, gcmd, filament_dia):
        flows = self.get_flows(gcmd)
        if flows is not None:
            all_flows = flows + [self.get_base_flow(gcmd)]
            return (self._flow_to_velocity(min(all_flows), filament_dia),
                    self._flow_to_velocity(max(all_flows), filament_dia))
        return (self.get_slow_velocity(gcmd, filament_dia),
                self.get_fast_velocity(gcmd, filament_dia))

    def get_accel_limit(self, gcmd, filament_dia, smooth_time):
        slow_velocity, fast_velocity = self._get_velocity_range(
                gcmd, filament_dia)
        return (fast_velocity - slow_velocity) / (
                ACCEL_DURATION_SMOOTH_TIME_MULT * smooth_time)

    def _gen_flows_sequence(self, base_velocity, velocities, reps):
        # base, f1, base, f2, ..., base: every flow gets a step in from the
        # base flow and a step back out to it, the way a printed feature
        # speeds up out of one corner and slows down into the next
        sequence = []
        for _rep in range(reps):
            for v in velocities:
                sequence += [base_velocity, v]
        sequence.append(base_velocity)
        return sequence

    def gen_test(self, gcmd, filament_dia, full_purge=True,
                 test_repetitions=None, gen_force_sig_test=False):
        flows = self.get_flows(gcmd)
        slow_velocity, fast_velocity = self._get_velocity_range(
                gcmd, filament_dia)
        if fast_velocity <= slow_velocity:
            raise gcmd.error("high_flow must be greater than slow_flow")
        if fast_velocity < 2. * slow_velocity:
            gcmd.respond_info(
                "WARNING: high_flow is less than 2x slow_flow, PA "
                "estimation may be unreliable")
        seg_time = self.segment_time.get(gcmd)
        # This is a bit approximate - we ignore accelerations and
        # decelerations of extruder here for distance calculation
        slow_dist = slow_velocity * seg_time
        fast_dist = fast_velocity * seg_time
        reps = (test_repetitions if test_repetitions is not None
                else self.test_repetitions.get(gcmd))
        # With FLOWS, purge at the top tested flow: it always differs from
        # the base flow, so the purge never merges with the first base move
        purge_velocity = fast_velocity
        if flows is not None:
            purge_velocity = self._flow_to_velocity(flows[-1], filament_dia)
        extruder_moves = []
        if full_purge:
            extruder_moves.append((self.purge_length.get(gcmd),
                                   purge_velocity))
        else:
            extruder_moves.append((purge_velocity * seg_time, purge_velocity))
        if flows is None:
            extruder_moves += [(slow_dist, slow_velocity),
                               (fast_dist, fast_velocity)] * reps
        else:
            velocities = [self._flow_to_velocity(f, filament_dia)
                          for f in flows]
            base_velocity = self._flow_to_velocity(
                    self.get_base_flow(gcmd), filament_dia)
            # Back-to-back moves at one speed would merge into a window
            # with no flow change to fit, so skip repeats
            prev_velocity = extruder_moves[-1][1]
            for v in self._gen_flows_sequence(base_velocity, velocities,
                                              reps):
                if v != prev_velocity:
                    extruder_moves.append((v * seg_time, v))
                    prev_velocity = v
        if gen_force_sig_test:
            medium_velocity = 0.5 * (slow_velocity + fast_velocity)
            medium_dist = medium_velocity * seg_time
            extruder_moves.append((medium_dist, medium_velocity))
            extruder_moves.append((slow_dist, slow_velocity))
        return extruder_moves

    def run_test(self, extruder_moves):
        toolhead = self.printer.lookup_object('toolhead')
        tpos = toolhead.get_position()
        X, Y, Z = tpos[:3]
        E = tpos[3]
        for dist, velocity in extruder_moves:
            E += dist
            toolhead.move([X, Y, Z, E], velocity)
        toolhead.wait_moves()
        toolhead.set_position(tpos)


class PACalibrationDataCollector:
    def __init__(self, printer, extruder, loadcell):
        self.printer = printer
        self.extruder = extruder
        self.loadcell = loadcell
        self.trapq_moves = []
        self._moves = {}
        self._start_time = 0.

    def _collect_trapq(self, start_time, end_time):
        ffi_main, ffi_lib = chelper.get_ffi()
        all_moves = []
        query_end = end_time
        while True:
            data = ffi_main.new('struct pull_move[128]')
            count = ffi_lib.trapq_extract_old(
                self.extruder.get_trapq(), data, len(data),
                start_time, query_end)
            if not count:
                break
            for i in range(count):
                m = data[i]
                all_moves.append(MoveData(m.print_time, m.move_t,
                                          m.start_v, m.accel))
            if count < len(data):
                break
            query_end = data[count - 1].print_time
        all_moves.reverse()
        return all_moves

    def _merge_trapq(self, start_time, end_time):
        for m in self._collect_trapq(start_time, end_time):
            self._moves[(m.print_time, m.move_t)] = m

    def _poll_trapq(self, eventtime):
        # The trapq only keeps the last 30 s of moves, so a longer test
        # reads it as it runs rather than only at the end
        self._merge_trapq(self._start_time, float('inf'))
        return eventtime + TRAPQ_POLL_TIME

    def collect(self, run_test_cb):
        toolhead = self.printer.lookup_object('toolhead')
        reactor = self.printer.get_reactor()
        start_time = toolhead.get_last_move_time()
        # Per-capture buffers and state: if a prior capture timed out before
        # its callback ran again, its state stays inactive and cannot append
        # into a reused collector's next run.
        times = array.array('d')
        forces = array.array('d')
        state = [True, False, False]  # [collecting, stopped, out_of_order]

        def on_loadcell_data(msg):
            if not state[0]:
                state[1] = True
                return False
            data = msg.get('data')
            if data is not None:
                prev = times[-1] if times else -math.inf
                for s in data:
                    t = s[0]
                    if t < prev:
                        state[2] = True
                    prev = t
                    times.append(t)
                    forces.append(s[1])
            return True

        self._moves = {}
        self._start_time = start_time
        self.loadcell.add_client(on_loadcell_data)
        poll_timer = reactor.register_timer(
                self._poll_trapq, reactor.monotonic() + TRAPQ_POLL_TIME)
        try:
            run_test_cb()
            end_time = toolhead.get_last_move_time()
            timeout = reactor.monotonic() + 2.
            while not state[1]:
                if reactor.monotonic() > timeout:
                    break
                if times and times[-1] >= end_time:
                    state[0] = False
                reactor.pause(reactor.monotonic() + 0.05)
        except:
            self._moves = {}
            raise
        finally:
            state[0] = False
            reactor.unregister_timer(poll_timer)
        self._merge_trapq(start_time, end_time)
        moves = sorted(
                (m for m in self._moves.values()
                 if m.print_time < end_time),
                key=lambda m: m.print_time)
        self._moves = {}
        self.trapq_moves = []
        return ForceSamples(times, forces, not state[2]), moves


class TriangularWindowFilter:
    def __init__(self, numpy, filter_window):
        self.numpy = numpy
        self.filter_window = filter_window

    def smooth(self, times, values):
        np = self.numpy
        n = len(values)
        if n < 2:
            return values
        dt = np.mean(np.diff(times))
        half_w = 0.5 * self.filter_window
        h = max(math.ceil(half_w / dt), 1)
        if h < 2:
            return values
        frac = half_w / dt - h + 1.
        half_tri = np.arange(h, dtype=np.float64) + frac
        tri = np.concatenate([half_tri, half_tri[:-1][::-1]])
        m = len(tri)
        center = (m - 1) // 2
        conv = np.convolve(values, tri, mode='full')
        wsum = np.convolve(np.ones(n, dtype=np.float64), tri, mode='full')
        return conv[center:center + n] / wsum[center:center + n]


def detect_force_sign(all_samples, all_moves):
    # Detect force sensor polarity from the two last CV moves
    # (the very last one is slower and should require less force)
    if not all_moves:
        return None
    cv_moves = [m for m in all_moves if m.accel == 0.0]
    last_moves = cv_moves[-2:]
    if len(last_moves) < 2:
        return None
    t0 = last_moves[0].print_time
    t1 = last_moves[1].print_time
    t2 = t1 + last_moves[1].move_t
    if isinstance(all_samples, ForceSamples):
        sample_times = all_samples.times
        sample_forces = all_samples.forces
        if not sample_times:
            return None
        if all_samples.is_sorted:
            i0 = bisect.bisect_left(sample_times, t0)
            i1 = bisect.bisect_left(sample_times, t1, i0)
            i2 = bisect.bisect_left(sample_times, t2, i1)
            prev_move_samples = sample_forces[i0:i1]
            last_move_samples = sample_forces[i1:i2]
        else:
            prev_move_samples = []
            last_move_samples = []
            for i in range(len(sample_times)):
                t = sample_times[i]
                if t0 <= t < t1:
                    prev_move_samples.append(sample_forces[i])
                elif t1 <= t < t2:
                    last_move_samples.append(sample_forces[i])
    else:
        last_move_samples = [s[1] for s in all_samples if t1 <= s[0] < t2]
        prev_move_samples = [s[1] for s in all_samples if t0 <= s[0] < t1]
    if len(last_move_samples) < 2 or len(prev_move_samples) < 2:
        return None
    diff = (sum(prev_move_samples) / len(prev_move_samples)
            - sum(last_move_samples) / len(last_move_samples))
    if diff > FORCE_EPS:
        return 1
    if diff < -FORCE_EPS:
        return -1
    return None


def extruded_length(extruder_moves):
    return sum(dist for dist, _velocity in extruder_moves)


def velocity_key(v, places=4):
    return round(v, places)


def _match_samples_to_moves(moves, all_samples, move_extra_window=0.):
    if isinstance(all_samples, ForceSamples):
        sample_times = all_samples.times
        sample_forces = all_samples.forces
        if not sample_times:
            return []
        if not all_samples.is_sorted and len(sample_times) > 1:
            prev = sample_times[0]
            for i in range(1, len(sample_times)):
                cur = sample_times[i]
                if cur < prev:
                    order = sorted(range(len(sample_times)),
                                   key=sample_times.__getitem__)
                    sample_times = array.array(
                        'd', (sample_times[j] for j in order))
                    sample_forces = array.array(
                        'd', (sample_forces[j] for j in order))
                    break
                prev = cur
    else:
        if not all_samples:
            return []
        ordered = sorted(all_samples, key=lambda s: s[0])
        sample_times = array.array('d', (s[0] for s in ordered))
        sample_forces = array.array('d', (s[1] for s in ordered))
    half_window = 0.5 * move_extra_window
    results = []
    for idx, (move, window_accel, from_velocity) in enumerate(moves):
        start_time = move.print_time
        end_time = move.print_time + move.move_t
        lo = bisect.bisect_left(sample_times, start_time - half_window)
        hi = bisect.bisect_right(sample_times, end_time + half_window)
        if hi > lo:
            results.append(WindowData(
                velocity=move.start_v + move.accel * move.move_t,
                times=sample_times[lo:hi],
                data=sample_forces[lo:hi],
                accel=window_accel, idx=idx, from_velocity=from_velocity))
    return results

def _smooth_windows(np, windows, filt):
    smoothed = []
    for window in windows:
        times = np.array(window.times, dtype=np.float64)
        forces = np.array(window.data, dtype=np.float64)
        s_data = filt.smooth(times, forces)
        smoothed.append(WindowData(
            velocity=window.velocity, times=times, data=s_data,
            accel=window.accel, idx=window.idx,
            from_velocity=window.from_velocity))
    return smoothed


def _group_windows_by_velocity(windows):
    vel_groups = {}
    for window in windows:
        vk = velocity_key(window.velocity)
        vel_groups.setdefault(vk, []).append(window)
    return vel_groups


def _step_direction(window):
    return 'up' if window.velocity > window.from_velocity else 'down'


def _group_windows_by_base_step(windows, base_velocity, flow_velocities):
    # Group steps between the base flow and a tested flow under the tested
    # flow, whichever way they go. The first window steps down from the
    # purge, which holds the top flow far longer than a segment, so skip it
    # Speeds are matched with a tolerance: the trapq speed can differ from
    # the requested one by rounding
    def match(v, targets, tol=1e-3):
        for target in targets:
            if abs(v - target) <= tol:
                return target
        return None
    vel_groups = {}
    for window in windows:
        if window.idx == 0 or window.from_velocity is None:
            continue
        if match(window.from_velocity, [base_velocity]) is not None:
            feature_v = match(window.velocity, flow_velocities)
        elif match(window.velocity, [base_velocity]) is not None:
            feature_v = match(window.from_velocity, flow_velocities)
        else:
            continue
        if feature_v is None:
            continue
        vel_groups.setdefault(velocity_key(feature_v), []).append(window)
    return vel_groups


def _bg_process_worker(child_conn, method, args):
    queuelogger.clear_bg_logging()
    try:
        res = method(*args)
        payload = pickle.dumps((False, res), protocol=pickle.HIGHEST_PROTOCOL)
    except:
        payload = pickle.dumps((True, traceback.format_exc()),
                               protocol=pickle.HIGHEST_PROTOCOL)
    try:
        fd = child_conn.fileno()
        view = memoryview(payload)
        while view:
            written = os.write(fd, view)
            view = view[written:]
    except OSError:
        pass
    finally:
        child_conn.close()


def _background_process_exec(printer, method, args):
    if printer is None:
        return method(*args)
    parent_conn, child_conn = multiprocessing.Pipe(duplex=False)
    calc_proc = multiprocessing.Process(
        target=_bg_process_worker, args=(child_conn, method, args))
    calc_proc.daemon = True
    started = False
    try:
        os.set_blocking(parent_conn.fileno(), False)
        calc_proc.start()
        started = True
        child_conn.close()
        reactor = printer.get_reactor()
        gcode = printer.lookup_object("gcode")
        eventtime = last_report_time = reactor.monotonic()
        read_fd = parent_conn.fileno()
        chunks = []
        eof = False
        while not eof:
            while True:
                try:
                    chunk = os.read(read_fd, 65536)
                except BlockingIOError:
                    break
                except OSError as exc:
                    raise printer.command_error(
                        "Background calculation read failed: %s" % (exc,))
                if not chunk:
                    eof = True
                    break
                chunks.append(chunk)
            if eof:
                break
            if eventtime > last_report_time + 5.:
                last_report_time = eventtime
                gcode.respond_info("Wait for calculations..", log=False)
            eventtime = reactor.pause(eventtime + .05)
        try:
            status, recv = pickle.loads(b"".join(chunks))
        except Exception as exc:
            raise printer.command_error(
                "Background calculation exited unexpectedly "
                "(exitcode=%s, %s)" % (calc_proc.exitcode, exc))
        if status:
            raise printer.command_error(
                "Error in remote calculation: %s" % (recv,))
        return recv
    finally:
        child_conn.close()
        parent_conn.close()
        if started:
            if calc_proc.is_alive():
                calc_proc.terminate()
            calc_proc.join(timeout=1.0)
            if calc_proc.is_alive():
                calc_proc.kill()
                calc_proc.join(timeout=1.0)
        calc_proc.close()


_PreparedWindow = collections.namedtuple(
    '_PreparedWindow',
    ('neg_dt', 'sw', 'data_range', 'r00', 'q0', 'r01', 'r11', 'q1',
     'y0', 'y1', 'y_perp', 'syy_perp'))


def _minimize_scalar_bounded(func, x1, x2, xatol=1e-6, maxiter=500):
    # Brent's bounded 1D minimization (golden-section + parabolic interpolation)
    sqrt_eps = math.sqrt(sys.float_info.epsilon)
    golden_mean = 0.5 * (3.0 - math.sqrt(5.0))
    a, b = float(x1), float(x2)
    fulc = a + golden_mean * (b - a)
    nfc = xf = fulc
    rat = e = 0.0
    x = xf
    fx = func(x)
    num = 1
    ffulc = fnfc = fx
    xm = 0.5 * (a + b)
    tol1 = sqrt_eps * abs(xf) + xatol / 3.0
    tol2 = 2.0 * tol1
    while abs(xf - xm) > (tol2 - 0.5 * (b - a)):
        golden = True
        if abs(e) > tol1:
            golden = False
            r = (xf - nfc) * (fx - ffulc)
            q = (xf - fulc) * (fx - fnfc)
            p = (xf - fulc) * q - (xf - nfc) * r
            q = 2.0 * (q - r)
            if q > 0.0:
                p = -p
            q = abs(q)
            r = e
            e = rat
            if (abs(p) < abs(0.5 * q * r)
                    and p > q * (a - xf)
                    and p < q * (b - xf)):
                rat = p / q
                x = xf + rat
                if (x - a) < tol2 or (b - x) < tol2:
                    si = 1.0 if (xm - xf) >= 0.0 else -1.0
                    rat = tol1 * si
            else:
                golden = True
        if golden:
            e = (a - xf) if xf >= xm else (b - xf)
            rat = golden_mean * e
        si = 1.0 if rat >= 0.0 else -1.0
        x = xf + si * max(abs(rat), tol1)
        fu = func(x)
        num += 1
        if fu <= fx:
            if x >= xf:
                a = xf
            else:
                b = xf
            fulc, ffulc = nfc, fnfc
            nfc, fnfc = xf, fx
            xf, fx = x, fu
        else:
            if x < xf:
                a = x
            else:
                b = x
            if fu <= fnfc or nfc == xf:
                fulc, ffulc = nfc, fnfc
                nfc, fnfc = x, fu
            elif fu <= ffulc or fulc == xf or fulc == nfc:
                fulc, ffulc = x, fu
        xm = 0.5 * (a + b)
        tol1 = sqrt_eps * abs(xf) + xatol / 3.0
        tol2 = 2.0 * tol1
        if num >= maxiter:
            break
    return xf, fx, num


class StepResponseTest:
    """Estimate PA by fitting A + B*exp(-C*t) + D*t to force data.

    Phase 1: fit each window of sensor data (with extruder constant
    velocity after flow change) independently to get tau=1/C estimate.

    Phase 2: jointly fit all windows per velocity, using the phase-1
    tau to determine the fit window, for a refined per-velocity tau.
    """

    FILTER_SKIP_FRACTION_AT_FRONT = 0.20  # skip this fraction of filter_window
    PHASE1_FIT_FRACTION = 0.8  # fraction of window to use for phase 1 fit
    PHASE2_TAU_MULT = 4.       # phase 2 fit window in units of phase 1 tau
    MAX_FIT_MSE_PHASE1 = 0.001 # max normalized MSE to mark a fit as 'ok'
    MAX_DRIFT_RATIO = 0.5      # max drift term value vs exponential decay
    WEIGHT_ALPHA = 10.         # relative weight of early vs. late samples
    WEIGHT_POWER = 2.          # exponent in the weighting function
    C_MIN = 0.1                # lower bound on C (gives PA_max = 1/C_MIN)
    C_MAX = 1000.              # upper bound on C (gives PA_min = 1/C_MAX)
    LOG_C_MIN = math.log(C_MIN)
    LOG_C_MAX = math.log(C_MAX)
    LOG_C_XATOL = 1e-6         # relative C tolerance in log(C) space
    LOG_C_BOUND_TOL = 1e-3     # a fit this close to a C bound found nothing

    def __init__(self, printer, numpy):
        self.printer = printer
        self.numpy = numpy
        self.last_measured_pressure_advance = None
        self.last_pressure_advance_curve = None

    def _filter_cv_moves(self, all_moves):
        cv_moves = []
        prior_accel = 0.
        prior_velocity = None
        for move in all_moves:
            if move.accel == 0.0:
                cv_moves.append((move, prior_accel, prior_velocity))
                prior_velocity = move.start_v
            prior_accel = move.accel
        return cv_moves

    def _prepare_window_data(self, windows, dt_limit, signal_filter,
                             drift_values=None, fit_drift=True):
        np = self.numpy
        window_data = []
        indices = []
        filter_window = signal_filter.filter_window
        skip_time = self.FILTER_SKIP_FRACTION_AT_FRONT * filter_window
        p = self.WEIGHT_POWER
        gamma = self.WEIGHT_ALPHA ** (1. / p) - 1.
        for window in windows:
            D = 0.
            if drift_values is not None:
                D = drift_values[window.idx]
                if D is None:
                    # window failed phase 1 due to fitting issues, skipping
                    continue
            times = window.times
            data = window.data
            dt = times - times[0]
            if D != 0.:
                data = data - D * dt  # do not update shared data in-place
            keep_mask = (dt >= skip_time) & (dt < dt_limit)
            dt_fit = dt[keep_mask] - skip_time
            data_fit = data[keep_mask]
            if len(dt_fit) < 3:
                continue
            data_range = float(np.max(data_fit) - np.min(data_fit))
            if data_range < FORCE_EPS:
                continue
            dt_max = float(dt_fit[-1])
            if dt_max <= 0.:
                continue
            sw = (gamma / (1. + gamma * dt_fit / dt_max)) ** (-0.5 * p)
            # Pre-orthonormalize the C-independent linear columns so each
            # optimizer evaluation eliminates A (and D) in closed form.
            r00 = float(np.linalg.norm(sw))
            if r00 <= 0.:
                continue
            q0 = sw / r00
            yw = sw * data_fit
            y0 = float(np.dot(q0, yw))
            if fit_drift:
                s_dt = sw * dt_fit
                r01 = float(np.dot(q0, s_dt))
                u1 = s_dt - r01 * q0
                r11 = float(np.linalg.norm(u1))
                if r11 <= 0.:
                    continue
                q1 = u1 / r11
                y1 = float(np.dot(q1, yw))
                y_perp = yw - y0 * q0 - y1 * q1
            else:
                r01 = r11 = q1 = y1 = None
                y_perp = yw - y0 * q0
            syy_perp = float(np.dot(y_perp, y_perp))
            window_data.append(_PreparedWindow(
                neg_dt=-dt_fit, sw=sw, data_range=data_range,
                r00=r00, q0=q0, r01=r01, r11=r11, q1=q1,
                y0=y0, y1=y1, y_perp=y_perp, syy_perp=syy_perp))
            indices.append(window.idx)
        return window_data, indices

    def _solve_linear_params(self, pw, C, fit_drift=True):
        # Recover A, B (and optionally D) from the pre-orthonormalized basis
        # using expm1(-C*t) = exp(-C*t) - 1 for conditioning at small C.
        np = self.numpy
        v = pw.sw * np.expm1(C * pw.neg_dt)
        p0 = float(np.dot(pw.q0, v))
        if fit_drift:
            p1 = float(np.dot(pw.q1, v))
            vp = v - p0 * pw.q0 - p1 * pw.q1
            vp -= (float(np.dot(pw.q0, vp)) * pw.q0
                   + float(np.dot(pw.q1, vp)) * pw.q1)
        else:
            vp = v - p0 * pw.q0
            vp -= float(np.dot(pw.q0, vp)) * pw.q0
        vp2 = float(np.dot(vp, vp))
        if vp2 <= 0.:
            return None
        B = float(np.dot(pw.y_perp, vp)) / vp2
        if fit_drift:
            D = (pw.y1 - B * p1) / pw.r11
            A = (pw.y0 - B * p0 - D * pw.r01) / pw.r00 - B
            return (A, B, D)
        A = (pw.y0 - B * p0) / pw.r00 - B
        return (A, B)

    def _make_phase1_cost(self, pw):
        np = self.numpy
        neg_dt = pw.neg_dt
        sw = pw.sw
        q0 = pw.q0
        q1 = pw.q1
        y_perp = pw.y_perp
        syy_perp = pw.syy_perp
        Q = np.vstack((q0, q1, y_perp))
        inv_r2 = 1. / (pw.data_range * pw.data_range)
        buf = np.empty_like(neg_dt)
        c_min = self.C_MIN
        c_max = self.C_MAX
        def cost_func(C):
            if C <= c_min or C >= c_max:
                return 1e12
            np.multiply(neg_dt, C, out=buf)
            np.expm1(buf, out=buf)
            np.multiply(buf, sw, out=buf)
            p0, p1, vy = Q @ buf
            vv = float(np.dot(buf, buf))
            vp2 = vv - p0 * p0 - p1 * p1
            if vp2 <= 1e-10 * vv:
                vp = buf - p0 * q0 - p1 * q1
                vp -= float(np.dot(q0, vp)) * q0 + float(np.dot(q1, vp)) * q1
                vp2 = float(np.dot(vp, vp))
                if vp2 <= 0.:
                    return 1e12
                vy = float(np.dot(y_perp, vp))
            rss = syy_perp - (vy * vy) / vp2
            if rss < 0.:
                rss = 0.
            return rss * inv_r2
        return cost_func

    def _make_phase2_cost(self, window_data):
        np = self.numpy
        k = len(window_data)
        n_max = max(len(pw.neg_dt) for pw in window_data)
        neg_dt = np.zeros((k, n_max), dtype=np.float64)
        sw = np.zeros((k, n_max), dtype=np.float64)
        q0 = np.zeros((k, n_max), dtype=np.float64)
        y_perp = np.zeros((k, n_max), dtype=np.float64)
        syy_perp = np.empty(k, dtype=np.float64)
        inv_r2 = np.empty(k, dtype=np.float64)
        for i, pw in enumerate(window_data):
            n = len(pw.neg_dt)
            neg_dt[i, :n] = pw.neg_dt
            sw[i, :n] = pw.sw
            q0[i, :n] = pw.q0
            y_perp[i, :n] = pw.y_perp
            syy_perp[i] = pw.syy_perp
            inv_r2[i] = 1. / (pw.data_range * pw.data_range)
        buf = np.empty_like(neg_dt)
        c_min = self.C_MIN
        c_max = self.C_MAX
        def cost_func(C):
            if C <= c_min or C >= c_max:
                return 1e12
            np.multiply(neg_dt, C, out=buf)
            np.expm1(buf, out=buf)
            np.multiply(buf, sw, out=buf)
            p0 = np.einsum('ij,ij->i', q0, buf)
            vy = np.einsum('ij,ij->i', y_perp, buf)
            vv = np.einsum('ij,ij->i', buf, buf)
            vp2 = vv - p0 * p0
            bad = vp2 <= 1e-10 * vv
            if np.any(bad):
                b_q0 = q0[bad]
                vp = buf[bad] - p0[bad, None] * b_q0
                vp -= np.einsum('ij,ij->i', b_q0, vp)[:, None] * b_q0
                b_vp2 = np.einsum('ij,ij->i', vp, vp)
                if np.any(b_vp2 <= 0.):
                    return 1e12
                vp2[bad] = b_vp2
                vy[bad] = np.einsum('ij,ij->i', y_perp[bad], vp)
            rss = np.maximum(0., syy_perp - (vy * vy) / vp2)
            return float(np.dot(rss, inv_r2))
        return cost_func

    def _run_fit(self, cost_func, n_total):
        u_opt, best_cost, n_evals = _minimize_scalar_bounded(
                lambda u: cost_func(math.exp(u)),
                self.LOG_C_MIN, self.LOG_C_MAX, xatol=self.LOG_C_XATOL)
        C_opt = math.exp(u_opt)
        mse = best_cost / n_total
        tau = 1. / C_opt
        status = 'ok'
        if (u_opt - self.LOG_C_MIN < self.LOG_C_BOUND_TOL
                or self.LOG_C_MAX - u_opt < self.LOG_C_BOUND_TOL):
            # The minimum is at a search bound, so the data has no decay
            # within range; its tau (1/C_MIN = 10 s) would wreck an average
            status = 'at_c_bound'
        elif mse > self.MAX_FIT_MSE_PHASE1:
            status = 'high_mse'
        return FitResult(tau=tau, status=status, mse=mse,
                         n_evals=n_evals, n_fits=1, solutions=None)

    def _fit_window_phase1(self, window, force_sign, signal_filter):
        dt = window.times - window.times[0]
        dt_limit = dt[-1] * self.PHASE1_FIT_FRACTION
        window_data, _ = self._prepare_window_data(
                [window], dt_limit, signal_filter, fit_drift=True)
        if not window_data:
            return FitResult(tau=None, status='too_few_after_skip',
                             mse=None, n_evals=0, n_fits=0, solutions=None)
        pw = window_data[0]
        n_total = len(pw.neg_dt)
        cost_func = self._make_phase1_cost(pw)
        fit = self._run_fit(cost_func, n_total)
        # Validate B decay factor sign: B should oppose force_sign and accel
        C_opt = 1. / fit.tau
        sol = self._solve_linear_params(pw, C_opt, fit_drift=True)
        if sol is None:
            return FitResult(tau=fit.tau, status='fit_failed', mse=fit.mse,
                             n_evals=fit.n_evals, n_fits=fit.n_fits,
                             solutions=None)
        if force_sign * window.accel * sol[1] > 0:
            status = 'wrong_b_sign'
        elif abs(sol[2]) * dt_limit > abs(sol[1]) * self.MAX_DRIFT_RATIO:
            status = 'high_drift'
        else:
            status = fit.status
        return FitResult(tau=fit.tau, status=status, mse=fit.mse,
                         n_evals=fit.n_evals, n_fits=fit.n_fits,
                         solutions=[(window.idx, sol[0], sol[1],
                                     C_opt, sol[2])])

    def _build_report(self, phase_label, vel_fits, velocity_taus,
                      overall_tau, n_evals, n_fits):
        row_fmt = ("  %-4d %-6s %-10s %-10s %-8s %-8s %-7s %-8s %-18s")
        hdr_fmt = ("  %-4s %-6s %-10s %-10s %-8s %-8s %-7s %-8s %-18s")
        ok_count = sum(1 for _, f in vel_fits if f.status == 'ok')
        fail_count = len(vel_fits) - ok_count
        lines = []
        lines.append("--- %s Fit Results ---" % phase_label)
        lines.append(hdr_fmt % (
            'W#', 'v', 'A', 'B', 'C', 'D', 'tau', 'MSE', 'status'))
        lines.append("  " + "-" * 76)
        # Collect all rows (idx, vk, A, B, C, D, tau, MSE, status) then sort
        rows = []
        for vk, fit in vel_fits:
            tau_str = "%.4f" % fit.tau if fit.tau is not None else 'N/A'
            mse_str = "%.1e" % fit.mse if fit.mse is not None else 'N/A'
            if fit.solutions:
                for sol in fit.solutions:
                    idx, A, B, C, D = sol
                    rows.append((idx+1, "%.2f" % vk, "%.2f" % A,
                                 "%.2f" % B, "%.2f" % C,
                                 "%.2f" % D if D is not None else 'N/A',
                                 tau_str, mse_str, fit.status))
            else:
                rows.append((-1, "%.2f" % vk, 'N/A', 'N/A',
                             'N/A', 'N/A', tau_str, mse_str, fit.status))
        rows.sort(key=lambda r: r[0])
        for row in rows:
            lines.append(row_fmt % row)
        lines.append("")
        lines.append("  %s fits succeeded: %d  failed: %d  total: %d" % (
            phase_label, ok_count, fail_count, ok_count + fail_count))
        lines.append("")
        if velocity_taus:
            lines.append("  %s tau by velocity:" % phase_label)
            for v in sorted(velocity_taus.keys()):
                lines.append(
                    "    v=%.2f  mean_tau=%.6f" % (v, velocity_taus[v]))
            lines.append("")
        if overall_tau is not None:
            lines.append("  overall_tau=%.6f" % overall_tau)
            lines.append("")
        avg_evals = n_evals / n_fits if n_fits else 0
        lines.append("  Optimization func evals: %d total, %.1f avg/call" % (
            n_evals, avg_evals))
        lines.append("")
        return lines

    def _run_phase1(self, vel_groups, force_sign, signal_filter):
        all_fits = []
        for vk, group in vel_groups.items():
            for window in group:
                fit = self._fit_window_phase1(window, force_sign, signal_filter)
                all_fits.append((vk, fit))
        velocity_taus, overall_tau = self._aggregate_taus(all_fits)
        n_evals = sum(fit.n_evals for _, fit in all_fits)
        n_fits = sum(fit.n_fits for _, fit in all_fits)
        report_lines = self._build_report(
                'Phase 1 (rough)', all_fits, velocity_taus,
                overall_tau, n_evals, n_fits)
        return all_fits, report_lines

    def _fit_velocity_phase2(self, windows, approx_tau, signal_filter,
                             drift_values):
        dt_limit = self.PHASE2_TAU_MULT * approx_tau
        window_data, indices = self._prepare_window_data(
                windows, dt_limit, signal_filter, drift_values,
                fit_drift=False)
        if not window_data:
            return FitResult(tau=None, status='no_valid_windows',
                             mse=None, n_evals=0, n_fits=0, solutions=None)
        n_total = sum(len(pw.neg_dt) for pw in window_data)
        cost_func = self._make_phase2_cost(window_data)
        fit = self._run_fit(cost_func, n_total)
        # Compute per-window solutions at the optimal C
        C_opt = 1. / fit.tau
        solutions = []
        for pw, idx in zip(window_data, indices):
            sol = self._solve_linear_params(pw, C_opt, fit_drift=False)
            if sol is None:
                return FitResult(tau=fit.tau, status='fit_failed', mse=fit.mse,
                                 n_evals=fit.n_evals, n_fits=fit.n_fits,
                                 solutions=None)
            solutions.append((idx, sol[0], sol[1], C_opt, drift_values[idx]))
        return FitResult(tau=fit.tau, status=fit.status, mse=fit.mse,
                         n_evals=fit.n_evals, n_fits=fit.n_fits,
                         solutions=solutions)

    def _build_drift_values(self, num_windows, vel_fits):
        drift_values = [None] * num_windows
        for vk, fit in vel_fits:
            if fit.status == 'ok' and fit.solutions:
                for sol in fit.solutions:
                    drift_values[sol[0]] = sol[4]
        return drift_values

    def _run_phase2(self, vel_groups, velocity_taus, drift_values,
                    signal_filter):
        phase2_fits = []
        for vk, group in vel_groups.items():
            fit = self._fit_velocity_phase2(
                    group, velocity_taus[vk], signal_filter, drift_values)
            phase2_fits.append((vk, fit))
        p2_velocity_taus, p2_overall_tau = self._aggregate_taus(phase2_fits)
        n_evals = sum(fit.n_evals for _, fit in phase2_fits)
        n_fits = sum(fit.n_fits for _, fit in phase2_fits)
        report_lines = self._build_report(
                'Phase 2', phase2_fits, p2_velocity_taus,
                p2_overall_tau, n_evals, n_fits)
        return phase2_fits, report_lines

    def _run_phase2_directions(self, vel_groups, vel_fits, velocity_taus,
                               drift_values, signal_filter):
        # Phase 1 tau per window, to size each direction's fit window from
        # that direction's own phase 1 fits
        np = self.numpy
        window_taus = {}
        for _vk, fit in vel_fits:
            if fit.status == 'ok' and fit.tau is not None and fit.solutions:
                for sol in fit.solutions:
                    window_taus[sol[0]] = fit.tau
        direction_taus = {}
        lines = ["--- Phase 2 per direction ---"]
        for vk in sorted(vel_groups.keys()):
            if vk not in velocity_taus:
                continue
            taus = {}
            for direction in ('up', 'down'):
                group = [w for w in vel_groups[vk]
                         if _step_direction(w) == direction]
                tau = None
                status = 'no_windows'
                if group:
                    p1_taus = [window_taus[w.idx] for w in group
                               if w.idx in window_taus]
                    approx_tau = (np.median(p1_taus) if p1_taus
                                  else velocity_taus[vk])
                    fit = self._fit_velocity_phase2(
                            group, approx_tau, signal_filter, drift_values)
                    status = fit.status
                    if fit.status == 'ok':
                        tau = fit.tau
                taus[direction] = tau
                lines.append("  v=%.2f  %-4s  windows=%d  tau=%s  status=%s" % (
                    vk, direction, len(group),
                    "%.6f" % tau if tau is not None else 'N/A', status))
            direction_taus[vk] = taus
        lines.append("")
        return direction_taus, lines

    def _aggregate_taus(self, vel_fits):
        np = self.numpy
        vel_taus = {}
        for vk, fit in vel_fits:
            if fit.status == 'ok' and fit.tau is not None:
                vel_taus.setdefault(vk, []).append(fit.tau)
        # The median, so one bad window can't drag a flow's tau away
        agg_taus = {vk: np.median(taus) for vk, taus in vel_taus.items()}
        overall_tau = np.mean(list(agg_taus.values())) if agg_taus else None
        return agg_taus, overall_tau

    def _respond(self, gcmd, velocity_taus, overall_tau, filament_diameter,
                 segment_time, filter_window, extruded, direction_taus=None,
                 base_flow=None):
        area = math.pi * (filament_diameter / 2.) ** 2
        lines = ["PA calibration results (extruded %.0fmm of filament):"
                 % (extruded,)]
        shown = set(velocity_taus.keys())
        if direction_taus is not None:
            shown.update(direction_taus.keys())
        for v in sorted(shown):
            flow = v * area
            if v in velocity_taus:
                line = "  flow=%5.2f  pressure_advance=%.3f" % (
                    flow, velocity_taus[v])
            else:
                line = "  flow=%5.2f  pressure_advance=N/A" % (flow,)
            if direction_taus is not None and v in direction_taus:
                taus = direction_taus[v]
                line += "  (up %s, down %s)" % tuple(
                    "%.3f" % taus[d] if taus.get(d) is not None else 'N/A'
                    for d in ('up', 'down'))
            lines.append(line)
        if overall_tau is not None:
            lines.append("  overall pressure_advance=%.3f" % overall_tau)
            if overall_tau < PA_WARNING_LOW:
                lines.append(
                    "WARNING: detected PA is very low (%.3f). This may "
                    "indicate an issue with the sensor, hotend, or filament."
                    % overall_tau)
            if overall_tau < filter_window:
                lines.append(
                    "WARNING: detected PA (%.3f) is below filter_window "
                    "(%.4f). The signal filter may be distorting the "
                    "pressure response; try reducing filter_window."
                    % (overall_tau, filter_window))
            if overall_tau > 0.5 * segment_time:
                lines.append(
                    "WARNING: detected PA (%.3f) exceeds half of segment_time "
                    "(%.1f). The exponential decay may not have settled; "
                    "increase segment_time for a more reliable result."
                    % (overall_tau, segment_time))
        else:
            lines.append("Failed to detect Pressure Advance value.")
            lines.append("Check sensor and filament and try again.")
        if len(velocity_taus) < 2:
            gcmd.respond_info("\n".join(lines))
            return None
        orca_taus = velocity_taus
        curve = self._fit_flow_curve(
                {v * area: tau for v, tau in velocity_taus.items()},
                base_flow)
        valid_curve = None
        if curve is not None:
            k, n, q0 = curve
            lines.append(
                "Fitted curve: pressure_advance = %.4f * (flow^2 + %.2f^2)^%.3f"
                % (k, q0, -0.5 * n))
            if k > 0. and 0. < round(n, 4) < 1.:
                max_flow = max(v * area for v in shown)
                valid_curve = {
                    'advance': float(k),
                    'flow_exponent': float(n),
                    'min_flow': float(q0),
                    'max_flow': float(max_flow),
                }
            else:
                lines.append(
                    "WARNING: fitted flow exponent %.3f is outside (0, 1); "
                    "using linear PA instead" % (n,))
            # The curve also gives rows for flows whose joint fit failed
            orca_taus = {}
            q0_2 = q0 * q0
            for v in sorted(shown):
                flow = v * area
                fitted = k * (flow * flow + q0_2) ** (-0.5 * n)
                orca_taus[v] = fitted
                if v not in velocity_taus:
                    lines.append("  flow=%5.2f  fitted=%.3f  measured N/A"
                                 % (flow, fitted))
                    continue
                off = velocity_taus[v] / fitted - 1.
                lines.append("  flow=%5.2f  fitted=%.3f  measured %+.0f%%"
                             % (flow, fitted, 100. * off))
                if abs(off) > CURVE_WARN_FRACTION:
                    lines.append(
                        "WARNING: flow %.2f is %.0f%% off the fitted curve; "
                        "it may be a bad measurement" % (flow, 100. * off))
        # OrcaSlicer ignores the accel column when it has one value, but
        # its validator wants accel > flow and no spaces
        toolhead = self.printer.lookup_object('toolhead')
        accel = toolhead.get_status(
                self.printer.get_reactor().monotonic())['max_accel']
        lines.append("OrcaSlicer adaptive pressure advance model%s:"
                     % (" (fitted curve)" if curve is not None else "",))
        gcmd.respond_info("\n".join(lines))
        # Raw output, without the "// " prefix, so the rows paste as-is
        gcmd.respond_raw("\n".join(
            "%.4f,%.2f,%.0f" % (orca_taus[v], v * area, accel)
            for v in sorted(orca_taus.keys())))
        return valid_curve

    def _fit_flow_curve(self, flow_taus, base_flow=None):
        # Fit the regularized power law pa = k * (flow^2 + q0^2)^(-n/2)
        # matching Kalico's curve engine. With >= 4 flows we optimize the
        # low-flow plateau knee q0 in 1D (closed-form weighted linear fit
        # for log(k) and n at each q0); with 3 flows keep q0 fixed.
        np = self.numpy
        points = sorted((f, tau) for f, tau in flow_taus.items()
                        if f > 0. and tau > 0.)
        if len(points) < 3:
            return None
        base = base_flow if base_flow is not None else 0.
        flows = np.array([f for f, _ in points], dtype=np.float64)
        taus = np.array([tau for _, tau in points], dtype=np.float64)
        log_tau = np.log(taus)
        step_w = np.maximum(np.abs(flows - base), FLOW_MATCH_TOL)
        # sqrt(step_w) keeps high flows tight while still letting 2-3 mm^3/s
        # anchor the low-flow plateau knee q0
        w = np.sqrt(step_w)
        w2 = w * w
        w2_sum = float(np.sum(w2))
        q0_lo = (min(base, 0.5 * float(flows[0]))
                 if base > 0. else 0.5 * float(flows[0]))

        def solve_kn(q0, clamp_n=True):
            x = 0.5 * np.log(flows * flows + q0 * q0)
            xm = float(np.sum(w2 * x)) / w2_sum
            ym = float(np.sum(w2 * log_tau)) / w2_sum
            dx = x - xm
            denom = float(np.sum(w2 * dx * dx))
            if denom <= 0.:
                return math.exp(ym), 0., 1e12
            n = -float(np.sum(w2 * dx * (log_tau - ym))) / denom
            if clamp_n:
                n = min(max(n, 0.), 0.95)
            k = math.exp(ym + n * xm)
            pred = k * (flows * flows + q0 * q0) ** (-0.5 * n)
            err = (pred - taus) * w
            return k, n, float(np.dot(err, err))

        # Check unconstrained slope at q0_lo first so rising/flat fits (n <= 0)
        # still report their real sign and trigger the linear fallback warning
        k0, n0, _ = solve_kn(q0_lo, clamp_n=False)
        if n0 <= 0. or len(points) < 4:
            return k0, n0, q0_lo
        q0_hi = max(q0_lo * 1.01, 0.5 * float(flows[-1]))
        log_q0_opt, _, _ = _minimize_scalar_bounded(
            lambda u: solve_kn(math.exp(u))[2],
            math.log(q0_lo), math.log(q0_hi), xatol=1e-4)
        q0 = math.exp(log_q0_opt)
        k, n, _ = solve_kn(q0)
        return k, n, q0

    def _analyze(self, cv_moves, all_samples, signal_filter, force_sign,
                 flows, base_flow, filament_diameter):
        logs = []
        warnings = []
        windows = _match_samples_to_moves(cv_moves, all_samples)
        if not windows:
            return None, logs, warnings, (
                "No force samples matched to extruder moves")
        # Smooth force data of each window to reduce sensor noise
        smoothed_windows = _smooth_windows(self.numpy, windows, signal_filter)
        if flows is None:
            vel_groups = _group_windows_by_velocity(smoothed_windows)
        else:
            area = math.pi * (filament_diameter / 2.) ** 2
            vel_groups = _group_windows_by_base_step(
                    smoothed_windows, base_flow / area,
                    [f / area for f in flows])
            if not vel_groups:
                return None, logs, warnings, (
                    "No flow steps matched the FLOWS and BASE_FLOW values")
            missing = [f for f in flows
                       if velocity_key(f / area) not in vel_groups]
            if missing:
                warnings.append(
                    "WARNING: no flow steps captured for %s mm^3/s"
                    % (", ".join("%.2f" % f for f in missing),))
        t0 = time.monotonic()
        # Phase 1: rough tau fit per window
        vel_fits, phase1_report_lines = self._run_phase1(
                vel_groups, force_sign, signal_filter)
        t1 = time.monotonic()
        logs.extend(phase1_report_lines)
        logs.append("Phase 1 wall time: %.3f s" % (t1 - t0))
        velocity_taus, _ = self._aggregate_taus(vel_fits)
        if len(velocity_taus) < len(vel_groups):
            return None, logs, warnings, (
                "PA calibration failed: force sensor data is noisy or "
                "unreliable. Check sensor connections, hotend mounting, "
                "recalibrate the sensor, and try again.")
        drift_values = self._build_drift_values(len(cv_moves), vel_fits)
        # Phase 2: refined joint fit per velocity group
        p2_fits, phase2_report_lines = self._run_phase2(
                vel_groups, velocity_taus, drift_values, signal_filter)
        t2 = time.monotonic()
        logs.extend(phase2_report_lines)
        logs.append("Phase 2 wall time: %.3f s" % (t2 - t1))
        p2_velocity_taus, p2_overall_tau = self._aggregate_taus(p2_fits)
        direction_taus = None
        if flows is not None:
            # Fit each direction on its own as well, to show how far the
            # single PA per flow is from what either direction wants
            direction_taus, direction_report_lines = (
                self._run_phase2_directions(
                    vel_groups, vel_fits, velocity_taus, drift_values,
                    signal_filter))
            logs.extend(direction_report_lines)
            logs.append("Direction fits wall time: %.3f s"
                        % (time.monotonic() - t2))
            # One time constant can't match both directions when they
            # differ a lot, so the joint fit's error can exceed the limit
            # while each direction fits well; keep its PA in that case
            for vk, fit in p2_fits:
                taus = direction_taus.get(vk, {})
                if (vk not in p2_velocity_taus and fit.status == 'high_mse'
                        and fit.tau is not None
                        and taus.get('up') is not None
                        and taus.get('down') is not None):
                    p2_velocity_taus[vk] = fit.tau
            if p2_velocity_taus:
                p2_overall_tau = float(self.numpy.mean(
                        list(p2_velocity_taus.values())))
        p2_velocity_taus = {vk: float(v) for vk, v in p2_velocity_taus.items()}
        if p2_overall_tau is not None:
            p2_overall_tau = float(p2_overall_tau)
        return ((p2_velocity_taus, p2_overall_tau, direction_taus),
                logs, warnings, None)

    def run(self, gcmd, extruder_test, data_collector, extruder_status,
            signal_filter, force_sign):
        # Execute the extrusion test and collect force and move data
        self.last_pressure_advance_curve = None
        filament_diameter = extruder_status['filament_diameter']
        segment_time = extruder_test.segment_time.get(gcmd)
        flows = extruder_test.get_flows(gcmd)
        base_flow = extruder_test.get_base_flow(gcmd)
        extruder_moves = extruder_test.gen_test(gcmd, filament_diameter,
                                                gen_force_sig_test=True)
        smooth_time = extruder_status['smooth_time']
        accel_limit = extruder_test.get_accel_limit(gcmd, filament_diameter,
                                                    smooth_time)
        extruder = data_collector.extruder
        max_e_velocity = max(v for _, v in extruder_moves)
        if (flows is not None
                and max_e_velocity > extruder.max_e_velocity + 1e-6):
            area = math.pi * (filament_diameter / 2.) ** 2
            raise gcmd.error(
                "Flow %.2f mm^3/s exceeds max_extrude_only_velocity "
                "(%.2f mm^3/s)" % (max_e_velocity * area,
                                   extruder.max_e_velocity * area))
        old_e_accel = extruder.set_extrude_only_accel_limit(accel_limit)
        old_junctions = extruder.set_extrude_only_junctions(True)
        try:
            all_samples, all_moves = data_collector.collect(
                    lambda: extruder_test.run_test(extruder_moves))
        finally:
            extruder.set_extrude_only_junctions(old_junctions)
            extruder.set_extrude_only_accel_limit(old_e_accel)
        # Detect force_sign from the last two of the extruder_moves
        if not force_sign:
            force_sign = detect_force_sign(all_samples, all_moves)
            if not force_sign:
                raise gcmd.error("Could not detect the sensor force direction. "
                                 "Check sensor and filament and try again.")
            gcmd.respond_info("Detected extrude_force_sign=%d" % force_sign)
        # Keep only constant-velocity moves skipping the first one (purge) and
        # the two last ones (force sign test)
        cv_moves = self._filter_cv_moves(all_moves)[1:-2]
        if not cv_moves:
            raise self.printer.command_error("No move data captured")
        result, logs, warnings, error_msg = _background_process_exec(
                self.printer, self._analyze,
                (cv_moves, all_samples, signal_filter, force_sign,
                 flows, base_flow, filament_diameter))
        for warning in warnings:
            gcmd.respond_info(warning)
        for line in logs:
            logging.info(line)
        if error_msg is not None:
            raise self.printer.command_error(error_msg)
        p2_velocity_taus, p2_overall_tau, direction_taus = result
        valid_curve = self._respond(
                gcmd, p2_velocity_taus, p2_overall_tau, filament_diameter,
                segment_time, signal_filter.filter_window,
                extruded_length(extruder_moves), direction_taus,
                base_flow)
        self.last_pressure_advance_curve = valid_curve
        if p2_velocity_taus:
            self.last_measured_pressure_advance = sorted(
                    [float(v) for v in p2_velocity_taus.values()])
        return p2_overall_tau

    def get_status(self, eventtime):
        status = {}
        if self.last_measured_pressure_advance is not None:
            status['last_measured_pressure_advance'] = \
                    self.last_measured_pressure_advance
        if self.last_pressure_advance_curve is not None:
            status['last_pressure_advance_curve'] = \
                    dict(self.last_pressure_advance_curve)
        return status


class PAPosterior:
    # Tracks P(pa | test outcomes) Bayesian posterior over an adaptive PA grid
    # for a log-logistic overshoot-likelihood model

    GRID_ABS_INC = 0.0005         # min posterior grid step (absolute)
    GRID_REL_INC = 0.005          # min posterior grid step (fraction of PA)
    LIKELIHOOD_BETA = 20.         # log-logistic shape parameter (steepness)
    LIKELIHOOD_POWER = 0.5        # likelihood tempering exponent (<1 robust)
    LIKELIHOOD_FLOOR = 0.05       # irreducible misclassification probability

    def __init__(self, numpy, pa_min, pa_max):
        self.numpy = np = numpy
        self.pa_grid = self._gen_pa_grid(pa_min, pa_max)
        n = len(self.pa_grid)
        self.posterior = np.ones(n, dtype=np.float64) / n

    def _gen_pa_grid(self, pa_min, pa_max):
        # Generate adaptive grid
        current = max(pa_min, self.GRID_ABS_INC)
        points = []
        while current < pa_max:
            points.append(current)
            current += max(self.GRID_ABS_INC, current * self.GRID_REL_INC)
        return self.numpy.array(points)

    def _p_overshoot(self, pa):
        # Compute probability of measuring overshoot at a given pa value
        # for the true pa values from pa_grid using log-logistic CDF
        span = 1. - 2. * self.LIKELIHOOD_FLOOR
        ratio = (pa / self.pa_grid) ** self.LIKELIHOOD_BETA
        return self.LIKELIHOOD_FLOOR + span * ratio / (1. + ratio)

    def update(self, pa, overshoot):
        likelihood = self._p_overshoot(pa)
        if not overshoot:
            likelihood = 1. - likelihood
        self.posterior *= likelihood ** self.LIKELIHOOD_POWER
        self.posterior /= self.numpy.sum(self.posterior)

    def _cdf(self):
        cdf = self.posterior.cumsum()
        return cdf / cdf[-1]

    def median(self):
        np = self.numpy
        cdf = self._cdf()
        return self.pa_grid[np.argmin(np.abs(cdf - 0.5))]

    def ci(self, level):
        np = self.numpy
        cdf = self._cdf()
        n = len(self.pa_grid)
        half = (1. - level) / 2.
        ci_low = self.pa_grid[max(0, np.searchsorted(cdf, half) - 1)]
        ci_high = self.pa_grid[min(n - 1, np.searchsorted(cdf, 1. - half) + 1)]
        return ci_low, ci_high


class SearchOvershootTest:
    """Find optimal PA via Bayesian binary search for the overshoot threshold.

    An initial phase probes increasing PA values to find where overshoot
    begins (each outcome updating the posterior), then a refinement phase
    tests at the posterior median until the 95% CI is narrow enough.
    """

    STEADY_STATE_TAIL = 0.2          # fraction of tail for steady-state mean
    OVERSHOOT_THRESHOLD = 0.99       # integral threshold value for an overshoot
    OVERSHOOT_VOTE_FRACTION = 0.4    # fraction of windows to declare overshoot
    FORCE_SMOOTH_TIME_SETTLE = 2.0   # extra window around flow change to test
    ZERO_VEL_THRESHOLD = 0.1         # min velocity to keep an accel move
    PA_SEARCH_START = 0.05           # starting PA for overshoot search
    PA_SEARCH_MAX = 2.0              # hard upper limit for PA search
    PA_SEARCH_MAX_STEP = 0.2         # max PA increase per discovery step
    PA_CI_ABS_TOL = 0.02             # stop: max 95% CI width (absolute)
    PA_CI_REL_TOL = 0.30             # stop: max 95% CI width (fraction of est.)
    PA_MAX_TESTS = 30                # refinement test safety limit
    PA_RANGE_WARNING_FRACTION = 0.10 # PA proximity to boundary for warning
    PA_WARNING_HIGH_MARGIN = 0.2     # warn if PA within this of PA_SEARCH_MAX
    PA_CORRECTED_REL_START = 0.5     # relative corrected PA search start
    PA_CORRECTED_ABS_TOL = 0.002     # absolute corrected PA search tolerance
    PA_CORRECTED_REL_TOL = 0.001     # relative corrected PA search tolerance
    SIMULATION_SEG_TIME = 0.0001     # simulation time step (s)
    CORRECTION_MIN_FRACTION = 0.05   # min PA correction fraction to report

    def __init__(self, printer, numpy):
        self.printer = printer
        self.numpy = numpy
        self.gcode = printer.lookup_object('gcode')
        self.last_measured_pressure_advance = None
        self.last_corrected_pressure_advance = None

    def _filter_accel_moves(self, all_moves):
        accel_moves = []
        for m in all_moves:
            if m.accel == 0.:
                continue
            end_v = m.start_v + m.accel * m.move_t
            if min(abs(m.start_v), abs(end_v)) < self.ZERO_VEL_THRESHOLD:
                continue
            accel_moves.append((m, m.accel, None))
        return accel_moves

    def _get_force_settle_time(self, smooth_time, signal_filter):
        return self.FORCE_SMOOTH_TIME_SETTLE * max(smooth_time,
                                                   signal_filter.filter_window)

    def _estimate_steady_state(self, forces):
        np = self.numpy
        n = len(forces)
        tail_start = int(n * (1. - self.STEADY_STATE_TAIL))
        if tail_start < 1:
            tail_start = 1
        return np.mean(forces[tail_start:])

    def _check_window_overshoot(self, detrended, accel, force_sign):
        np = self.numpy
        n = len(detrended)
        if n < 2:
            return None
        # Ignore the last half of detrending window, helps detecting strong
        # undershoot when the pressure is still settling in the tail.
        data_end = int(n * (1. - self.STEADY_STATE_TAIL * 0.5))
        data = detrended[:data_end]
        mean_abs = np.mean(np.abs(data))
        if mean_abs < FORCE_EPS:
            return None
        sign = force_sign if accel < 0 else -force_sign
        signed_mean = sign * np.mean(data)
        ratio = signed_mean / mean_abs
        return ratio < self.OVERSHOOT_THRESHOLD, ratio

    def _check_overshoot(self, votes):
        valid = [v for v in votes if v is not None]
        if not valid:
            return False, [], 0
        overshoot_votes = [v[0] for v in valid]
        ratios = [v[1] for v in valid]
        n_overshoot = sum(overshoot_votes)
        has_overshoot = (n_overshoot / len(overshoot_votes)
                         >= self.OVERSHOOT_VOTE_FRACTION)
        return has_overshoot, ratios, n_overshoot

    def _format_ratios(self, ratios):
        if not ratios:
            return 'N/A'
        sorted_ratios = sorted(ratios)
        n_show = max(1, int(len(sorted_ratios) * self.OVERSHOOT_VOTE_FRACTION))
        shown = sorted_ratios[:n_show]
        parts = ['%.4f' % r for r in shown]
        if n_show < len(sorted_ratios):
            parts.append('..')
            parts.append('%.4f' % sorted_ratios[-1])
        return '[' + ','.join(parts) + ']'

    def test_pa(self, gcmd, extruder_test, data_collector,
                extruder_status, signal_filter, pressure_advance, force_sign):
        gcmd.respond_info(
                "Test %d: pressure_advance=%.4f ..."
                % (self._test_count + 1, pressure_advance))
        filament_diameter = extruder_status['filament_diameter']
        smooth_time = extruder_status['smooth_time']
        extruder = data_collector.extruder
        self.gcode.run_script_from_command(
            "SET_PRESSURE_ADVANCE ADVANCE=%.6f" % pressure_advance)
        old_pa_flag = extruder.set_enable_pa_for_extrude_only_moves(True)
        try:
            extruder_moves = extruder_test.gen_test(
                gcmd, filament_diameter, full_purge=not self._extruder_purged)
            self._extruded += extruded_length(extruder_moves)
            velocities = [v for _, v in extruder_moves]
            all_samples, all_moves = data_collector.collect(
                lambda: extruder_test.run_test(extruder_moves))
        finally:
            extruder.set_enable_pa_for_extrude_only_moves(old_pa_flag)
        self._extruder_purged = True
        accel_moves = self._filter_accel_moves(all_moves)
        if not accel_moves:
            raise self.printer.command_error("No move data captured")
        match_window = 2. * self._get_force_settle_time(smooth_time,
                                                        signal_filter)
        windows = _match_samples_to_moves(
                accel_moves, all_samples, match_window)
        if not windows:
            raise self.printer.command_error(
                "No force samples matched to extruder moves")
        smoothed_windows = _smooth_windows(self.numpy, windows, signal_filter)
        vel_groups = _group_windows_by_velocity(smoothed_windows)
        vel_results = []
        detected_overshoot = False
        for vk, group in vel_groups.items():
            votes = []
            for window in group:
                steady = self._estimate_steady_state(window.data)
                detrended = window.data - steady
                votes.append(self._check_window_overshoot(
                    detrended, window.accel, force_sign))
            has_overshoot, ratios, n_overshoot = self._check_overshoot(votes)
            vel_results.append(PATestVelocityResult(
                velocity=vk, overshoot=has_overshoot,
                ratios=ratios, n_overshoot=n_overshoot))
            if has_overshoot:
                detected_overshoot = True
            logging.info(
                    "PA=%.4f vel=%.2f overshoot=%d n_overshoot=%d ratios=%s" % (
                        pressure_advance, vk, has_overshoot, n_overshoot,
                        self._format_ratios(ratios)))
        self._test_count += 1
        gcmd.respond_info("Tested pressure_advance=%.4f -> %s" % (
            pressure_advance,
            'overshoot' if detected_overshoot else 'no overshoot'))
        return PATestResult(
            pressure_advance=pressure_advance,
            overshoot=detected_overshoot,
            vel_results=vel_results)

    def _find_overshoot(self, test_cb, posterior):
        # Increase PA until overshoot is confirmed twice
        pa = self.PA_SEARCH_START
        prev_overshoot = False
        while pa <= self.PA_SEARCH_MAX:
            res = test_cb(pa)
            posterior.update(pa, res.overshoot)
            if res.overshoot and prev_overshoot:
                return
            prev_overshoot = res.overshoot
            pa = min(pa * 2., pa + self.PA_SEARCH_MAX_STEP)
        raise self.printer.command_error(
            "No overshoot detected up to pressure_advance=%.2f. "
            "Check sensor or try a higher flow rate."
            % self.PA_SEARCH_MAX)

    def _bayesian_search(self, test_cb, posterior):
        # Test at the posterior median (maximum information gain)
        # until the 95% CI is narrower than the adaptive tolerance
        pa_estimate = posterior.median()
        while self._test_count < self.PA_MAX_TESTS:
            res = test_cb(pa_estimate)
            posterior.update(pa_estimate, res.overshoot)
            pa_estimate = posterior.median()
            ci_lo, ci_hi = posterior.ci(0.95)
            tol = max(self.PA_CI_ABS_TOL, self.PA_CI_REL_TOL * pa_estimate)
            logging.info(
                    "Posterior: pa_estimate=%.4f 95%% CI=[%.4f, %.4f] tol=%.4f"
                    % (pa_estimate, ci_lo, ci_hi, tol))
            if ci_hi - ci_lo < tol:
                break
        return posterior

    def _search_optimal_pa(self, gcmd, extruder_test, data_collector,
                           extruder_status, signal_filter, force_sign,
                           pa_range=None):
        results = []
        def test_cb(pa):
            res = self.test_pa(
                gcmd, extruder_test, data_collector,
                extruder_status, signal_filter, pa, force_sign)
            results.append(res)
            return res
        # A user-supplied PA_RANGE acts as the prior support; otherwise
        # find the overshoot region first and refine it via the posterior
        if pa_range is not None:
            pa_min, pa_max = pa_range
        else:
            pa_min, pa_max = 0., self.PA_SEARCH_MAX
        posterior = PAPosterior(self.numpy, pa_min, pa_max)
        if pa_range is None:
            self._find_overshoot(test_cb, posterior)
        self._bayesian_search(test_cb, posterior)
        return posterior, results

    def _log_search_stats(self, results, optimal_pa, corrected_pa, area, ci90):
        rows = []
        for idx, res in enumerate(results):
            for vr in res.vel_results:
                rows.append((
                    idx + 1, res.pressure_advance, vr.velocity,
                    vr.overshoot, vr.n_overshoot,
                    self._format_ratios(vr.ratios)))
        rows.sort(key=lambda r: (r[1], r[2]))
        logging.info("--- PA Search Details ---")
        logging.info("  %-4s %-10s %-8s %-10s %-42s",
                      '#', 'PA', 'vel', 'overshoot', 'ratios')
        logging.info("  " + "-" * 76)
        prev_pa = None
        marked_optimal = False
        for tnum, pa, vk, is_overshoot, n_overshoot, ratio_str in rows:
            if not marked_optimal and pa >= optimal_pa:
                logging.info("  >> optimal PA ~ %.4f << " % optimal_pa)
                marked_optimal = True
            label = ('Y (v=%d)' if is_overshoot else 'N (v=%d)') % n_overshoot
            if pa != prev_pa:
                logging.info("  %-4d %-10.4f %-8.2f %-10s %-42s" % (
                    tnum, pa, vk, label, ratio_str))
                prev_pa = pa
            else:
                logging.info("  %-4s %-10s %-8.2f %-10s %-42s" % (
                    '', '', vk, label, ratio_str))
        ci_lo, ci_hi = ci90
        logging.info("  90%% CI: [%.4f, %.4f] (width %.4f)" % (ci_lo, ci_hi,
                                                               ci_hi - ci_lo))
        logging.info(
                "  Simulation-corrected PA: %.4f (raw: %.4f)" % (
                    corrected_pa, optimal_pa))

    # Simulation helpers for PA correction

    def _calc_pa(self, times, positions, extruder_pa, smooth_time):
        # Calculate PA-compensated extruder positions
        np = self.numpy
        pa_dt = extruder_pa / self.SIMULATION_SEG_TIME
        pos_diffs = np.diff(positions)
        pa_positions = positions + pa_dt * np.append(pos_diffs, pos_diffs[-1])
        pa_filter = TriangularWindowFilter(np, smooth_time)
        # Smooth velocity and not positions, since triangular filter will smooth
        # linear function incorrectly at boundaries (result is non-linear)
        return np.cumsum(np.append(
            pa_positions[0], pa_filter.smooth(times, np.diff(pa_positions))))

    def _calc_nozzle_flow(self, positions, system_pa):
        # Simulate nozzle first-order pressure response:
        # y[i] = (1 - dt_pa) * y[i - 1] + dt_pa * positions[i], y[-1] = 0.
        np = self.numpy
        n = len(positions)
        if n == 0:
            return np.empty(0, dtype=np.float64)
        dt_pa = self.SIMULATION_SEG_TIME / system_pa
        a = 1.0 - dt_pa
        out = np.empty(n, dtype=np.float64)
        chunk = (
            min(n, int(math.log(16.0) / max(-math.log(a), 1e-12)))
            if 0.0 < a < 1.0
            else 0
        )
        if chunk >= 32:
            powers = a ** np.arange(1, chunk + 1, dtype=np.float64)
            inv_powers = 1.0 / powers
            y_prev = 0.0
            for start in range(0, n, chunk):
                seg = positions[start:start + chunk]
                m = len(seg)
                out[start:start + m] = powers[:m] * (
                    y_prev + np.cumsum(dt_pa * seg * inv_powers[:m]))
                y_prev = out[start + m - 1]
            return out
        last = 0.0
        for i in range(n):
            last = a * last + dt_pa * positions[i]
            out[i] = last
        return out

    def _simulate_velocity_step(self, slow_vel, fast_vel, accel, smooth_time,
                                signal_filter):
        # Generate a synthetic velocity step from slow to fast velocity
        np = self.numpy
        seg_time = self.SIMULATION_SEG_TIME
        accel_time = (fast_vel - slow_vel) / accel
        settle_time = self._get_force_settle_time(smooth_time, signal_filter)
        total_duration = 2. * settle_time + accel_time
        n_samples = int(total_duration / seg_time + 0.5)
        times = np.arange(n_samples, dtype=np.float64) * seg_time
        accel_start = settle_time
        accel_end = accel_start + accel_time
        velocities = np.where(times > accel_end, fast_vel, slow_vel + np.where(
            times < accel_start, 0., accel * (times - accel_start)))
        return times, velocities

    def _simulate_force_from_pa(self, times, smoothed_pa, system_pa,
                                signal_filter):
        actual_pos = self._calc_nozzle_flow(smoothed_pa, system_pa)
        # Force in mm (without stiffness coefficient)
        force = smoothed_pa - actual_pos
        filtered_force = signal_filter.smooth(times, force)
        steady = self._estimate_steady_state(filtered_force)
        return filtered_force - steady

    def _find_corrected_pa(self, detected_pa, smooth_time, signal_filter,
                           slow_velocity, fast_velocity, accel):
        # Binary search over system_pa to find corrected PA value
        np = self.numpy
        times, velocities = self._simulate_velocity_step(
            slow_velocity, fast_velocity, accel, smooth_time, signal_filter)
        cmd_pos = np.cumsum(velocities) * self.SIMULATION_SEG_TIME
        smoothed_pa = self._calc_pa(times, cmd_pos, detected_pa, smooth_time)
        def sim_test_cb(system_pa):
            detrended = self._simulate_force_from_pa(
                times, smoothed_pa, system_pa, signal_filter)
            # accel and force_sign values are hardcoded conventions to
            # represent a generated acceleration direction and matching force
            res = self._check_window_overshoot(
                detrended, accel=1., force_sign=1.)
            if res is None:
                return False
            return res[0]
        left = detected_pa * self.PA_CORRECTED_REL_START
        right = detected_pa
        if not sim_test_cb(left) or sim_test_cb(right):
            return detected_pa
        while True:
            m = 0.5 * (left + right)
            tol = max(self.PA_CORRECTED_ABS_TOL, self.PA_CORRECTED_REL_TOL * m)
            if right - left <= tol:
                return m
            if sim_test_cb(m):
                left = m
            else:
                right = m

    def _respond(self, gcmd, optimal_pa, corrected_pa, pa_range):
        lines = ["Search complete: %d tests, pressure_advance=%.4f "
                 "(extruded %.0fmm of filament)" % (
                     self._test_count, optimal_pa, self._extruded)]
        if optimal_pa < PA_WARNING_LOW:
            lines.append(
                "WARNING: tuned PA is very low (%.4f). This may indicate "
                "an issue with the sensor, hotend, or filament." % optimal_pa)
        if self.PA_WARNING_HIGH_MARGIN + optimal_pa > self.PA_SEARCH_MAX:
            lines.append(
                "WARNING: tuned PA is very high (%.4f, limit=%.2f). This "
                "may indicate an issue with the sensor, hotend, or filament."
                % (optimal_pa, self.PA_SEARCH_MAX))
        if corrected_pa is not None:
            lines.append("PA correction: pressure_advance=%.4f" % corrected_pa)
            lines.append("(accounts for force data filtering)")
        if pa_range is not None:
            lo, hi = pa_range
            warn_range = 0.5 * (lo + hi) * self.PA_RANGE_WARNING_FRACTION
            if hi < self.PA_SEARCH_MAX and hi - optimal_pa <= warn_range:
                lines.append(
                    "WARNING: tuned PA is too close to PA_RANGE upper "
                    "bound (%.4f). The optimal value may be higher." % hi)
            if lo > 0 and optimal_pa - lo <= warn_range:
                lines.append(
                    "WARNING: tuned PA is too close to PA_RANGE lower "
                    "bound (%.4f). The optimal value may be lower." % lo)
        gcmd.respond_info("\n".join(lines))

    def _parse_pa_range(self, gcmd):
        raw = gcmd.get('PA_RANGE', None)
        if raw is None:
            return None
        parts = [v.strip() for v in raw.split(',')]
        if len(parts) != 2:
            raise self.printer.command_error(
                "PA_RANGE requires two comma-separated values (min,max)")
        try:
            lo, hi = float(parts[0]), float(parts[1])
        except ValueError:
            raise self.printer.command_error(
                "PA_RANGE: invalid numeric value in '%s'" % raw)
        if lo < 0:
            raise self.printer.command_error(
                "PA_RANGE: min must be non-negative")
        if hi > self.PA_SEARCH_MAX:
            raise self.printer.command_error(
                "PA_RANGE: max exceeds search limit (%.2f)"
                % self.PA_SEARCH_MAX)
        if lo >= hi:
            raise self.printer.command_error(
                "PA_RANGE: min must be less than max")
        return (lo, hi)

    def _test_force_sign(self, gcmd, extruder_test, data_collector,
                         filament_diameter):
        seg_time = extruder_test.segment_time.get(gcmd)
        extruder_moves = extruder_test.gen_test(
                gcmd, filament_diameter, full_purge=True,
                test_repetitions=0, gen_force_sig_test=True)
        self._extruded += extruded_length(extruder_moves)
        all_samples, all_moves = data_collector.collect(
                lambda: extruder_test.run_test(extruder_moves))
        force_sign = detect_force_sign(all_samples, all_moves)
        self._extruder_purged = True
        if not force_sign:
            raise gcmd.error("Could not detect the sensor force direction."
                            " Check sensor and filament and try again.")
        return force_sign

    def run(self, gcmd, extruder_test, data_collector, extruder_status,
            signal_filter, force_sign):
        self.last_measured_pressure_advance = None
        self.last_corrected_pressure_advance = None
        if extruder_test.get_flows(gcmd) is not None:
            raise gcmd.error(
                "FLOWS is only supported by METHOD=step_response")
        self._extruder_purged = False
        self._extruded = 0.
        self._test_count = 0
        filament_diameter = extruder_status['filament_diameter']
        area = math.pi * (filament_diameter / 2.) ** 2
        smooth_time = extruder_status['smooth_time']
        pa_range = self._parse_pa_range(gcmd)

        accel_limit = extruder_test.get_accel_limit(gcmd, filament_diameter,
                                                    smooth_time)
        prev_adv = extruder_status.get(
            'pressure_advance_base', extruder_status['pressure_advance'])
        prev_exp = extruder_status.get('pressure_advance_flow_exponent', 0.0)
        if prev_exp > 0.0 and prev_adv > 0.0:
            prev_min = extruder_status.get('pressure_advance_min_flow', 1.0)
            min_fmt = "%.2f" if prev_min >= 0.1 else "%.4g"
            restore_cmd = (
                "SET_PRESSURE_ADVANCE ADVANCE=%.6f FLOW_EXPONENT=%.4f"
                " MIN_FLOW=" + min_fmt
            ) % (prev_adv, prev_exp, prev_min)
        else:
            restore_cmd = (
                "SET_PRESSURE_ADVANCE ADVANCE=%.6f FLOW_EXPONENT=0"
                % (prev_adv,)
            )
        extruder = data_collector.extruder
        old_e_accel = extruder.set_extrude_only_accel_limit(accel_limit)
        old_junctions = extruder.set_extrude_only_junctions(True)
        self.gcode.run_script_from_command(
            "SET_PRESSURE_ADVANCE ADVANCE=0 FLOW_EXPONENT=0")

        try:
            if not force_sign:
                force_sign = self._test_force_sign(
                        gcmd, extruder_test, data_collector, filament_diameter)
                gcmd.respond_info("Detected extrude_force_sign=%d" % force_sign)
            gcmd.respond_info("Searching for optimal pressure_advance...")
            posterior, results = self._search_optimal_pa(
                gcmd, extruder_test, data_collector,
                extruder_status, signal_filter, force_sign, pa_range)
        finally:
            extruder.set_extrude_only_junctions(old_junctions)
            extruder.set_extrude_only_accel_limit(old_e_accel)
            self.gcode.run_script_from_command(restore_cmd)

        # Use the posterior median as the point estimate: it is unbiased
        # under the multiplicative likelihood model, unlike the mean
        optimal_pa = posterior.median()
        ci90 = posterior.ci(0.90)
        self.last_measured_pressure_advance = float(optimal_pa)
        slow_velocity = extruder_test.get_slow_velocity(gcmd, filament_diameter)
        fast_velocity = extruder_test.get_fast_velocity(gcmd, filament_diameter)
        corrected_pa = self._find_corrected_pa(
                optimal_pa, smooth_time, signal_filter,
                slow_velocity, fast_velocity, accel_limit)
        self._log_search_stats(results, optimal_pa, corrected_pa, area, ci90)
        if (abs(corrected_pa - optimal_pa) <
            self.CORRECTION_MIN_FRACTION * optimal_pa):
            corrected_pa = None
        self._respond(gcmd, optimal_pa, corrected_pa, pa_range)
        if corrected_pa is not None:
            self.last_corrected_pressure_advance = float(corrected_pa)
        return corrected_pa or optimal_pa

    def get_status(self, eventtime):
        status = {}
        if self.last_measured_pressure_advance is not None:
            status['last_measured_pressure_advance'] = \
                    [self.last_measured_pressure_advance]
        if self.last_corrected_pressure_advance is not None:
            status['last_corrected_pressure_advance'] = \
                    self.last_corrected_pressure_advance
        return status


class PATester:
    def __init__(self, config):
        self.printer = config.get_printer()
        try:
            self.numpy = importlib.import_module('numpy')
        except ImportError:
            raise self.printer.command_error(
                "Failed to import `numpy` module, make sure it was "
                "installed via `~/klippy-env/bin/pip install`")
        # Accepted for backwards compatibility with existing configs; scipy is
        # no longer used.
        config.getboolean('use_scipy', False)
        self.force_sensor = config.get('force_sensor', None)
        self.extruder = config.get('extruder', None)
        self.filter_window = FloatParam(config, 'filter_window', 0.01,
                                        above=0.0, maxval=0.04)
        self.methods = {
                'step_response': StepResponseTest(self.printer, self.numpy),
                'search_overshoot': SearchOvershootTest(
                    self.printer, self.numpy),
            }
        self.default_method = config.getchoice(
            'method', list(self.methods.keys()), 'step_response')
        self.extruder_test = PACalibrationExtruderTest(config)
        self.force_sign = IntParam(config, 'extrude_force_sign', 0,
                                   minval=-1, maxval=1)
        self.last_pressure_advance = None
        self.last_pressure_advance_curve = None
        self.last_pa_test_method_name = None
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command(
                "TEST_PRESSURE_ADVANCE", self.cmd_TEST_PRESSURE_ADVANCE,
                desc=self.cmd_TEST_PRESSURE_ADVANCE_help)
        self.gcode.register_command(
                "PA_CALIBRATE", self.cmd_PA_CALIBRATE,
                desc=self.cmd_PA_CALIBRATE_help)

    def _resolve_extruder(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        active_extruder = toolhead.get_extruder()
        if active_extruder is None:
            raise self.printer.command_error(
                "No active extruder, the tested extruder must be activated")
        active_name = active_extruder.get_name()
        name = gcmd.get('EXTRUDER', self.extruder)
        if name is None:
            name = active_name
        elif name != active_name:
            raise self.printer.command_error(
                "Another extruder '%s' is currently active" % (active_name,))
        extruder = self.printer.lookup_object(name, None)
        if extruder is None:
            raise self.printer.command_error(
                "Extruder '%s' not found" % (name,))
        return ExtruderAdapter(extruder)

    def _resolve_loadcell(self, gcmd):
        name = gcmd.get('FORCE_SENSOR', self.force_sensor)
        if name is None:
            name = self._auto_detect_loadcell()
        if name is None:
            raise self.printer.command_error(
                "No loadcell: configure 'force_sensor' in [pa_tester] "
                "or pass FORCE_SENSOR= to PA_CALIBRATE")
        obj = self.printer.lookup_object(name, None)
        if obj is None:
            raise self.printer.command_error(
                "Force sensor '%s' not found" % (name,))
        if hasattr(obj, 'get_load_cell'):
            loadcell = obj.get_load_cell()
        elif hasattr(obj, '_load_cell'):
            # [load_cell_probe] keeps its LoadCell private
            loadcell = obj._load_cell
        else:
            loadcell = obj
        return loadcell, name

    def _auto_detect_loadcell(self):
        lc_objects = self.printer.lookup_objects("load_cell_probe")
        lc_objects.extend(self.printer.lookup_objects("load_cell"))
        if not lc_objects:
            return None
        if len(lc_objects) > 1:
            names = ', '.join(n for n, o in lc_objects)
            raise self.printer.command_error(
                "Multiple loadcells found (%s): configure 'force_sensor' "
                "in [pa_tester] or pass FORCE_SENSOR= to PA_CALIBRATE"
                % (names,))
        return lc_objects[0][0]

    def get_status(self, eventtime):
        status = {k: v
                  for k, v in {'last_pressure_advance_test':
                                self.last_pa_test_method_name,
                               'last_pressure_advance':
                                self.last_pressure_advance}.items()
                  if v is not None}
        if self.last_pa_test_method_name is not None:
            method = self.methods.get(self.last_pa_test_method_name)
            status.update(method.get_status(eventtime))
        return status

    def _build_apply_cmd(self, pressure_advance, curve=None,
                         extruder_name=None, clear_curve=False):
        if curve is not None:
            min_flow = curve['min_flow']
            min_fmt = "%.2f" if min_flow >= 0.1 else "%.4g"
            parts = [
                "SET_PRESSURE_ADVANCE",
                "ADVANCE=%.6f" % (curve['advance'],),
                "FLOW_EXPONENT=%.4f" % (curve['flow_exponent'],),
                ("MIN_FLOW=" + min_fmt) % (min_flow,),
            ]
            if curve.get('max_flow', 0.0) > 40.0:
                parts.append("MAX_FLOW=%.1f" % (curve['max_flow'] * 1.25,))
        elif pressure_advance is not None:
            parts = [
                "SET_PRESSURE_ADVANCE",
                "ADVANCE=%.6f" % (pressure_advance,),
            ]
            if clear_curve:
                parts.append("FLOW_EXPONENT=0")
        else:
            return None
        if extruder_name and extruder_name != 'extruder':
            parts.append("EXTRUDER=%s" % (extruder_name,))
        return " ".join(parts)

    def _run_pa_test(self, gcmd):
        method_name = gcmd.get('METHOD', self.default_method).lower()
        method = self.methods.get(method_name)
        if method is None:
            raise self.printer.command_error(
                "Unknown method '%s' (available: %s)"
                % (method_name, ', '.join(sorted(self.methods.keys()))))
        extruder = self._resolve_extruder(gcmd)
        loadcell, _ = self._resolve_loadcell(gcmd)
        systime = self.printer.get_reactor().monotonic()
        extruder_status = extruder.get_status(systime)
        if 'smooth_time' not in extruder_status:
            raise gcmd.error("Active extruder does not have a stepper")
        if not extruder_status['can_extrude']:
            raise gcmd.error(
                "Extruder cannot extrude\n"
                "See the 'min_extrude_temp' config option for details")
        collector = PACalibrationDataCollector(self.printer, extruder, loadcell)
        signal_filter = TriangularWindowFilter(
                self.numpy, self.filter_window.get(gcmd))
        force_sign = self.force_sign.get(gcmd)
        self.last_pressure_advance = None
        self.last_pressure_advance_curve = None
        pressure_advance = method.run(
                gcmd, self.extruder_test, collector, extruder_status,
                signal_filter, force_sign)
        if pressure_advance is not None:
            self.last_pressure_advance = float(pressure_advance)
        self.last_pressure_advance_curve = getattr(
                method, 'last_pressure_advance_curve', None)
        self.last_pa_test_method_name = method_name
        was_curve = (
            extruder_status.get('pressure_advance_flow_exponent', 0.0) > 0.0
        )
        return self._build_apply_cmd(
                self.last_pressure_advance, self.last_pressure_advance_curve,
                extruder.get_name(), clear_curve=was_curve)

    cmd_TEST_PRESSURE_ADVANCE_help = "Measures the optimal Pressure Advance" + \
            " for the currently loaded filament using the hotend loadcell"
    def cmd_TEST_PRESSURE_ADVANCE(self, gcmd):
        apply_cmd = self._run_pa_test(gcmd)
        if apply_cmd is not None:
            gcmd.respond_info("To apply:")
            gcmd.respond_raw(apply_cmd)

    cmd_PA_CALIBRATE_help = "Calibrate Pressure Advance for the currently" + \
            " loaded filament using the hotend loadcell"
    def cmd_PA_CALIBRATE(self, gcmd):
        apply_cmd = self._run_pa_test(gcmd)
        self._apply_pa_result(apply_cmd)

    def _apply_pa_result(self, apply_cmd):
        if apply_cmd is not None:
            self.gcode.run_script_from_command(apply_cmd)


def load_config(config):
    return PATester(config)
