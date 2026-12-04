# Code for handling printer nozzle extruders
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math

from klippy import chelper, stepper

from ..extras.danger_options import get_danger_options

PA_CURVE_DEFAULT_MIN_FLOW = 1.0
PA_CURVE_DEFAULT_MAX_FLOW = 50.0
PA_CURVE_MIN_KNOTS = 129
PA_CURVE_MAX_KNOTS = 1025
PA_MAX_SMOOTH_TIME = 10.0
PA_LIVE_HOLD_TIME = 1.5


def _build_power_law_curve(
    advance, flow_exponent, min_flow, max_flow, filament_area
):
    if not (advance > 0.0 and 0.0 < flow_exponent < 1.0):
        raise ValueError("Invalid power-law pressure advance parameters")
    if not (min_flow > 0.0 and max_flow > min_flow and filament_area > 0.0):
        raise ValueError("Invalid flow bounds for pressure advance curve")
    n_knots = min(
        PA_CURVE_MAX_KNOTS,
        max(
            PA_CURVE_MIN_KNOTS,
            int(math.ceil(2.0 * max_flow / min_flow)) + 1,
        ),
    )
    v_max = max_flow / filament_area
    vel_step = v_max / (n_knots - 1)
    q0_2 = min_flow * min_flow
    half_neg_n = -0.5 * flow_exponent
    advances = [0.0] * n_knots
    slopes = [0.0] * n_knots
    for i in range(n_knots):
        v = i * vel_step
        q = v * filament_area
        r2 = q * q + q0_2
        pa = advance * (r2**half_neg_n)
        advances[i] = v * pa
        slopes[i] = pa * (1.0 - flow_exponent * (q * q) / r2)
    for i in range(n_knots - 1):
        dy = advances[i + 1] - advances[i]
        limit = 3.0 * dy
        if (
            vel_step * slopes[i] > limit
            or vel_step * slopes[i + 1] > limit
        ):
            raise ValueError(
                "MIN_FLOW (%.3f) is too small relative to MAX_FLOW (%.3f)"
                % (min_flow, max_flow)
            )
    return n_knots, vel_step, advances, slopes


class ExtruderStepper:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.pressure_advance = self.pressure_advance_smooth_time = 0.0
        self.pressure_advance_flow_exponent = 0.0
        self.pressure_advance_min_flow = PA_CURVE_DEFAULT_MIN_FLOW
        self.pressure_advance_max_flow = PA_CURVE_DEFAULT_MAX_FLOW
        self._last_live_pa = None
        self._last_live_pa_time = 0.0
        self.config_pa = config.getfloat("pressure_advance", 0.0, minval=0.0)
        self.config_smooth_time = config.getfloat(
            "pressure_advance_smooth_time",
            0.040,
            above=0.0,
            maxval=get_danger_options().override_pressure_advance_smooth_time_max,
        )
        config.getboolean("per_move_pressure_advance", False)
        config.deprecate("per_move_pressure_advance")
        # Setup stepper
        self.stepper = stepper.PrinterStepper(config)
        ffi_main, ffi_lib = chelper.get_ffi()
        self.sk_extruder = ffi_main.gc(
            ffi_lib.extruder_stepper_alloc(), ffi_lib.extruder_stepper_free
        )
        self.stepper.set_stepper_kinematics(self.sk_extruder)
        self.motion_queue = None
        # Register commands
        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect
        )
        gcode = self.printer.lookup_object("gcode")
        if self.name == "extruder":
            gcode.register_mux_command(
                "SET_PRESSURE_ADVANCE",
                "EXTRUDER",
                None,
                self.cmd_default_SET_PRESSURE_ADVANCE,
                desc=self.cmd_SET_PRESSURE_ADVANCE_help,
            )
        gcode.register_mux_command(
            "SET_PRESSURE_ADVANCE",
            "EXTRUDER",
            self.name,
            self.cmd_SET_PRESSURE_ADVANCE,
            desc=self.cmd_SET_PRESSURE_ADVANCE_help,
        )
        gcode.register_mux_command(
            "SET_EXTRUDER_ROTATION_DISTANCE",
            "EXTRUDER",
            self.name,
            self.cmd_SET_E_ROTATION_DISTANCE,
            desc=self.cmd_SET_E_ROTATION_DISTANCE_help,
        )
        gcode.register_mux_command(
            "SYNC_EXTRUDER_MOTION",
            "EXTRUDER",
            self.name,
            self.cmd_SYNC_EXTRUDER_MOTION,
            desc=self.cmd_SYNC_EXTRUDER_MOTION_help,
        )

    def _handle_connect(self):
        self._set_pressure_advance(self.config_pa, self.config_smooth_time)

    def _eval_live_pa(self, flow):
        n = self.pressure_advance_flow_exponent
        q0_2 = self.pressure_advance_min_flow**2
        q = min(max(0.0, flow), self.pressure_advance_max_flow)
        r2 = q * q + q0_2
        pa = self.pressure_advance * (r2 ** (-0.5 * n))
        if flow > q:
            tail_m = pa * (1.0 - n * (q * q) / r2)
            pa = (q * pa + tail_m * (flow - q)) / flow
        return round(pa, 4)

    def _get_live_pressure_advance(self, eventtime):
        if not (self.pressure_advance and self.pressure_advance_flow_exponent):
            return self.pressure_advance
        mr = self.printer.lookup_object("motion_report", None)
        th = self.printer.lookup_object("toolhead", None)
        if mr is not None and th is not None:
            active = th.get_extruder()
            if (
                active.get_name() == (self.motion_queue or self.name)
                and hasattr(active, "filament_area")
            ):
                vel = mr.get_status(eventtime).get("live_extruder_velocity", 0.0)
                if vel > 0.0:
                    self._last_live_pa = self._eval_live_pa(
                        vel * active.filament_area
                    )
                    self._last_live_pa_time = eventtime
                    return self._last_live_pa
        if (
            self._last_live_pa is not None
            and eventtime - self._last_live_pa_time < PA_LIVE_HOLD_TIME
        ):
            return self._last_live_pa
        self._last_live_pa = None
        return self._eval_live_pa(0.0)

    def get_status(self, eventtime):
        return {
            "pressure_advance": self._get_live_pressure_advance(eventtime),
            "pressure_advance_base": self.pressure_advance,
            "pressure_advance_flow_exponent": (
                self.pressure_advance_flow_exponent
            ),
            "pressure_advance_min_flow": self.pressure_advance_min_flow,
            "smooth_time": self.pressure_advance_smooth_time,
            "motion_queue": self.motion_queue,
        }

    def find_past_position(self, print_time):
        mcu_pos = self.stepper.get_past_mcu_position(print_time)
        return self.stepper.mcu_to_commanded_position(mcu_pos)

    def sync_to_extruder(self, extruder_name):
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.flush_step_generation()
        motion_queuing = self.printer.lookup_object("motion_queuing")
        if not extruder_name:
            self.stepper.set_trapq(None)
            self.motion_queue = None
            motion_queuing.check_step_generation_scan_windows()
            return
        extruder = self.printer.lookup_object(extruder_name, None)
        if extruder is None or not isinstance(extruder, PrinterExtruder):
            raise self.printer.command_error(
                "'%s' is not a valid extruder." % (extruder_name,)
            )
        self.stepper.set_position([extruder.last_position, 0.0, 0.0])
        self.stepper.set_trapq(extruder.get_trapq())
        self.motion_queue = extruder_name
        motion_queuing.check_step_generation_scan_windows()

    def set_rotation_distance(self, rotation_dist):
        self.stepper.set_rotation_distance(rotation_dist)

    def get_rotation_distance(self):
        _, rotation_dist = self.stepper.get_rotation_distance()
        return rotation_dist

    def _get_filament_area(self):
        extruder = None
        if self.motion_queue:
            extruder = self.printer.lookup_object(self.motion_queue, None)
        if extruder is None:
            extruder = self.printer.lookup_object(self.name, None)
        if extruder is None or not hasattr(extruder, "filament_area"):
            extruder = self.printer.lookup_object("toolhead").get_extruder()
        if not hasattr(extruder, "filament_area"):
            raise self.printer.command_error(
                "Unable to determine filament area for '%s'" % (self.name,)
            )
        return extruder.filament_area

    def _set_pressure_advance(
        self,
        pressure_advance,
        smooth_time,
        flow_exponent=0.0,
        min_flow=None,
        max_flow=None,
    ):
        if min_flow is None:
            min_flow = self.pressure_advance_min_flow
        if max_flow is None:
            max_flow = self.pressure_advance_max_flow
        old_smooth_time = self.pressure_advance_smooth_time
        if not self.pressure_advance:
            old_smooth_time = 0.0
        new_smooth_time = smooth_time
        if not pressure_advance:
            new_smooth_time = 0.0
            flow_exponent = 0.0
        use_curve = bool(pressure_advance and flow_exponent)
        toolhead = self.printer.lookup_object("toolhead")
        ffi_main, ffi_lib = chelper.get_ffi()
        if use_curve:
            if new_smooth_time > PA_MAX_SMOOTH_TIME:
                raise self.printer.command_error(
                    "SMOOTH_TIME (%.3f) exceeds maximum (%.1f) for"
                    " pressure advance curve"
                    % (new_smooth_time, PA_MAX_SMOOTH_TIME)
                )
            filament_area = self._get_filament_area()
            try:
                n_knots, vel_step, advances, slopes = _build_power_law_curve(
                    pressure_advance,
                    flow_exponent,
                    min_flow,
                    max_flow,
                    filament_area,
                )
            except ValueError as e:
                raise self.printer.command_error(str(e))
            c_adv = ffi_main.new("double[]", advances)
            c_slp = ffi_main.new("double[]", slopes)
            espac = ffi_lib.extruder_set_pressure_advance_curve
            if new_smooth_time != old_smooth_time:
                toolhead.flush_step_generation()
                ret = espac(
                    self.sk_extruder,
                    0.0,
                    new_smooth_time,
                    n_knots,
                    vel_step,
                    c_adv,
                    c_slp,
                )
                if ret:
                    raise self.printer.command_error(
                        "Failed to set pressure advance curve (error %d)"
                        % (ret,)
                    )
                motion_queuing = self.printer.lookup_object("motion_queuing")
                motion_queuing.check_step_generation_scan_windows()
            else:
                def _apply_curve(print_time):
                    ret = espac(
                        self.sk_extruder,
                        print_time,
                        new_smooth_time,
                        n_knots,
                        vel_step,
                        c_adv,
                        c_slp,
                    )
                    if ret:
                        logging.error(
                            "extruder_set_pressure_advance_curve failed: %d",
                            ret,
                        )
                toolhead.register_lookahead_callback(_apply_curve)
        else:
            espa = ffi_lib.extruder_set_pressure_advance
            if new_smooth_time != old_smooth_time:
                # Need full kinematic flush to change the smooth time
                toolhead.flush_step_generation()
                espa(self.sk_extruder, 0.0, pressure_advance, new_smooth_time)
                motion_queuing = self.printer.lookup_object("motion_queuing")
                motion_queuing.check_step_generation_scan_windows()
            else:
                toolhead.register_lookahead_callback(
                    lambda print_time: espa(
                        self.sk_extruder,
                        print_time,
                        pressure_advance,
                        new_smooth_time,
                    )
                )

        self.pressure_advance = pressure_advance
        self.pressure_advance_smooth_time = smooth_time
        self.pressure_advance_flow_exponent = flow_exponent
        self._last_live_pa = None
        if use_curve:
            self.pressure_advance_min_flow = min_flow
            self.pressure_advance_max_flow = max_flow

    cmd_SET_PRESSURE_ADVANCE_help = "Set pressure advance parameters"

    def cmd_default_SET_PRESSURE_ADVANCE(self, gcmd):
        extruder = self.printer.lookup_object("toolhead").get_extruder()
        if extruder.extruder_stepper is None:
            raise gcmd.error("Active extruder does not have a stepper")
        strapq = extruder.extruder_stepper.stepper.get_trapq()
        if strapq is not extruder.get_trapq():
            raise gcmd.error("Unable to infer active extruder stepper")
        extruder.extruder_stepper.cmd_SET_PRESSURE_ADVANCE(gcmd)

    def cmd_SET_PRESSURE_ADVANCE(self, gcmd):
        raw_advance = gcmd.get_float("ADVANCE", None, minval=0.0)
        raw_exp = gcmd.get_float(
            "FLOW_EXPONENT", None, minval=0.0, below=1.0
        )
        raw_min_flow = gcmd.get_float("MIN_FLOW", None, above=0.0)
        raw_max_flow = gcmd.get_float("MAX_FLOW", None, above=0.0)
        raw_smooth_time = gcmd.get_float(
            "SMOOTH_TIME",
            None,
            minval=0.0,
            maxval=get_danger_options().override_pressure_advance_smooth_time_max,
        )
        # Ignore plain ADVANCE= (e.g. from slicer G-code) while adaptive PA is
        # active; pass FLOW_EXPONENT=0 to switch back to linear PA.
        if (
            self.pressure_advance_flow_exponent > 0.0
            and raw_advance is not None
            and raw_exp is None
        ):
            gcmd.respond_info(
                "Adaptive PA active; ignoring ADVANCE=%.6f "
                "(pass FLOW_EXPONENT=0 to switch to linear)" % (raw_advance,)
            )
            raw_advance = None
            if raw_smooth_time is raw_min_flow is raw_max_flow is None:
                return
        flow_exponent = (
            self.pressure_advance_flow_exponent if raw_exp is None else raw_exp
        )
        if raw_advance is not None:
            pressure_advance = raw_advance
        elif raw_exp == 0.0 and self.pressure_advance_flow_exponent > 0.0:
            pressure_advance = self.config_pa
        else:
            pressure_advance = self.pressure_advance
        min_flow = (
            self.pressure_advance_min_flow
            if raw_min_flow is None
            else raw_min_flow
        )
        if raw_max_flow is not None:
            max_flow = raw_max_flow
        elif raw_exp is not None:
            # New curve without explicit MAX_FLOW resets to the default range
            # rather than inheriting a lower MAX_FLOW from an earlier command
            max_flow = max(PA_CURVE_DEFAULT_MAX_FLOW, 2.0 * min_flow)
        else:
            max_flow = max(self.pressure_advance_max_flow, 2.0 * min_flow)
        if pressure_advance and flow_exponent and max_flow <= min_flow:
            raise gcmd.error(
                "MAX_FLOW (%.2f) must be greater than MIN_FLOW (%.2f)"
                % (max_flow, min_flow)
            )
        smooth_time = (
            self.pressure_advance_smooth_time
            if raw_smooth_time is None
            else raw_smooth_time
        )
        self._set_pressure_advance(
            pressure_advance,
            smooth_time,
            flow_exponent=flow_exponent,
            min_flow=min_flow,
            max_flow=max_flow,
        )

        if get_danger_options().log_pressure_advance_changes:
            if self.pressure_advance_flow_exponent:
                msg = (
                    "pressure_advance: %.6f" % self.pressure_advance,
                    "pressure_advance_flow_exponent: %.4f"
                    % self.pressure_advance_flow_exponent,
                    "pressure_advance_min_flow: %.2f"
                    % self.pressure_advance_min_flow,
                    "pressure_advance_smooth_time: %.6f"
                    % self.pressure_advance_smooth_time,
                )
            else:
                msg = (
                    "pressure_advance: %.6f" % self.pressure_advance,
                    "pressure_advance_smooth_time: %.6f"
                    % self.pressure_advance_smooth_time,
                )
            self.printer.set_rollover_info(
                self.name, "%s: %s" % (self.name, (" ".join(msg)))
            )
            gcmd.respond_info("\n".join(msg), log=False)

    cmd_SET_E_ROTATION_DISTANCE_help = "Set extruder rotation distance"

    def cmd_SET_E_ROTATION_DISTANCE(self, gcmd):
        rotation_dist = gcmd.get_float("DISTANCE", None)
        if rotation_dist is not None:
            if not rotation_dist:
                raise gcmd.error("Rotation distance can not be zero")
            invert_dir, orig_invert_dir = self.stepper.get_dir_inverted()
            next_invert_dir = orig_invert_dir
            if rotation_dist < 0.0:
                next_invert_dir = not orig_invert_dir
                rotation_dist = -rotation_dist
            toolhead = self.printer.lookup_object("toolhead")
            toolhead.flush_step_generation()
            self.stepper.set_rotation_distance(rotation_dist)
            self.stepper.set_dir_inverted(next_invert_dir)
        else:
            rotation_dist, spr = self.stepper.get_rotation_distance()
        invert_dir, orig_invert_dir = self.stepper.get_dir_inverted()
        if invert_dir != orig_invert_dir:
            rotation_dist = -rotation_dist
        gcmd.respond_info(
            "Extruder '%s' rotation distance set to %0.6f"
            % (self.name, rotation_dist)
        )

    cmd_SYNC_EXTRUDER_MOTION_help = "Set extruder stepper motion queue"

    def cmd_SYNC_EXTRUDER_MOTION(self, gcmd):
        ename = gcmd.get("MOTION_QUEUE")
        self.sync_to_extruder(ename)
        gcmd.respond_info(
            "Extruder '%s' now syncing with '%s'" % (self.name, ename)
        )


# Tracking for hotend heater, extrusion motion queue, and extruder stepper
class PrinterExtruder:
    def __init__(self, config, extruder_num):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.last_position = 0.0
        # Setup hotend heater
        pheaters = self.printer.load_object(config, "heaters")
        gcode_id = "T%d" % (extruder_num,)
        self.heater = pheaters.setup_heater(config, gcode_id)
        # Setup kinematic checks
        self.nozzle_diameter = config.getfloat("nozzle_diameter", above=0.0)
        filament_diameter = config.getfloat(
            "filament_diameter", minval=self.nozzle_diameter
        )
        self.filament_area = math.pi * (filament_diameter * 0.5) ** 2
        def_max_cross_section = 4.0 * self.nozzle_diameter**2
        def_max_extrude_ratio = def_max_cross_section / self.filament_area
        # None unless set in the config, so SET_NOZZLE_DIAMETER knows
        # whether to recalculate the default
        self.config_max_cross_section = config.getfloat(
            "max_extrude_cross_section", None, above=0.0
        )
        max_cross_section = self.config_max_cross_section
        if max_cross_section is None:
            max_cross_section = def_max_cross_section
        self.max_extrude_ratio = max_cross_section / self.filament_area
        logging.info("Extruder max_extrude_ratio=%.6f", self.max_extrude_ratio)
        toolhead = self.printer.lookup_object("toolhead")
        max_velocity, max_accel = toolhead.get_max_velocity()
        self.max_e_velocity = config.getfloat(
            "max_extrude_only_velocity",
            max_velocity * def_max_extrude_ratio,
            above=0.0,
        )
        self.max_e_accel = config.getfloat(
            "max_extrude_only_accel",
            max_accel * def_max_extrude_ratio,
            above=0.0,
        )
        self.max_e_dist = config.getfloat(
            "max_extrude_only_distance", 50.0, minval=0.0
        )
        self.instant_corner_v = config.getfloat(
            "instantaneous_corner_velocity", 1.0, minval=0.0
        )
        # Setup extruder trapq (trapezoidal motion queue)
        self.motion_queuing = self.printer.load_object(config, "motion_queuing")
        self.trapq = self.motion_queuing.allocate_trapq()
        self.trapq_append = self.motion_queuing.lookup_trapq_append()

        # Setup extruder stepper
        self.extruder_stepper = None
        if (
            config.get("step_pin", None) is not None
            or config.get("dir_pin", None) is not None
            or config.get("rotation_distance", None) is not None
        ):
            self.extruder_stepper = ExtruderStepper(config)
            self.extruder_stepper.stepper.set_trapq(self.trapq)
        # Register commands
        gcode = self.printer.lookup_object("gcode")
        if self.name == "extruder":
            toolhead.set_extruder(self, 0.0)
            gcode.register_command("M104", self.cmd_M104)
            gcode.register_command("M109", self.cmd_M109)
            gcode.register_command("M302", self.cmd_M302)
            gcode.register_mux_command(
                "SET_NOZZLE_DIAMETER",
                "EXTRUDER",
                None,
                self.cmd_default_SET_NOZZLE_DIAMETER,
                desc=self.cmd_SET_NOZZLE_DIAMETER_help,
            )
        gcode.register_mux_command(
            "ACTIVATE_EXTRUDER",
            "EXTRUDER",
            self.name,
            self.cmd_ACTIVATE_EXTRUDER,
            desc=self.cmd_ACTIVATE_EXTRUDER_help,
        )
        gcode.register_mux_command(
            "SET_NOZZLE_DIAMETER",
            "EXTRUDER",
            self.name,
            self.cmd_SET_NOZZLE_DIAMETER,
            desc=self.cmd_SET_NOZZLE_DIAMETER_help,
        )

    def get_status(self, eventtime):
        sts = dict(self.heater.get_status(eventtime))
        sts["can_extrude"] = self.heater.can_extrude
        sts["nozzle_diameter"] = self.nozzle_diameter
        if self.extruder_stepper is not None:
            sts.update(self.extruder_stepper.get_status(eventtime))
        return sts

    def get_name(self):
        return self.name

    def get_heater(self):
        return self.heater

    def get_trapq(self):
        return self.trapq

    def get_axis_gcode_id(self):
        return "E"

    def stats(self, eventtime):
        return self.heater.stats(eventtime)

    def check_move(self, move, ea_index):
        if not self.heater.can_extrude:
            raise self.printer.command_error(
                "Extrude below minimum temp\n"
                "See the 'min_extrude_temp' config option for details"
            )
        axis_r = move.axes_r[ea_index]
        axis_d = move.axes_d[ea_index]
        if (not move.axes_d[0] and not move.axes_d[1]) or axis_r < 0.0:
            # Extrude only move (or retraction move) - limit accel and velocity
            if abs(axis_d) > self.max_e_dist:
                raise self.printer.command_error(
                    "Extrude only move too long (%.3fmm vs %.3fmm)\n"
                    "See the 'max_extrude_only_distance' config"
                    " option for details" % (axis_d, self.max_e_dist)
                )
            inv_extrude_r = 1.0 / abs(axis_r)
            move.limit_speed(
                self.max_e_velocity * inv_extrude_r,
                self.max_e_accel * inv_extrude_r,
            )
        elif axis_r > self.max_extrude_ratio:
            if axis_d <= self.nozzle_diameter * self.max_extrude_ratio:
                # Permit extrusion if amount extruded is tiny
                return
            area = axis_r * self.filament_area
            logging.debug(
                "Overextrude: %s vs %s (area=%.3f dist=%.3f)",
                axis_r,
                self.max_extrude_ratio,
                area,
                move.move_d,
            )
            raise self.printer.command_error(
                "Move exceeds maximum extrusion (%.3fmm^2 vs %.3fmm^2)\n"
                "See the 'max_extrude_cross_section' config option for details"
                % (area, self.max_extrude_ratio * self.filament_area)
            )

    def calc_junction(self, prev_move, move, ea_index):
        diff_r = move.axes_r[ea_index] - prev_move.axes_r[ea_index]
        if diff_r:
            return (self.instant_corner_v / abs(diff_r)) ** 2
        return move.max_cruise_v2

    def process_move(self, print_time, move, ea_index):
        axis_r = move.axes_r[ea_index]
        accel = move.accel * axis_r
        start_v = move.start_v * axis_r
        cruise_v = move.cruise_v * axis_r
        can_pressure_advance = 0.0
        if axis_r > 0.0 and (move.axes_d[0] or move.axes_d[1]):
            can_pressure_advance = 1.0
        # Queue movement (x is extruder movement, y is pressure advance flag)
        self.trapq_append(
            self.trapq,
            print_time,
            move.accel_t,
            move.cruise_t,
            move.decel_t,
            move.start_pos[ea_index],
            0.0,
            0.0,
            1.0,
            can_pressure_advance,
            0.0,
            start_v,
            cruise_v,
            accel,
        )
        self.last_position = move.end_pos[ea_index]

    def find_past_position(self, print_time):
        if self.extruder_stepper is None:
            return 0.0
        return self.extruder_stepper.find_past_position(print_time)

    def cmd_M104(self, gcmd, wait=False):
        # Set Extruder Temperature
        temp = gcmd.get_float("S", 0.0)
        index = gcmd.get_int("T", None, minval=0)
        if index is not None:
            section = "extruder"
            if index:
                section = "extruder%d" % (index,)
            extruder = self.printer.lookup_object(section, None)
            if extruder is None:
                if temp <= 0.0:
                    return
                raise gcmd.error("Extruder not configured")
        else:
            extruder = self.printer.lookup_object("toolhead").get_extruder()
        heater = extruder.get_heater()
        heater.check_not_calibrating()
        pheaters = self.printer.lookup_object("heaters")
        pheaters.set_temperature(heater, temp, wait, gcmd)

    def cmd_M109(self, gcmd):
        # Set Extruder Temperature and Wait
        self.cmd_M104(gcmd, wait=True)

    def cmd_M302(self, gcmd):
        index = gcmd.get_int("T", None, minval=0)
        if index is not None:
            section = "extruder"
            if index:
                section = "extruder%d" % (index,)
            extruder = self.printer.lookup_object(section, None)
            if extruder is None:
                raise gcmd.error("Extruder%d not configured", (index,))
        else:
            extruder = self.printer.lookup_object("toolhead").get_extruder()
        heater = extruder.get_heater()
        cold_extrude = gcmd.get_int("P", None, minval=0, maxval=1)
        min_extrude_temp = gcmd.get_float(
            "S", None, minval=heater.min_temp, maxval=heater.max_temp
        )
        heater.set_cold_extrude(cold_extrude, min_extrude_temp)

    cmd_ACTIVATE_EXTRUDER_help = "Change the active extruder"

    def cmd_ACTIVATE_EXTRUDER(self, gcmd):
        toolhead = self.printer.lookup_object("toolhead")
        if toolhead.get_extruder() is self:
            gcmd.respond_info("Extruder %s already active" % (self.name,))
            return
        gcmd.respond_info("Activating extruder %s" % (self.name,))
        toolhead.flush_step_generation()
        toolhead.set_extruder(self, self.last_position)
        self.printer.send_event("extruder:activate_extruder")

    cmd_SET_NOZZLE_DIAMETER_help = "Set nozzle diameter"

    def cmd_default_SET_NOZZLE_DIAMETER(self, gcmd):
        extruder = self.printer.lookup_object("toolhead").get_extruder()
        extruder.cmd_SET_NOZZLE_DIAMETER(gcmd)

    def cmd_SET_NOZZLE_DIAMETER(self, gcmd):
        diameter = gcmd.get_float("DIAMETER", above=0.0)
        cross_section = gcmd.get_float(
            "MAX_EXTRUDE_CROSS_SECTION", None, above=0.0
        )
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.flush_step_generation()
        self.nozzle_diameter = diameter
        if cross_section is None:
            cross_section = self.config_max_cross_section
        if cross_section is None:
            cross_section = 4.0 * diameter**2
        self.max_extrude_ratio = cross_section / self.filament_area
        msg = (
            "Extruder '%s': nozzle_diameter=%.3f max_extrude_cross_section=%.3f"
            % (self.name, diameter, cross_section)
        )
        gcmd.respond_info(msg)


# Dummy extruder class used when a printer has no extruder at all
class DummyExtruder:
    def __init__(self, printer):
        self.printer = printer

    def check_move(self, move, ea_index):
        raise move.move_error("Extrude when no extruder present")

    def find_past_position(self, print_time):
        return 0.0

    def calc_junction(self, prev_move, move, ea_index):
        return move.max_cruise_v2

    def get_name(self):
        return ""

    def get_heater(self):
        raise self.printer.command_error("Extruder not configured")

    def get_trapq(self):
        return None

    def get_axis_gcode_id(self):
        return "E"


def add_printer_objects(config):
    printer = config.get_printer()
    for i in range(99):
        section = "extruder"
        if i:
            section = "extruder%d" % (i,)
        if not config.has_section(section):
            break
        pe = PrinterExtruder(config.getsection(section), i)
        printer.add_object(section, pe)
