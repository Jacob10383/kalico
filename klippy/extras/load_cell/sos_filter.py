# Second Order Sections Filter
#
# Copyright (C) 2025 Gareth Farrington <gareth@waves.ky>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import math
from collections.abc import Callable
from typing import Optional, Union

from klippy.mcu import MCU

MAX_INT32 = 2**31 - 1
MIN_INT32 = -(2**31)


def assert_is_int32(value: int, error: str) -> int:
    if value > MAX_INT32 or value < MIN_INT32:
        raise OverflowError(error)
    return value


# convert a floating point value to a 32 bit fixed point representation
# checks for overflow
def to_fixed_32(value: int, int_bits: int) -> int:
    fractional_bits = 32 - (1 + int_bits)
    fixed_val = int(round(value * (2**fractional_bits)))
    return assert_is_int32(fixed_val, "Fixed point Q%i overflow" % (int_bits,))


def butter_sos(
    order: int, frequency: float, btype: str, fs: float
) -> list[float]:
    if fs <= 0.0:
        raise ValueError("Sample frequency must be positive")
    if frequency <= 0.0 or frequency >= 0.5 * fs:
        raise ValueError(
            "Filter cutoff frequency (%g Hz) must be between 0 and %g Hz"
            % (frequency, 0.5 * fs)
        )
    if btype not in ("lowpass", "highpass"):
        raise ValueError("Unsupported Butterworth filter type: %r" % (btype,))
    k = math.tan(math.pi * frequency / fs)
    if order == 1:
        norm = 1.0 / (1.0 + k)
        if btype == "lowpass":
            b0 = k * norm
            b1 = b0
        else:
            b0 = norm
            b1 = -b0
        a1 = (k - 1.0) * norm
        return [b0, b1, 0.0, 1.0, a1, 0.0]
    if order == 2:
        k2 = k * k
        sq2k = math.sqrt(2.0) * k
        norm = 1.0 / (1.0 + sq2k + k2)
        if btype == "lowpass":
            b0 = k2 * norm
            b1 = 2.0 * b0
        else:
            b0 = norm
            b1 = -2.0 * b0
        a1 = 2.0 * (k2 - 1.0) * norm
        a2 = (1.0 - sq2k + k2) * norm
        return [b0, b1, b0, 1.0, a1, a2]
    raise ValueError("Unsupported Butterworth filter order: %i" % (order,))


def notch_sos(frequency: float, quality: float, fs: float) -> list[float]:
    if fs <= 0.0:
        raise ValueError("Sample frequency must be positive")
    if frequency <= 0.0 or frequency >= 0.5 * fs:
        raise ValueError(
            "Notch frequency (%g Hz) must be between 0 and %g Hz"
            % (frequency, 0.5 * fs)
        )
    if quality <= 0.0:
        raise ValueError("Notch quality factor must be positive")
    w0 = 2.0 * math.pi * frequency / fs
    beta = math.tan(0.5 * w0 / quality)
    gain = 1.0 / (1.0 + beta)
    c = -2.0 * gain * math.cos(w0)
    return [gain, c, gain, 1.0, c, 2.0 * gain - 1.0]


def sosfilt_zi(sections) -> list[list[float]]:
    zi_all: list[list[float]] = []
    scale = 1.0
    for b0, b1, b2, _a0, a1, a2 in sections:
        b_sum = b0 + b1 + b2
        # For DC-blocking sections (b0 + b1 + b2 == 0), solving (I - A) zi
        # directly cancels (1 + a1 + a2), avoiding catastrophic cancellation
        # at very low cutoff/fs ratios.
        if abs(b_sum) <= 1e-15 * (abs(b0) + abs(b1) + abs(b2)):
            z0 = -b0
            z1 = b2
            zi_all.append([z0 * scale, z1 * scale])
            scale = 0.0
        else:
            r0 = b1 - a1 * b0
            r1 = b2 - a2 * b0
            denom = 1.0 + a1 + a2
            z0 = (r0 + r1) / denom
            z1 = r1 - a2 * z0
            zi_all.append([z0 * scale, z1 * scale])
            scale *= b_sum / denom
    return zi_all


# Digital filter designer and container
class DigitalFilter:
    def __init__(
        self,
        sps: Union[float, int],
        cfg_error: Callable[[str], ...],
        highpass: Optional[float] = None,
        highpass_order: int = 1,
        lowpass: Optional[float] = None,
        lowpass_order: int = 1,
        notches: Optional[list[float]] = None,
        notch_quality: float = 2.0,
    ):
        self.filter_sections: list = []
        self.initial_state: list = []
        self.sample_frequency: float = float(sps)
        if not (highpass or lowpass or notches):
            return
        try:
            if highpass:
                self.filter_sections.append(
                    self._butter(highpass, "highpass", highpass_order)
                )
            if lowpass:
                self.filter_sections.append(
                    self._butter(lowpass, "lowpass", lowpass_order)
                )
            for notch_freq in notches or []:
                self.filter_sections.append(
                    self._notch(notch_freq, notch_quality)
                )
            if len(self.filter_sections) > 0:
                self.initial_state = sosfilt_zi(self.filter_sections)
        except ValueError as e:
            raise cfg_error(str(e))

    def _butter(self, frequency: float, btype, order: int):
        return butter_sos(order, frequency, btype, self.sample_frequency)

    def _notch(self, freq, quality):
        return notch_sos(freq, quality, self.sample_frequency)

    def get_filter_sections(self):
        return self.filter_sections

    def get_initial_state(self):
        return self.initial_state


# container that accepts SciPy formatted SOS filter data and converts it to a
# selected fixed point representation. This data could come from DigitalFilter,
# static data, config etc.
class FixedPointSosFilter:
    # filter_sections is an array of SciPy formatted SOS filter sections (sos)
    # initial_state is an array of SciPy formatted SOS state sections (zi)
    def __init__(
        self,
        filter_sections=None,
        initial_state=None,
        coeff_int_bits: int = 2,
        value_int_bits: int = 15,
    ):
        filter_sections = [] if filter_sections is None else filter_sections
        initial_state = [] if initial_state is None else initial_state
        num_sections = len(filter_sections)
        num_state = len(initial_state)
        if num_state != num_sections:
            raise ValueError(
                "The number of filter sections (%i) and state "
                "sections (%i) must be equal" % (num_sections, num_state)
            )
        self._coeff_int_bits = self._validate_int_bits(coeff_int_bits)
        self._value_int_bits = self._validate_int_bits(value_int_bits)
        self._filter = self._convert_filter(filter_sections)
        self._state = self._convert_state(initial_state)

    def get_filter_sections(self):
        return self._filter

    def get_initial_state(self):
        return self._state

    def get_coeff_int_bits(self) -> int:
        return self._coeff_int_bits

    def get_value_int_bits(self) -> int:
        return self._value_int_bits

    def get_num_sections(self) -> int:
        return len(self._filter)

    @staticmethod
    def _validate_int_bits(int_bits: int) -> int:
        if int_bits < 1 or int_bits > 30:
            raise ValueError(
                "The number of integer bits (%i) must be a"
                " value between 1 and 30" % (int_bits,)
            )
        return int_bits

    # convert the SciPi SOS filters to fixed point format
    def _convert_filter(self, filter_sections):
        sos_fixed = []
        for section in filter_sections:
            nun_coeff = len(section)
            if nun_coeff != 6:
                raise ValueError(
                    "The number of filter coefficients is %i"
                    ", must be 6" % (nun_coeff,)
                )
            fixed_section = []
            for col, coeff in enumerate(section):
                if col != 3:  # omit column 3
                    fixed_coeff = to_fixed_32(coeff, self._coeff_int_bits)
                    fixed_section.append(fixed_coeff)
                elif coeff != 1.0:  # double check colum 3 is always 1.0
                    raise ValueError(
                        "Coefficient 3 is expected to be 1.0"
                        " but was %f" % (coeff,)
                    )
            sos_fixed.append(fixed_section)
        return sos_fixed

    # convert the SOS filter state matrix (zi) to fixed point format
    def _convert_state(self, filter_state):
        sos_state = []
        for section in filter_state:
            nun_states = len(section)
            if nun_states != 2:
                raise ValueError(
                    "The number of state elements is %i, must be 2"
                    % (nun_states,)
                )
            fixed_state = []
            for col, value in enumerate(section):
                fixed_state.append(to_fixed_32(value, self._value_int_bits))
            sos_state.append(fixed_state)
        return sos_state


# Control an `sos_filter` object on the MCU
class SosFilter:
    # fixed_point_filter should be an FixedPointSosFilter instance. A filter of
    # size 0 will create a passthrough filter.
    # max_sections should be the largest number of sections you expect
    # to use at runtime. The default is the size of the fixed_point_filter.
    def __init__(
        self,
        mcu: MCU,
        cmd_queue,
        fixed_point_filter: FixedPointSosFilter,
        max_sections: Optional[int] = None,
    ):
        self._mcu = mcu
        self._cmd_queue = cmd_queue
        self._oid: int = self._mcu.create_oid()
        self._filter: FixedPointSosFilter = fixed_point_filter
        self._max_sections = max_sections
        if self._max_sections is None:
            self._max_sections = self._filter.get_num_sections()
        self._cmd_set_section = [
            "sos_filter_set_section oid=%d section_idx=%d"
            " sos0=%i sos1=%i sos2=%i sos3=%i sos4=%i",
            "sos_filter_set_section oid=%c section_idx=%c"
            " sos0=%i sos1=%i sos2=%i sos3=%i sos4=%i",
        ]
        self._cmd_config_state = [
            "sos_filter_set_state oid=%d section_idx=%d state0=%i state1=%i",
            "sos_filter_set_state oid=%c section_idx=%c state0=%i state1=%i",
        ]
        self._cmd_activate = [
            "sos_filter_set_active oid=%d n_sections=%d coeff_int_bits=%d",
            "sos_filter_set_active oid=%c n_sections=%c coeff_int_bits=%c",
        ]
        self._mcu.register_config_callback(self._build_config)

    def _build_config(self):
        cmds = [
            self._cmd_set_section,
            self._cmd_config_state,
            self._cmd_activate,
        ]
        for cmd in cmds:
            cmd.append(self._mcu.lookup_command(cmd[1], cq=self._cmd_queue))

    def get_oid(self) -> int:
        return self._oid

    # create an uninitialized filter object on the MCU
    def create_filter(self):
        self._mcu.add_config_cmd(
            "config_sos_filter oid=%d max_sections=%d"
            % (self._oid, self._max_sections)
        )
        self._configure_filter(is_init=True)

    # either setup an init command or send the command based on a flag
    def _cmd(self, command, args, is_init=False):
        if is_init:
            self._mcu.add_config_cmd(command[0] % args, is_init=True)
        else:
            command[2].send(args)

    def _set_filter_sections(self, is_init=False):
        for i, section in enumerate(self._filter.get_filter_sections()):
            args = (
                self._oid,
                i,
                section[0],
                section[1],
                section[2],
                section[3],
                section[4],
            )
            self._cmd(self._cmd_set_section, args, is_init)

    def _set_filter_state(self, is_init=False):
        for i, state in enumerate(self._filter.get_initial_state()):
            args = (self._oid, i, state[0], state[1])
            self._cmd(self._cmd_config_state, args, is_init)

    def _activate_filter(self, is_init=False):
        args = (
            self._oid,
            self._filter.get_num_sections(),
            self._filter.get_coeff_int_bits(),
        )
        self._cmd(self._cmd_activate, args, is_init)

    # configure the filter sections on the mcu
    # filters should be an array of filter sections in SciPi SOS format
    # sos_filter_state should be an array of zi filter state elements
    def _configure_filter(self, is_init=False):
        num_sections = self._filter.get_num_sections()
        if num_sections > self._max_sections:
            raise ValueError(
                "Too many filter sections: %i, The max is %i"
                % (
                    num_sections,
                    self._max_sections,
                )
            )
        # convert to fixed point to find errors
        # no errors, state is accepted
        # configure MCU filter and activate
        self._set_filter_sections(is_init)
        self._set_filter_state(
            is_init,
        )
        self._activate_filter(is_init)

    # Change the filter coefficients and state at runtime
    # fixed_point_filter should be an FixedPointSosFilter instance
    def change_filter(self, fixed_point_filter: FixedPointSosFilter):
        self._filter = fixed_point_filter
        self._configure_filter(False)

    # Resets the filter state back to initial conditions at runtime
    def reset_filter(self):
        self._set_filter_state(False)
        self._activate_filter(False)
