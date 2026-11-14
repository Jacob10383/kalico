"""Multi-point probing takes the retry options it leaves unset from the probe."""

import configparser
from types import SimpleNamespace

import pytest

from klippy.configfile import ConfigWrapper
from klippy.extras import probe


class _Printer:
    def __init__(self):
        self.macro = SimpleNamespace(
            load_template=lambda config, option, default: config.getscript(
                option, default
            )[1]
        )

    def load_object(self, config, name):
        assert name == "gcode_macro"
        return self.macro


class _GCmd:
    def __init__(self, **params):
        self.params = params

    def error(self, message):
        return ValueError(message)

    def get(self, name, default=None, **_):
        return self.params.get(name, default)

    def get_int(self, name, default=None, **_):
        return int(self.params.get(name, default))

    def get_float(self, name, default=None, **_):
        return float(self.params.get(name, default))


def factory(options, section="bed_mesh", access=None):
    parser = configparser.RawConfigParser()
    parser.read_dict({section: options})
    return probe.RetryPolicyFactory(
        ConfigWrapper(
            _Printer(), parser, {} if access is None else access, section
        )
    )


PROBE = {
    "speed": "5",
    "bad_probe_strategy": "circle",
    "bad_probe_retries": "6",
    "pattern_spacing": "3",
    "nozzle_scrubber_gcode": "NOZZLE_CLEAN RETURN=1",
    "scrubbing_frequency": "2",
}


def scrubber(policy):
    config = policy.scrubber.config
    return config.template, config._cfg_scrubbing_frequency


def test_unset_options_come_from_the_probe():
    parent = factory(PROBE, "load_cell_probe")
    policy = factory({"speed": "300"}).customize(_GCmd(), parent=parent)
    assert policy.bad_probe_strategy is probe.RetryStrategy.CIRCLE
    assert (policy.bad_probe_retries, policy.pattern_spacing) == (6, 3.0)
    assert scrubber(policy) == ("NOZZLE_CLEAN RETURN=1", 2)
    # The probe leaves retry_speed to its probing speed, so travel between
    # retries keeps this section's speed.
    assert policy.retry_speed == 300.0


def test_own_options_and_command_parameters_win():
    parent = factory({**PROBE, "retry_speed": "20"}, "load_cell_probe")
    own = factory({"bad_probe_strategy": "retry", "scrubbing_frequency": "1"})
    policy = own.customize(_GCmd(), parent=parent)
    assert policy.bad_probe_strategy is probe.RetryStrategy.RETRY
    assert policy.retry_speed == 20.0
    # The scrubber's G-code and frequency stay together.
    assert scrubber(policy) == ("", 1)
    policy = own.customize(
        _GCmd(BAD_PROBE_STRATEGY="IGNORE", BAD_PROBE_RETRIES="2"),
        parent=parent,
    )
    assert policy.bad_probe_strategy is probe.RetryStrategy.IGNORE
    assert policy.bad_probe_retries == 2


def test_without_probe_settings_nothing_changes():
    own = factory({"speed": "300"})
    for parent in (None, factory({"speed": "5"}, "probe")):
        policy = own.customize(_GCmd(), parent=parent)
        assert policy.bad_probe_strategy is probe.RetryStrategy.RETRY
        assert (policy.bad_probe_retries, policy.retry_speed) == (6, 300.0)
        assert scrubber(policy) == ("", 0)


def test_reported_config_values_keep_their_types():
    access = {}
    factory(PROBE, "load_cell_probe", access)
    assert access[("load_cell_probe", "scrubbing_frequency")] == 2
    assert access[("load_cell_probe", "pattern_spacing")] == 3.0


def test_circle_retry_limit_applies_after_inheriting():
    circle = factory({"bad_probe_strategy": "circle"}, "load_cell_probe")
    many = factory({"bad_probe_retries": "19"})
    with pytest.raises(ValueError, match="circle"):
        many.customize(_GCmd(), parent=circle)
    assert many.customize(_GCmd(BAD_PROBE_RETRIES="18"), parent=circle)
