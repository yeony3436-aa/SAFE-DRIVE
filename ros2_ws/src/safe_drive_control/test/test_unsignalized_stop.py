"""The crossing cannot be entered without a stop and a current clear state."""

import pytest

from safe_drive_control.unsignalized_stop import (
    CrossingStopSettings, UnsignalizedCrossingStop,
)


def gate():
    return UnsignalizedCrossingStop(CrossingStopSettings(
        line_x=22.75, front_offset=2.1, margin=1.2, minimum_stop_gap=0.6,
        approach_window=3.0, stop_speed=0.15,
        hold_seconds=1.5, deceleration=0.4))


def test_empty_crossing_still_requires_stop_and_hold():
    crossing = gate()
    assert crossing.speed_limit(18.0, 1.0, 1.0, True, 1.2) < 1.2
    assert crossing.speed_limit(19.3, 0.05, 2.0, True, 1.2) == pytest.approx(0.0)
    assert crossing.speed_limit(19.3, 0.04, 3.0, True, 1.2) == pytest.approx(0.0)
    assert crossing.speed_limit(19.3, 0.04, 3.5, True, 1.2) == 1.2
    assert crossing.phase == 'RELEASED'
    assert crossing.speed_limit(20.7, 0.8, 4.0, True, 1.2) == 1.2
    assert crossing.entered


def test_pedestrian_or_stale_decision_holds_after_full_stop():
    crossing = gate()
    crossing.speed_limit(19.3, 0.0, 2.0, True, 1.2)
    assert crossing.speed_limit(19.3, 0.0, 3.5, None, 1.2) == 0.0
    assert crossing.phase == 'WAITING_FOR_CLEAR'
    assert crossing.speed_limit(19.3, 0.0, 4.0, False, 1.2) == 0.0
    assert crossing.speed_limit(19.3, 0.0, 5.0, True, 1.2) == 1.2
    assert crossing.speed_limit(20.0, 0.3, 5.2, False, 1.2) < 1.2
    assert not crossing.entered


def test_short_or_far_stop_does_not_count():
    crossing = gate()
    crossing.speed_limit(16.0, 0.0, 1.0, True, 1.2)
    crossing.speed_limit(19.3, 0.0, 2.0, True, 1.2)
    crossing.speed_limit(19.3, 0.4, 2.5, True, 1.2)
    crossing.speed_limit(19.3, 0.0, 3.0, True, 1.2)
    assert crossing.speed_limit(19.3, 0.0, 4.0, True, 1.2) == 0.0
    assert not crossing.stop_completed


def test_invalid_settings_fail_early():
    with pytest.raises(ValueError):
        CrossingStopSettings(22.75, 2.1, 1.2, 0.6, 1.0, 0.15, 1.5, 0.4)


def test_yield_only_gate_passes_when_clear_and_brakes_when_blocked():
    from safe_drive_control.unsignalized_stop import CrossingStopSettings, UnsignalizedCrossingStop
    gate = UnsignalizedCrossingStop(CrossingStopSettings(
        line_x=22.75, front_offset=2.1, margin=1.2, minimum_stop_gap=0.6,
        approach_window=3.0, stop_speed=0.15, hold_seconds=1.5, deceleration=0.4,
        mandatory_stop=False))
    assert gate.speed_limit(x=15.0, speed=2.0, sim_time=0.0, clear=True, max_speed=2.0) == 2.0
    assert gate.phase == 'PROCEEDING'
    blocked = gate.speed_limit(x=18.0, speed=2.0, sim_time=1.0, clear=False, max_speed=2.0)
    assert blocked < 2.0 and gate.phase == 'YIELDING'
    assert gate.speed_limit(x=18.0, speed=0.5, sim_time=2.0, clear=None, max_speed=2.0) < 2.0
    assert gate.speed_limit(x=21.0, speed=1.0, sim_time=3.0, clear=True, max_speed=2.0) == 2.0
    assert gate.entered and gate.phase == 'ENTERED'


def test_yield_only_gate_brakes_for_pedestrian_after_entry():
    from safe_drive_control.unsignalized_stop import CrossingStopSettings, UnsignalizedCrossingStop
    gate = UnsignalizedCrossingStop(CrossingStopSettings(
        line_x=22.75, front_offset=2.1, margin=1.2, minimum_stop_gap=0.6,
        approach_window=3.0, stop_speed=0.15, hold_seconds=1.5, deceleration=0.4,
        mandatory_stop=False))
    assert gate.speed_limit(x=21.0, speed=2.0, sim_time=0.0, clear=True, max_speed=2.0) == 2.0
    assert gate.entered
    assert gate.speed_limit(x=22.0, speed=2.0, sim_time=0.5, clear=False, max_speed=2.0) == 0.0
    assert gate.phase == 'EMERGENCY_STOP'
    # Well past the crosswalk the gate no longer reacts.
    assert gate.speed_limit(x=30.0, speed=2.0, sim_time=1.0, clear=False, max_speed=2.0) == 2.0
