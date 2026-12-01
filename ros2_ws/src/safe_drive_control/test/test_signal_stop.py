"""Stop-line behavior for the eastbound demonstration route."""

import math

import pytest

from safe_drive_control.signal_stop import (
    entered_intersection_on_green, rearm_signal_for_return_approach,
    signal_speed_limit, turn_speed_limit,
)


def test_stop_line_uses_front_bumper_and_unknown_is_red():
    kwargs = dict(stop_line_x=-8.2, front_offset=2.1, safety_margin=0.6,
                  deceleration=1.0, max_speed=2.0)
    assert signal_speed_limit(-15, 'RED', **kwargs) == 2.0
    assert signal_speed_limit(-10.7, None, **kwargs) == 0.0
    assert signal_speed_limit(-10.7, 'GREEN', **kwargs) == 2.0
    assert signal_speed_limit(-11.7, 'YELLOW', **kwargs) == pytest.approx(1.6 ** 0.5)
    assert signal_speed_limit(-9.0, 'RED', **kwargs) == 0.0


def test_green_entry_is_retained_after_signal_changes():
    line = -9.25
    assert not entered_intersection_on_green(False, -12.0, 'GREEN', line, 2.1)
    assert not entered_intersection_on_green(False, -11.0, 'RED', line, 2.1)
    assert entered_intersection_on_green(False, -11.0, 'GREEN', line, 2.1)
    assert entered_intersection_on_green(True, -7.0, 'RED', line, 2.1)


def test_return_to_eastbound_lane_rearms_signal_only_before_line():
    rearm = rearm_signal_for_return_approach
    assert rearm(True, -30.0, -1.75, 0.0, -9.25, 2.1)
    assert not rearm(True, -30.0, 57.75, 0.0, -9.25, 2.1)
    assert not rearm(True, -30.0, -1.75, math.pi, -9.25, 2.1)
    assert not rearm(True, -8.0, -1.75, 0.0, -9.25, 2.1)


def test_turn_speed_is_limited_before_tight_curve():
    assert turn_speed_limit(-100.0, -12.0, 2.0, 2.5, 16.67) == 16.67
    assert turn_speed_limit(-12.0, -12.0, 2.0, 2.5, 16.67) == 2.0
    assert turn_speed_limit(0.0, -12.0, 2.0, 2.5, 16.67) == 2.0


def test_yellow_decision_stops_when_comfortable_and_goes_otherwise():
    from safe_drive_control.signal_stop import yellow_decision
    decision, distance, stopping = yellow_decision(-40.0, 8.0, -9.25, 2.1, 3.0)
    assert decision == 'STOP' and round(stopping, 3) == round(64 / 6, 3)
    assert round(distance, 2) == 28.65
    decision, _, _ = yellow_decision(-15.0, 8.0, -9.25, 2.1, 3.0)
    assert decision == 'GO'


def test_zone_speed_limit_caps_only_inside_zones():
    from safe_drive_control.signal_stop import zone_speed_limit
    zones = [-45.0, 45.0, -96.0, 62.0, 2.0, 30.0, 82.0, -97.0, -55.0, 4.0]
    assert zone_speed_limit(-100.0, -101.75, zones, 10.0) == 10.0
    assert zone_speed_limit(3.75, -80.0, zones, 10.0) == 2.0
    assert zone_speed_limit(40.0, -70.0, zones, 10.0) == 2.0
    assert zone_speed_limit(60.0, -90.0, zones, 10.0) == 4.0
