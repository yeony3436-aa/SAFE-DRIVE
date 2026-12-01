"""Independent checks for pedestrian-present and empty-crossing runs."""

from safe_drive_safety.unsignalized_yield import (
    YieldCheckSettings, YieldObservation,
)


def observer(pedestrian_present):
    return YieldObservation(YieldCheckSettings(
        pedestrian_present, 22.75, 2.1, 0.6, 3.0, 0.15, 1.0, 4.5))


def test_empty_crossing_requires_full_stop_before_entry():
    check = observer(False)
    check.observe(19.2, 0.05, 1.0, True, None)
    check.observe(19.2, 0.03, 2.1, True, None)
    assert check.observe(20.7, 0.8, 4.0, True, None)
    result = check.result()
    assert result['passed']
    assert result['entry_state'] == 'NO_PEDESTRIAN'
    assert result['max_stop_duration_s'] >= 1.0


def test_active_pedestrian_must_clear_after_stop():
    check = observer(True)
    check.set_state('ACTIVE')
    check.observe(19.2, 0.04, 1.0, True, -2.0)
    check.observe(19.2, 0.02, 2.1, True, -1.0)
    check.set_state('COMPLETED')
    assert check.observe(20.7, 0.8, 4.0, True, 5.2)
    assert check.result()['passed']


def test_active_entry_or_short_stop_fails():
    check = observer(True)
    check.set_state('ACTIVE')
    check.observe(19.2, 0.04, 1.0, True, -2.0)
    assert check.observe(20.7, 0.8, 1.5, True, -1.0)
    assert not check.result()['passed']


def test_contact_fails_even_after_clear_entry():
    check = observer(True)
    check.set_state('ACTIVE')
    check.observe(19.2, 0.0, 1.0, True, -2.0)
    check.observe(19.2, 0.0, 2.1, True, -1.0)
    check.set_state('COMPLETED')
    check.collision = True
    check.observe(20.7, 0.7, 4.0, True, 5.2)
    assert not check.result()['passed']


def test_missing_or_occupied_model_state_fails_at_entry():
    for fresh, actor_y in ((False, None), (True, -2.0)):
        check = observer(False)
        check.observe(19.2, 0.0, 1.0, True, None)
        check.observe(19.2, 0.0, 2.1, True, None)
        check.observe(20.7, 0.7, 4.0, fresh, actor_y)
        assert not check.result()['passed']


def test_completed_state_does_not_hide_actor_still_on_road():
    check = observer(True)
    check.set_state('ACTIVE')
    check.observe(19.2, 0.0, 1.0, True, -2.0)
    check.observe(19.2, 0.0, 2.1, True, -1.0)
    check.set_state('COMPLETED')
    check.observe(20.7, 0.7, 4.0, True, 4.0)
    assert not check.result()['actor_clear_at_entry']
    assert not check.result()['passed']


def test_waiting_actor_at_curb_allows_entry_after_full_stop():
    check = observer(True)
    check.set_state('ARMED')
    check.observe(19.2, 0.04, 1.0, True, -4.25)
    check.observe(19.2, 0.02, 2.1, True, -4.25)
    check.observe(20.7, 0.8, 4.0, True, -4.25)
    assert check.result()['entry_waiting_at_curb']
    assert check.result()['passed']


def lane_observer(direction):
    return YieldObservation(YieldCheckSettings(
        True, 22.75, 2.1, 0.6, 3.0, 0.15, 1.0, 4.5,
        release='lane_clear', direction=direction, lane_clear_margin=1.0))


def test_lane_clear_entry_while_active_needs_distance_and_motion_away():
    check = lane_observer(1)
    check.set_state('ACTIVE')
    check.observe(19.2, 0.04, 1.0, True, -2.0, 1.0)
    check.observe(19.2, 0.02, 2.1, True, 0.5, 1.0)
    assert check.observe(20.7, 0.8, 4.0, True, 1.4, 1.0)
    result = check.result()
    assert result['passed'] and result['entry_state'] == 'ACTIVE'
    assert result['release_policy'] == 'lane_clear'

    close = lane_observer(1)
    close.set_state('ACTIVE')
    close.observe(19.2, 0.02, 1.0, True, -1.0, 1.0)
    close.observe(19.2, 0.02, 2.1, True, 0.0, 1.0)
    assert close.observe(20.7, 0.8, 4.0, True, 0.7, 1.0)
    assert not close.result()['passed']

    turning_back = lane_observer(1)
    turning_back.set_state('ACTIVE')
    turning_back.observe(19.2, 0.02, 1.0, True, 2.0, -1.0)
    turning_back.observe(19.2, 0.02, 2.1, True, 1.8, -1.0)
    assert turning_back.observe(20.7, 0.8, 4.0, True, 1.5, -1.0)
    assert not turning_back.result()['passed']


def test_lane_clear_southbound_requires_actor_past_south_lane_edge():
    check = lane_observer(-1)
    check.set_state('ACTIVE')
    check.observe(19.2, 0.02, 1.0, True, 2.0, -1.0)
    check.observe(19.2, 0.02, 2.1, True, -2.0, -1.0)
    check.set_state('COMPLETED')
    assert check.observe(20.7, 0.8, 4.0, True, -5.2, 0.0)
    assert check.result()['passed']

    early = lane_observer(-1)
    early.set_state('ACTIVE')
    early.observe(19.2, 0.02, 1.0, True, 2.0, -1.0)
    early.observe(19.2, 0.02, 2.1, True, -2.0, -1.0)
    assert early.observe(20.7, 0.8, 4.0, True, -3.5, -1.0)
    assert not early.result()['passed']
