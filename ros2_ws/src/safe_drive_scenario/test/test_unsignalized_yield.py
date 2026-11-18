"""Behavioral checks for conservative pedestrian yield decisions."""

from safe_drive_scenario.unsignalized_yield import (
    crossing_requires_yield, direction_from_name, pedestrian_requires_yield,
    YieldPolicy,
)


def test_active_pedestrian_blocks_entry():
    assert pedestrian_requires_yield('ACTIVE')


def test_finished_pedestrian_releases_entry():
    assert not pedestrian_requires_yield('COMPLETED')


def test_missing_or_timed_out_state_blocks_entry():
    assert pedestrian_requires_yield(None)
    assert pedestrian_requires_yield('TIMED_OUT')


def test_armed_actor_at_curb_does_not_block_entry():
    assert not pedestrian_requires_yield('ARMED')


def test_model_observation_is_required_for_empty_crossing():
    check = crossing_requires_yield
    assert check(False, None, False, None, 4.5)
    assert not check(False, None, True, None, 4.5)
    assert check(False, None, True, -2.0, 4.5)


def test_expected_pedestrian_must_finish_and_clear_road():
    check = crossing_requires_yield
    assert check(True, 'ACTIVE', True, 5.2, 4.5)
    assert check(True, 'COMPLETED', True, 4.0, 4.5)
    assert check(True, 'COMPLETED', True, None, 4.5)
    assert not check(True, 'COMPLETED', True, 5.2, 4.5)


def test_waiting_actor_at_curb_allows_vehicle_after_stop():
    check = crossing_requires_yield
    assert not check(True, 'ARMED', True, -4.25, 4.5)
    assert check(True, 'ARMED', True, -3.8, 4.5)
    assert check(True, 'ARMED', False, -4.25, 4.5)


def test_waiting_actor_on_north_curb_does_not_block():
    check = crossing_requires_yield
    assert not check(True, 'ARMED', True, 5.2, 4.5)


def test_full_crossing_southbound_requires_south_curb():
    policy = YieldPolicy(release='full_crossing', direction=-1)
    check = crossing_requires_yield
    assert check(True, 'COMPLETED', True, -4.0, 4.5, policy)
    assert not check(True, 'COMPLETED', True, -5.2, 4.5, policy)


def test_lane_clear_northbound_releases_after_leaving_ego_lane():
    policy = YieldPolicy(release='lane_clear', direction=1, lane_clear_margin=1.0)
    check = crossing_requires_yield
    assert check(True, 'ACTIVE', True, -2.0, 4.5, policy)
    assert check(True, 'ACTIVE', True, 0.9, 4.5, policy)
    assert not check(True, 'ACTIVE', True, 1.1, 4.5, policy)
    assert not check(True, 'COMPLETED', True, 5.2, 4.5, policy)


def test_lane_clear_southbound_waits_until_ego_lane_is_passed():
    policy = YieldPolicy(release='lane_clear', direction=-1, lane_clear_margin=1.0)
    check = crossing_requires_yield
    # Approaching on the far side and crossing the ego lane both block.
    assert check(True, 'ACTIVE', True, 3.0, 4.5, policy)
    assert check(True, 'ACTIVE', True, -2.0, 4.5, policy)
    assert check(True, 'ACTIVE', True, -4.9, 4.5, policy)
    assert not check(True, 'ACTIVE', True, -5.1, 4.5, policy)


def test_invalid_policy_is_rejected():
    import pytest
    with pytest.raises(ValueError):
        YieldPolicy(release='eager')
    with pytest.raises(ValueError):
        direction_from_name('east')
