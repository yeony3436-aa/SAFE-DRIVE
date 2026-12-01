"""Tests for deterministic signal phases and the stop-line speed profile."""

from safe_drive_scenario.traffic_signal import SignalTiming


def test_signal_transitions_and_reset():
    timing = SignalTiming(red_seconds=12.0, green_seconds=16.0,
                          yellow_seconds=3.0, pedestrian_walk_seconds=7.0)
    assert [timing.state_at(t) for t in (0, 11.9, 12, 27.9, 28, 31)] == [
        'RED', 'RED', 'GREEN', 'GREEN', 'YELLOW', 'RED'
    ]
    assert [timing.pedestrian_state_at(t) for t in (0, 6.9, 7, 12, 28, 31)] == [
        'WALK', 'WALK', 'DONT_WALK', 'DONT_WALK', 'DONT_WALK', 'WALK'
    ]


def test_distance_triggered_yellow_sequence():
    from safe_drive_scenario.traffic_signal import DistanceTriggeredYellow
    signal = DistanceTriggeredYellow(trigger_distance=20.0, yellow_seconds=3.0,
                                     all_red_seconds=1.0)
    assert signal.states_at(5.0) == ('GREEN', 'DONT_WALK')
    assert not signal.observe(5.0, 25.0)
    assert signal.observe(6.0, 19.5)
    assert not signal.observe(6.5, 10.0)
    assert signal.states_at(7.0) == ('YELLOW', 'DONT_WALK')
    assert signal.states_at(9.5) == ('RED', 'DONT_WALK')
    assert signal.states_at(10.5) == ('RED', 'WALK')


def test_cross_street_green_only_inside_main_red():
    from safe_drive_scenario.traffic_signal import cross_street_state
    timing = SignalTiming()  # red 12, green 16, yellow 3
    states = []
    for t in (0.0, 0.9, 1.0, 7.9, 8.0, 10.9, 11.0, 12.0, 30.0, 31.0, 32.0):
        main = timing.state_at(t)
        offset = t % 31.0
        since = offset if main == 'RED' else None
        states.append(cross_street_state(main, since, 12.0, 3.0, 1.0))
    assert states == ['RED', 'RED', 'GREEN', 'GREEN', 'YELLOW', 'YELLOW',
                      'RED', 'RED', 'RED', 'RED', 'GREEN']
    # Never green or yellow at the same time as an east-west green or yellow.
    for t in [i * 0.1 for i in range(620)]:
        main = timing.state_at(t)
        since = (t % 31.0) if main == 'RED' else None
        cross = cross_street_state(main, since, 12.0, 3.0, 1.0)
        assert main == 'RED' or cross == 'RED'


def test_cross_street_held_red_and_short_red():
    from safe_drive_scenario.traffic_signal import cross_street_state
    assert cross_street_state('RED', None, None, 3.0, 1.0) == 'RED'
    assert cross_street_state('RED', 0.5, None, 3.0, 1.0) == 'RED'
    assert cross_street_state('RED', 60.0, None, 3.0, 1.0) == 'GREEN'
    assert cross_street_state('YELLOW', 60.0, None, 3.0, 1.0) == 'RED'
    assert cross_street_state('RED', 2.0, 5.0, 3.0, 1.0) == 'RED'
