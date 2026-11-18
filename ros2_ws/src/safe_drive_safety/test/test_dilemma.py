from safe_drive_safety.dilemma import DilemmaObservation


def run(samples):
    observation = DilemmaObservation(stop_line_x=-9.25, front_offset=2.1, settle_seconds=1.0)
    for t, x, speed, signal in samples:
        observation.observe(t, x, speed, signal)
    return observation


def test_stop_before_line_after_yellow():
    samples = [(0.0, -30.0, 8.0, 'GREEN'), (0.1, -29.2, 8.0, 'YELLOW')]
    x, speed, t = -29.2, 8.0, 0.1
    while speed > 0.0:
        t += 0.05
        speed = max(0.0, speed - 4.0 * 0.05)
        x += speed * 0.05
        samples.append((t, x, speed, 'YELLOW' if t < 3.1 else 'RED'))
    samples += [(t + 0.5, x, 0.0, 'RED'), (t + 1.2, x, 0.0, 'RED')]
    observation = run(samples)
    assert observation.finished()
    result = observation.result()
    assert result['outcome'] == 'STOPPED_BEFORE_LINE'
    assert result['red_light_violation'] is False
    assert 3.5 < result['max_deceleration_after_yellow_mps2'] < 4.5
    assert result['yellow_onset_front_distance_m'] == -9.25 - (-29.2 + 2.1)


def test_crossing_on_red_is_a_violation():
    samples = [(0.0, -20.0, 5.0, 'YELLOW')]
    t, x = 0.0, -20.0
    while x < -8.0:
        t += 0.1
        x += 0.5
        samples.append((t, x, 5.0, 'YELLOW' if t < 1.0 else 'RED'))
    observation = run(samples)
    result = observation.result()
    assert result['outcome'] == 'ENTERED_ON_RED'
    assert result['red_light_violation'] is True
    assert result['signal_at_stop_line_crossing'] == 'RED'


def test_no_yellow_means_no_measurement():
    observation = run([(0.0, -30.0, 5.0, 'GREEN'), (1.0, -25.0, 5.0, 'GREEN')])
    assert observation.result()['outcome'] == 'NO_YELLOW'
    assert not observation.finished()
