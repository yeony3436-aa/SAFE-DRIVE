"""Speed limit for an eastbound vehicle approaching a signal stop line."""

import math


def entered_intersection_on_green(
    entered: bool, x: float, signal_state: str | None,
    stop_line_x: float, front_offset: float,
) -> bool:
    """Keep entry permission after the front bumper crosses on green."""
    return entered or (
        signal_state == 'GREEN' and x + front_offset >= stop_line_x
    )


def rearm_signal_for_return_approach(
    entered: bool, x: float, y: float, yaw: float,
    stop_line_x: float, front_offset: float,
    approach_lane_y: float = -1.75,
) -> bool:
    """Clear an earlier green entry when a loop returns from the west."""
    return (entered and x + front_offset < stop_line_x - 3.0
            and abs(y - approach_lane_y) < 1.5
            and math.cos(yaw) > 0.7)


def turn_speed_limit(
    x: float, entry_x: float, turn_speed: float,
    deceleration: float, max_speed: float,
) -> float:
    """Slow an eastbound approach before a tight intersection turn."""
    if turn_speed <= 0.0:
        return max_speed
    remaining = max(0.0, entry_x - x)
    return min(max_speed, math.sqrt(turn_speed ** 2 + 2.0 * deceleration * remaining))


def signal_speed_limit(
    x: float,
    signal_state: str | None,
    stop_line_x: float,
    front_offset: float,
    safety_margin: float,
    deceleration: float,
    max_speed: float,
) -> float:
    """Limit speed so the vehicle front remains behind the painted stop line.

    A missing signal is treated as red. A stop-line violation does not grant
    permission to accelerate through a red signal.
    """
    if signal_state == 'GREEN':
        return max_speed
    remaining = stop_line_x - safety_margin - front_offset - x
    if remaining <= 0.0:
        return 0.0
    return min(max_speed, math.sqrt(2.0 * deceleration * remaining))


YELLOW_POLICIES = ('stop', 'dilemma')


def yellow_decision(
    x: float, speed: float, stop_line_x: float, front_offset: float,
    comfortable_deceleration: float,
) -> tuple[str, float, float]:
    """Decide once at yellow onset whether to stop or proceed.

    Returns (decision, front distance to the stop line, comfortable stopping
    distance). The vehicle stops when it can do so before the line at the
    comfortable deceleration; otherwise it proceeds. This is the textbook
    dilemma-zone rule, not a model of a particular driver or traffic law.
    """
    if comfortable_deceleration <= 0.0:
        raise ValueError('comfortable_deceleration must be positive')
    distance = stop_line_x - (x + front_offset)
    stopping = max(0.0, speed) ** 2 / (2.0 * comfortable_deceleration)
    return ('STOP' if stopping <= distance else 'GO'), distance, stopping


def in_signal_approach(
    x: float, y: float, yaw: float, stop_line_x: float, front_offset: float,
    approach_lane_y: float = -1.75, approach_length: float = 60.0,
) -> bool:
    """Return whether the ego is on the signal's eastbound approach lane.

    The signal is a fixture of one approach. Elsewhere on the map (the
    straight road, side streets) the same x range carries no signal.
    """
    front = x + front_offset
    return (stop_line_x - approach_length <= front <= stop_line_x + 0.5
            and abs(y - approach_lane_y) < 2.0 and math.cos(yaw) > 0.5)


def zone_speed_limit(x: float, y: float, zones: list[float], max_speed: float) -> float:
    """Cap speed inside rectangular zones given as flat [x0, x1, y0, y1, v, ...]."""
    if len(zones) % 5:
        raise ValueError('speed_limit_zones needs groups of five numbers')
    limit = max_speed
    for index in range(0, len(zones), 5):
        x0, x1, y0, y1, speed = zones[index:index + 5]
        if x0 <= x <= x1 and y0 <= y <= y1:
            limit = min(limit, speed)
    return limit
