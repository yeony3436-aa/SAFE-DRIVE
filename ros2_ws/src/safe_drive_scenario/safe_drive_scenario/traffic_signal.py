"""Deterministic vehicle-signal timing, independent of ROS and Gazebo."""

from dataclasses import dataclass


@dataclass(frozen=True)
class SignalTiming:
    red_seconds: float = 12.0
    green_seconds: float = 16.0
    yellow_seconds: float = 3.0
    pedestrian_walk_seconds: float = 10.5

    def __post_init__(self) -> None:
        if min(self.red_seconds, self.green_seconds, self.yellow_seconds) <= 0.0:
            raise ValueError('All signal phase durations must be positive')
        if not 0.0 < self.pedestrian_walk_seconds < self.red_seconds:
            raise ValueError('Pedestrian walk time must be within the red phase')

    def _offset(self, elapsed_seconds: float) -> float:
        cycle = self.red_seconds + self.green_seconds + self.yellow_seconds
        return max(0.0, elapsed_seconds) % cycle

    def state_at(self, elapsed_seconds: float) -> str:
        """Start red; repeat red, green, yellow in simulation time."""
        offset = self._offset(elapsed_seconds)
        if offset < self.red_seconds:
            return 'RED'
        if offset < self.red_seconds + self.green_seconds:
            return 'GREEN'
        return 'YELLOW'

    def pedestrian_state_at(self, elapsed_seconds: float) -> str:
        """Permit walking early in vehicle red, then reserve clearance time."""
        return ('WALK' if self._offset(elapsed_seconds) < self.pedestrian_walk_seconds
                else 'DONT_WALK')


@dataclass
class DistanceTriggeredYellow:
    """Green until the ego nears the stop line, then yellow and a held red.

    Used for dilemma-zone experiments: the yellow starts when the ego front is
    ``trigger_distance`` metres before the stop line, lasts ``yellow_seconds``,
    and is followed by red. The pedestrian WALK starts ``all_red_seconds``
    after the red so a pedestrian can meet a vehicle that ran the light.
    """

    trigger_distance: float
    yellow_seconds: float = 3.0
    all_red_seconds: float = 1.0
    triggered_at: float | None = None

    def __post_init__(self) -> None:
        if self.trigger_distance <= 0.0 or self.yellow_seconds <= 0.0:
            raise ValueError('trigger distance and yellow time must be positive')
        if self.all_red_seconds < 0.0:
            raise ValueError('all-red time must not be negative')

    def observe(self, now: float, front_distance_to_line: float) -> bool:
        """Latch the trigger time; return True on the triggering call."""
        if self.triggered_at is None and front_distance_to_line <= self.trigger_distance:
            self.triggered_at = now
            return True
        return False

    def states_at(self, now: float) -> tuple[str, str]:
        """Return (vehicle, pedestrian) indications at simulation time ``now``."""
        if self.triggered_at is None or now < self.triggered_at:
            return 'GREEN', 'DONT_WALK'
        since = now - self.triggered_at
        if since < self.yellow_seconds:
            return 'YELLOW', 'DONT_WALK'
        if since < self.yellow_seconds + self.all_red_seconds:
            return 'RED', 'DONT_WALK'
        return 'RED', 'WALK'


def cross_street_state(main_state: str, seconds_since_main_red: float | None,
                       main_red_seconds: float | None, yellow_seconds: float,
                       all_red_seconds: float) -> str:
    """North-south indication derived from the east-west vehicle phase.

    The cross street may only show green while the east-west face is red,
    after ``all_red_seconds`` of clearance. With a known red length (the
    timed cycle) it turns yellow and then red so the same clearance precedes
    the next east-west green. Without one (a held red) it stays green.
    """
    if main_state != 'RED' or seconds_since_main_red is None \
            or seconds_since_main_red < all_red_seconds:
        return 'RED'
    if main_red_seconds is None:
        return 'GREEN'
    yellow_start = main_red_seconds - all_red_seconds - yellow_seconds
    if yellow_start <= all_red_seconds:
        return 'RED'  # red phase too short for a cross-street green
    if seconds_since_main_red < yellow_start:
        return 'GREEN'
    if seconds_since_main_red < main_red_seconds - all_red_seconds:
        return 'YELLOW'
    return 'RED'
