"""Measure a yellow-light approach: what the ego did and with which signal.

Independent of the controller: it reads only odometry and the published
vehicle signal. Raw measurements are kept separate from the outcome label.
"""

from dataclasses import dataclass, field
import math

STOPPED_SPEED_MPS = 0.15
DECELERATION_WINDOW_S = 0.3


@dataclass
class DilemmaObservation:
    stop_line_x: float = -9.25
    front_offset: float = 2.1
    settle_seconds: float = 3.0
    yellow_time: float | None = None
    yellow_front_distance_m: float | None = None
    yellow_speed_mps: float | None = None
    crossing_time: float | None = None
    crossing_signal: str | None = None
    crossing_speed_mps: float | None = None
    max_deceleration_mps2: float = 0.0
    min_front_distance_m: float = math.inf
    stopped_since: float | None = None
    last_time: float | None = None
    last_front_distance_m: float | None = None
    last_speed_mps: float = 0.0
    _speeds: list[tuple[float, float]] = field(default_factory=list)

    def front_distance(self, x: float) -> float:
        """Distance from the ego front bumper to the stop line (negative past it)."""
        return self.stop_line_x - (x + self.front_offset)

    def observe(self, t: float, x: float, speed: float, signal: str | None) -> None:
        distance = self.front_distance(x)
        if self.yellow_time is None and signal == 'YELLOW':
            self.yellow_time = t
            self.yellow_front_distance_m = distance
            self.yellow_speed_mps = speed
        if self.yellow_time is not None:
            self._speeds.append((t, speed))
            while self._speeds and t - self._speeds[0][0] > DECELERATION_WINDOW_S:
                self._speeds.pop(0)
            t0, v0 = self._speeds[0]
            if t - t0 >= 0.5 * DECELERATION_WINDOW_S:
                self.max_deceleration_mps2 = max(
                    self.max_deceleration_mps2, (v0 - speed) / (t - t0))
            self.min_front_distance_m = min(self.min_front_distance_m, distance)
            if (self.crossing_time is None and self.last_front_distance_m is not None
                    and self.last_front_distance_m > 0.0 >= distance):
                self.crossing_time = t
                self.crossing_signal = signal
                self.crossing_speed_mps = speed
            if speed < STOPPED_SPEED_MPS and self.crossing_time is None:
                if self.stopped_since is None:
                    self.stopped_since = t
            else:
                self.stopped_since = None
        self.last_time = t
        self.last_front_distance_m = distance
        self.last_speed_mps = speed

    def finished(self) -> bool:
        """True once the ego has crossed the line or stopped and settled."""
        if self.last_time is None or self.yellow_time is None:
            return False
        if self.crossing_time is not None:
            return self.last_time - self.crossing_time >= 1.0
        return (self.stopped_since is not None
                and self.last_time - self.stopped_since >= self.settle_seconds)

    def outcome(self) -> str:
        """Label the measured behaviour; the label never replaces the numbers."""
        if self.yellow_time is None:
            return 'NO_YELLOW'
        if self.crossing_time is None:
            return 'STOPPED_BEFORE_LINE' if self.stopped_since is not None else 'INCOMPLETE'
        return {'YELLOW': 'ENTERED_ON_YELLOW', 'RED': 'ENTERED_ON_RED'}.get(
            self.crossing_signal or '', 'ENTERED_ON_' + str(self.crossing_signal))

    def result(self) -> dict:
        return {
            'stop_line_x_m': self.stop_line_x,
            'front_offset_m': self.front_offset,
            'yellow_onset_sim_time': self.yellow_time,
            'yellow_onset_front_distance_m': self.yellow_front_distance_m,
            'yellow_onset_speed_mps': self.yellow_speed_mps,
            'stop_line_crossing_sim_time': self.crossing_time,
            'signal_at_stop_line_crossing': self.crossing_signal,
            'speed_at_stop_line_crossing_mps': self.crossing_speed_mps,
            'max_deceleration_after_yellow_mps2': self.max_deceleration_mps2,
            'minimum_front_distance_to_line_m': (
                None if math.isinf(self.min_front_distance_m) else self.min_front_distance_m),
            'final_speed_mps': self.last_speed_mps,
            'end_sim_time': self.last_time,
            'outcome': self.outcome(),
            'red_light_violation': self.outcome() == 'ENTERED_ON_RED',
            'measurement': 'odometry x plus configured front offset; published vehicle signal',
        }
