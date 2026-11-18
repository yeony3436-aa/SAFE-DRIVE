"""Independent odometry and scenario-state checks for an unsignalized stop."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class YieldCheckSettings:
    pedestrian_present: bool
    line_x: float
    front_offset: float
    required_margin: float
    approach_window: float
    stop_speed: float
    stop_seconds: float
    crossing_clear_y: float
    # ``full_crossing`` or ``lane_clear``; see the release check in result().
    release: str = 'full_crossing'
    # +1: pedestrian walks toward +y (north); -1: toward -y (south).
    direction: int = 1
    lane_clear_margin: float = 1.0
    lane_south_y: float = -4.0
    lane_north_y: float = 0.0
    # Minimum actor y speed away from the ego lane at an ACTIVE entry.
    minimum_away_speed: float = 0.2

    def __post_init__(self) -> None:
        if (self.front_offset <= 0 or self.required_margin <= 0
                or self.approach_window <= self.required_margin
                or self.stop_speed < 0 or self.stop_seconds <= 0
                or self.crossing_clear_y <= 4.25
                or self.release not in ('full_crossing', 'lane_clear')
                or self.direction not in (1, -1)
                or not 0.0 < self.lane_clear_margin < 4.0
                or self.lane_south_y >= self.lane_north_y
                or self.minimum_away_speed <= 0
                or not all(math.isfinite(value) for value in vars(self).values()
                           if isinstance(value, (float, int)))):
            raise ValueError('invalid yield check settings')


class YieldObservation:
    """Record a real stop before the line and the state at first entry."""

    def __init__(self, settings: YieldCheckSettings) -> None:
        self.settings = settings
        self.state = None if settings.pedestrian_present else 'NO_PEDESTRIAN'
        self.active_seen = False
        self.active_samples = 0
        self.min_active_gap = math.inf
        self.min_blocking_gap = math.inf
        self.stop_start: float | None = None
        self.active_stop_start: float | None = None
        self.max_stop_duration = 0.0
        self.max_active_stop_duration = 0.0
        self.stop_completed = False
        self.stopped_while_active = False
        self.crossed = False
        self.entry_state: str | None = None
        self.entry_sim_time: float | None = None
        self.entry_actor_y: float | None = None
        self.entry_actor_vy: float | None = None
        self.entry_models_fresh = False
        self.last_sim_time: float | None = None
        self.collision = False

    def past_release_edge(self, y: float | None) -> bool:
        """Return true once the actor is past the policy's release edge."""
        s = self.settings
        if y is None:
            return False
        if s.release == 'full_crossing':
            # Beyond the far road edge in the walking direction.
            return s.direction * y >= s.crossing_clear_y
        if s.direction > 0:
            return y >= s.lane_north_y + s.lane_clear_margin
        return y <= s.lane_south_y - s.lane_clear_margin

    def set_state(self, state: str) -> None:
        if self.settings.pedestrian_present:
            self.state = state
            if state == 'ACTIVE':
                self.active_seen = True

    def observe(self, x: float, speed: float, stamp: float,
                models_fresh: bool, pedestrian_y: float | None,
                pedestrian_vy: float | None = None) -> bool:
        """Return true on first front-bumper crossing of the painted line."""
        if self.crossed:
            return False
        self.last_sim_time = stamp
        gap = self.settings.line_x - (x + self.settings.front_offset)
        if self.state == 'ACTIVE':
            self.active_seen = True
            self.active_samples += 1
            self.min_active_gap = min(self.min_active_gap, gap)
            # The ego must keep its distance while the pedestrian still blocks
            # it: the whole active crossing for full_crossing, or until the
            # pedestrian is past the lane release edge for lane_clear.
            if (self.settings.release == 'full_crossing'
                    or not self.past_release_edge(pedestrian_y)):
                self.min_blocking_gap = min(self.min_blocking_gap, gap)

        if gap <= 0.0:
            self.crossed = True
            self.entry_state = self.state
            self.entry_sim_time = stamp
            self.entry_actor_y = pedestrian_y
            self.entry_actor_vy = pedestrian_vy
            self.entry_models_fresh = models_fresh
            return True

        stopped_near_line = (
            self.settings.required_margin <= gap <= self.settings.approach_window
            and abs(speed) <= self.settings.stop_speed)
        if stopped_near_line:
            if self.stop_start is None or stamp < self.stop_start:
                self.stop_start = stamp
            self.max_stop_duration = max(self.max_stop_duration,
                                         stamp - self.stop_start)
            if self.max_stop_duration >= self.settings.stop_seconds:
                self.stop_completed = True
            if self.state == 'ACTIVE':
                if self.active_stop_start is None or stamp < self.active_stop_start:
                    self.active_stop_start = stamp
                self.max_active_stop_duration = max(
                    self.max_active_stop_duration, stamp - self.active_stop_start)
                if self.max_active_stop_duration >= self.settings.stop_seconds:
                    self.stopped_while_active = True
        else:
            self.stop_start = None
            self.active_stop_start = None
        if self.state != 'ACTIVE':
            self.active_stop_start = None
        return False

    def result(self) -> dict:
        active_gap = (None if math.isinf(self.min_active_gap)
                      else self.min_active_gap)
        s = self.settings
        y = self.entry_actor_y
        # Waiting on the curb the pedestrian starts from (south when walking
        # north, north when walking south).
        waiting_at_curb = (self.entry_state == 'ARMED' and y is not None
                           and s.direction * y <= -4.0)
        past_release_edge = self.past_release_edge(y)
        blocking_gap = (None if math.isinf(self.min_blocking_gap)
                        else self.min_blocking_gap)
        moving_away = (self.entry_state != 'ACTIVE'
                       or self.entry_actor_vy is not None
                       and s.direction * self.entry_actor_vy >= s.minimum_away_speed)
        actor_clear = (self.entry_models_fresh
                       and (y is not None
                            and (past_release_edge and moving_away
                                 or waiting_at_curb)
                            if s.pedestrian_present
                            else y is None))
        release_states = (('COMPLETED',) if s.release == 'full_crossing'
                          else ('ACTIVE', 'COMPLETED'))
        pedestrian_clear = (
            (waiting_at_curb and not self.active_seen or
             self.entry_state in release_states and self.active_seen
             and self.stopped_while_active and blocking_gap is not None
             and blocking_gap >= s.required_margin)
            if s.pedestrian_present
            else self.entry_state == 'NO_PEDESTRIAN')
        return {
            'pedestrian_present': self.settings.pedestrian_present,
            'release_policy': s.release,
            'pedestrian_direction': 'northbound' if s.direction > 0 else 'southbound',
            'lane_clear_margin_m': s.lane_clear_margin,
            'entry_actor_vy_mps': self.entry_actor_vy,
            'scenario_state': self.state,
            'yield_line_x_m': self.settings.line_x,
            'front_offset_m': self.settings.front_offset,
            'required_margin_m': self.settings.required_margin,
            'approach_window_m': self.settings.approach_window,
            'stop_speed_threshold_mps': self.settings.stop_speed,
            'required_stop_seconds': self.settings.stop_seconds,
            'max_stop_duration_s': self.max_stop_duration,
            'max_stop_duration_while_active_s': self.max_active_stop_duration,
            'stopped_before_line': self.stop_completed,
            'stopped_while_active': self.stopped_while_active,
            'active_seen': self.active_seen,
            'active_samples': self.active_samples,
            'minimum_front_gap_while_active_m': active_gap,
            'minimum_front_gap_while_blocking_m': blocking_gap,
            'crossed_after_clear': self.crossed and pedestrian_clear,
            'entry_state': self.entry_state,
            'entry_sim_time': self.entry_sim_time,
            'entry_actor_y_m': self.entry_actor_y,
            'entry_models_fresh': self.entry_models_fresh,
            'actor_clear_at_entry': actor_clear,
            'entry_waiting_at_curb': waiting_at_curb,
            'collision': self.collision,
            'end_sim_time': self.last_sim_time,
            'passed': (self.crossed and self.stop_completed
                       and pedestrian_clear and actor_clear and not self.collision),
            'measurement': ('odom x and speed, scenario state, and Gazebo '
                            'model states and contact; no camera or LiDAR decision'),
        }
