"""Mandatory stop and clearance check for one eastbound unsignalized crossing."""

from dataclasses import dataclass
import math

from safe_drive_control.signal_stop import signal_speed_limit


@dataclass(frozen=True)
class CrossingStopSettings:
    line_x: float
    front_offset: float
    margin: float
    minimum_stop_gap: float
    approach_window: float
    stop_speed: float
    hold_seconds: float
    deceleration: float
    # False selects a yield-only vehicle: no full stop when the crossing
    # looks clear, braking toward the line only while entry is blocked or
    # the decision is stale. It is the policy under test in the occlusion
    # risk search; the default keeps the validated always-stop behaviour.
    mandatory_stop: bool = True
    # Yield-only mode keeps watching after entry: while the front is within
    # this distance past the yield line (the crosswalk and its approach), a
    # blocked decision commands a full stop instead of driving on blind.
    watch_length: float = 7.0

    def __post_init__(self) -> None:
        if (self.front_offset <= 0 or self.margin <= 0
                or not 0 < self.minimum_stop_gap <= self.margin
                or self.approach_window <= self.margin
                or self.stop_speed < 0 or self.hold_seconds <= 0
                or self.deceleration <= 0
                or not all(math.isfinite(value) for value in vars(self).values())):
            raise ValueError('invalid unsignalized crossing stop settings')


class UnsignalizedCrossingStop:
    """Require a measured full stop, then a fresh clear decision before entry."""

    def __init__(self, settings: CrossingStopSettings) -> None:
        self.settings = settings
        self.stop_started_at: float | None = None
        self.stop_completed = False
        self.entered = False
        self.phase = 'APPROACH'

    def speed_limit(self, x: float, speed: float, sim_time: float,
                    clear: bool | None, max_speed: float) -> float:
        """Return a speed cap; ``None`` clearance is stale and blocks entry."""
        gap = self.settings.line_x - (x + self.settings.front_offset)
        if self.entered:
            if (not self.settings.mandatory_stop and clear is not True
                    and -gap <= self.settings.watch_length):
                self.phase = 'EMERGENCY_STOP'
                return 0.0
            self.phase = 'ENTERED'
            return max_speed

        if not self.settings.mandatory_stop:
            if clear is True:
                if gap <= 0.0:
                    self.entered = True
                    self.phase = 'ENTERED'
                else:
                    self.phase = 'PROCEEDING'
                return max_speed
            self.phase = 'YIELDING'
            return signal_speed_limit(
                x=x, signal_state=None, stop_line_x=self.settings.line_x,
                front_offset=self.settings.front_offset,
                safety_margin=self.settings.margin,
                deceleration=self.settings.deceleration, max_speed=max_speed)
        if (self.stop_completed and clear is True
                and gap <= 0.0):
            self.entered = True
            self.phase = 'ENTERED'
            return max_speed

        if not self.stop_completed:
            stopped_near_line = (
                self.settings.minimum_stop_gap <= gap <= self.settings.approach_window
                and abs(speed) <= self.settings.stop_speed)
            if stopped_near_line:
                if self.stop_started_at is None or sim_time < self.stop_started_at:
                    self.stop_started_at = sim_time
                if sim_time - self.stop_started_at >= self.settings.hold_seconds:
                    self.stop_completed = True
            else:
                self.stop_started_at = None

        if not self.stop_completed:
            self.phase = 'STOPPING' if self.stop_started_at is None else 'HOLDING'
        elif clear is not True:
            self.phase = 'WAITING_FOR_CLEAR'
        else:
            self.phase = 'RELEASED'

        if self.phase == 'RELEASED':
            return max_speed
        if self.phase in ('HOLDING', 'WAITING_FOR_CLEAR'):
            return 0.0
        return signal_speed_limit(
            x=x, signal_state=None, stop_line_x=self.settings.line_x,
            front_offset=self.settings.front_offset,
            safety_margin=self.settings.margin,
            deceleration=self.settings.deceleration, max_speed=max_speed)
