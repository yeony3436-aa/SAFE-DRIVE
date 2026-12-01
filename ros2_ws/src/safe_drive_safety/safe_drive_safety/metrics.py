"""Simulator-independent planar safety measurements."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ActorMotion:
    """World-frame planar position and velocity in SI units."""

    x: float
    y: float
    vx: float
    vy: float


def distance_and_ttc(ego: ActorMotion, obstacle: ActorMotion) -> tuple[float, float | None]:
    """Return center distance and constant-velocity line-of-sight TTC.

    TTC is unavailable when separation or closing speed is zero, when actors
    are separating, or when input is non-finite. Lateral motion is projected
    onto the current line of sight; this is not a trajectory-intersection TTC.
    """
    values = (ego.x, ego.y, ego.vx, ego.vy,
              obstacle.x, obstacle.y, obstacle.vx, obstacle.vy)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('actor position and velocity must be finite')
    dx = obstacle.x - ego.x
    dy = obstacle.y - ego.y
    distance = math.hypot(dx, dy)
    if distance == 0.0:
        return 0.0, None
    closing_speed = ((ego.vx - obstacle.vx) * dx
                     + (ego.vy - obstacle.vy) * dy) / distance
    if closing_speed <= 0.0:
        return distance, None
    return distance, distance / closing_speed


def body_clearance(ego_x: float, ego_y: float, ego_yaw: float,
                   pedestrian_x: float, pedestrian_y: float,
                   front_offset: float = 2.1, rear_offset: float = 2.1,
                   half_width: float = 0.9, pedestrian_radius: float = 0.28) -> float:
    """Return the gap between the ego chassis rectangle and the pedestrian circle.

    The chassis is the planar footprint about the ego model origin, extending
    ``front_offset`` ahead, ``rear_offset`` behind and ``half_width`` to each
    side. Negative values are penetration depth (overlap). This is a simplified
    footprint, not the visual mesh, and it ignores height.
    """
    values = (ego_x, ego_y, ego_yaw, pedestrian_x, pedestrian_y)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('poses must be finite')
    dx, dy = pedestrian_x - ego_x, pedestrian_y - ego_y
    local_x = math.cos(ego_yaw) * dx + math.sin(ego_yaw) * dy
    local_y = -math.sin(ego_yaw) * dx + math.cos(ego_yaw) * dy
    out_x = max(local_x - front_offset, -rear_offset - local_x, 0.0)
    out_y = max(abs(local_y) - half_width, 0.0)
    if out_x == 0.0 and out_y == 0.0:
        depth = min(front_offset - local_x, local_x + rear_offset, half_width - abs(local_y))
        return -depth - pedestrian_radius
    return math.hypot(out_x, out_y) - pedestrian_radius


@dataclass
class SafetyMetrics:
    """Accumulate raw observations for one scenario execution."""

    min_distance: float | None = None
    min_ttc: float | None = None
    min_body_clearance: float | None = None
    collision: bool = False
    emergency_braking: bool = False

    def observe(self, ego: ActorMotion, pedestrian: ActorMotion) -> tuple[float, float | None]:
        """Incorporate one synchronized model-state observation."""
        distance, ttc = distance_and_ttc(ego, pedestrian)
        if self.min_distance is None or distance < self.min_distance:
            self.min_distance = distance
        if ttc is not None and (self.min_ttc is None or ttc < self.min_ttc):
            self.min_ttc = ttc
        return distance, ttc

    def observe_clearance(self, clearance: float) -> None:
        """Track the smallest chassis-to-pedestrian gap."""
        if self.min_body_clearance is None or clearance < self.min_body_clearance:
            self.min_body_clearance = clearance


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Return the yaw angle in radians of a unit quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def pedestrian_contact(states, pedestrian_name: str = 'safe_drive_pedestrian') -> bool:
    """Identify pedestrian contact among Gazebo ContactState entries."""
    return any(
        pedestrian_name in state.collision1_name
        or pedestrian_name in state.collision2_name
        for state in states
    )
