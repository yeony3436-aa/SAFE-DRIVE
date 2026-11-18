"""Yield decision from a configured pedestrian scenario state."""

from dataclasses import dataclass


RELEASE_POLICIES = ('full_crossing', 'lane_clear')
# Eastbound ego lane at the outer crossing: south road edge to centerline.
EGO_LANE_SOUTH_Y_M = -4.0
EGO_LANE_NORTH_Y_M = 0.0
# A pedestrian outside the paved road on either curb is not in the crossing.
ROAD_EDGE_Y_M = 4.0


@dataclass(frozen=True)
class YieldPolicy:
    """How long the ego waits for a crossing pedestrian.

    ``full_crossing`` waits until the pedestrian has crossed the whole road.
    ``lane_clear`` releases once the pedestrian has left the ego lane by
    ``lane_clear_margin`` and is walking away from it. ``direction`` is +1 for
    a pedestrian walking toward +y (north) and -1 for one walking south.
    """

    release: str = 'full_crossing'
    direction: int = 1
    lane_clear_margin: float = 1.0
    lane_south_y: float = EGO_LANE_SOUTH_Y_M
    lane_north_y: float = EGO_LANE_NORTH_Y_M

    def __post_init__(self) -> None:
        if self.release not in RELEASE_POLICIES:
            raise ValueError(f'release must be one of {RELEASE_POLICIES}')
        if self.direction not in (1, -1):
            raise ValueError('direction must be +1 or -1')
        if not 0.0 < self.lane_clear_margin < 4.0:
            raise ValueError('lane_clear_margin must be between 0 and 4 m')
        if self.lane_south_y >= self.lane_north_y:
            raise ValueError('lane_south_y must be below lane_north_y')


def direction_from_name(name: str) -> int:
    """Map a configured walking direction name to +1 or -1."""
    if name == 'northbound':
        return 1
    if name == 'southbound':
        return -1
    raise ValueError('pedestrian_direction must be northbound or southbound')


def pedestrian_requires_yield(state: str | None) -> bool:
    """Keep the approach stopped until a known clear scenario state."""
    return state not in ('ARMED', 'COMPLETED')


def crossing_requires_yield(pedestrian_expected: bool, state: str | None,
                            models_fresh: bool, pedestrian_y: float | None,
                            clear_y: float,
                            policy: YieldPolicy = YieldPolicy()) -> bool:
    """Fail closed until Gazebo confirms an empty crossing or a cleared actor.

    This uses simulator model truth and scenario state, not camera perception.
    """
    if not models_fresh:
        return True
    if not pedestrian_expected:
        return pedestrian_y is not None
    if pedestrian_y is None or state is None:
        return True
    if state == 'ARMED':
        # A pedestrian still waiting on either curb is not in the road.
        return abs(pedestrian_y) < ROAD_EDGE_Y_M
    if state not in ('ACTIVE', 'COMPLETED'):
        return True
    if policy.release == 'full_crossing':
        beyond_road = (pedestrian_y >= clear_y if policy.direction > 0
                       else pedestrian_y <= -clear_y)
        return state != 'COMPLETED' or not beyond_road
    # lane_clear: the pedestrian is past the ego lane edge it walks toward.
    # A pedestrian walking toward the lane is still before it and keeps the
    # ego waiting; ``direction`` encodes which edge is the far one.
    if policy.direction > 0:
        return pedestrian_y < policy.lane_north_y + policy.lane_clear_margin
    return pedestrian_y > policy.lane_south_y - policy.lane_clear_margin
