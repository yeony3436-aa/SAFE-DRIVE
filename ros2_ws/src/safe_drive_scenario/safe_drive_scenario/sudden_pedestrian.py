"""Simulator-independent sudden-pedestrian scenario state machine."""

from dataclasses import dataclass
from enum import Enum
import math
from pathlib import Path
from typing import Any

import yaml

from safe_drive_scenario.occluder import OccluderConfig, occluder_from_mapping


class ScenarioState(str, Enum):
    """Lifecycle states published by the scenario manager."""

    WAITING_FOR_EGO = 'WAITING_FOR_EGO'
    ARMED = 'ARMED'
    ACTIVE = 'ACTIVE'
    COMPLETED = 'COMPLETED'
    TIMED_OUT = 'TIMED_OUT'


@dataclass(frozen=True)
class SuddenPedestrianConfig:
    """Validated configuration for one sudden-pedestrian execution."""

    scenario_id: str
    seed: int
    ego_speed: float
    pedestrian_speed: float
    pedestrian_spawn_distance: float
    trigger_distance: float
    timeout: float
    pedestrian_start_y: float
    pedestrian_end_y: float
    update_rate_hz: float
    trigger_mode: str = 'approach'
    vehicle_clearance_distance: float = 4.4
    # Signed x offset of the sidewalk point where the pedestrian starts,
    # relative to the crossing. Zero keeps the original curb start.
    sidewalk_approach_offset: float = 0.0
    # Optional stopped vehicle that hides the pedestrian from the ego sensors.
    occluder: OccluderConfig | None = None
    # Optional reaction: while crossing, the pedestrian waits instead of
    # stepping into the ego footprint inflated by ``reaction_margin``. After
    # waiting ``detour_after`` seconds it walks around the stopped car (behind
    # it, or in front when it is already ahead of the bumper), then crosses.
    # Off by default so stored experiments replay unchanged. It does not dodge
    # a car that drives into the pedestrian.
    reactive: bool = False
    reaction_margin: float = 0.5
    detour_after: float = 1.5

    @property
    def direction(self) -> int:
        """Return +1 for a pedestrian walking toward +y, otherwise -1."""
        return 1 if self.pedestrian_end_y > self.pedestrian_start_y else -1


def _mapping(value: Any, name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(f'{name} must be a mapping')
    return value


def load_sudden_pedestrian_config(path: str | Path) -> SuddenPedestrianConfig:
    """Load and validate a structured sudden-pedestrian YAML definition."""
    with Path(path).open(encoding='utf-8') as config_file:
        root = _mapping(yaml.safe_load(config_file), 'root')

    scenario = _mapping(root.get('scenario'), 'scenario')
    parameters = _mapping(scenario.get('parameters'), 'scenario.parameters')
    termination = _mapping(scenario.get('termination'), 'scenario.termination')
    environment = _mapping(scenario.get('environment'), 'scenario.environment')

    if scenario.get('type') != 'sudden_pedestrian':
        raise ValueError('scenario.type must be sudden_pedestrian')

    config = SuddenPedestrianConfig(
        scenario_id=str(scenario['id']),
        seed=int(scenario['seed']),
        ego_speed=float(parameters['ego_speed']),
        pedestrian_speed=float(parameters['pedestrian_speed']),
        pedestrian_spawn_distance=float(parameters['pedestrian_spawn_distance']),
        trigger_distance=float(parameters['trigger_distance']),
        timeout=float(termination['timeout']),
        pedestrian_start_y=float(environment['pedestrian_start_y']),
        pedestrian_end_y=float(environment['pedestrian_end_y']),
        update_rate_hz=float(environment['update_rate_hz']),
        trigger_mode=str(parameters.get('trigger_mode', 'approach')),
        vehicle_clearance_distance=float(parameters.get(
            'vehicle_clearance_distance', 4.4)),
        sidewalk_approach_offset=float(environment.get(
            'sidewalk_approach_offset', 0.0)),
        occluder=occluder_from_mapping(environment.get('occluder')),
        reactive=bool(_mapping(parameters.get('reaction', {}), 'reaction').get(
            'enabled', False)),
        reaction_margin=float(_mapping(parameters.get('reaction', {}), 'reaction').get(
            'margin', 0.5)),
        detour_after=float(_mapping(parameters.get('reaction', {}), 'reaction').get(
            'detour_after_s', 1.5)),
    )
    _validate_config(config)
    return config


def _validate_config(config: SuddenPedestrianConfig) -> None:
    if not config.scenario_id:
        raise ValueError('scenario.id must not be empty')
    if config.ego_speed <= 0.0:
        raise ValueError('ego_speed must be positive')
    if config.pedestrian_speed <= 0.0:
        raise ValueError('pedestrian_speed must be positive')
    if config.pedestrian_spawn_distance <= 0.0:
        raise ValueError('pedestrian_spawn_distance must be positive')
    if config.trigger_distance <= 0.0:
        raise ValueError('trigger_distance must be positive')
    if config.trigger_mode not in ('approach', 'after_vehicle'):
        raise ValueError('trigger_mode must be approach or after_vehicle')
    if (not math.isfinite(config.vehicle_clearance_distance)
            or config.vehicle_clearance_distance < 4.4):
        raise ValueError('vehicle_clearance_distance must clear the whole crossing')
    if config.timeout <= 0.0:
        raise ValueError('timeout must be positive')
    if (not math.isfinite(config.pedestrian_start_y)
            or not math.isfinite(config.pedestrian_end_y)
            or config.pedestrian_end_y == config.pedestrian_start_y):
        raise ValueError('pedestrian_end_y must differ from pedestrian_start_y')
    if config.update_rate_hz <= 0.0:
        raise ValueError('update_rate_hz must be positive')
    if not math.isfinite(config.sidewalk_approach_offset):
        raise ValueError('sidewalk_approach_offset must be finite')
    if not math.isfinite(config.reaction_margin) or config.reaction_margin < 0.0:
        raise ValueError('reaction.margin must be non-negative')
    if not math.isfinite(config.detour_after) or config.detour_after < 0.0:
        raise ValueError('reaction.detour_after_s must be non-negative')


# Ego chassis footprint about base_link (centred), and pedestrian radius; these
# match the appearance plugin and the collision models.
EGO_LENGTH = 4.20
EGO_WIDTH = 1.80
PEDESTRIAN_RADIUS = 0.28


@dataclass(frozen=True)
class EgoPose:
    """Planar ego pose used by the optional pedestrian reaction."""

    x: float
    y: float
    yaw: float = 0.0


def clearance_to_ego(point_x: float, point_y: float, ego: EgoPose) -> float:
    """Distance from a pedestrian centre to the ego chassis rectangle, minus radius.

    Negative values mean the pedestrian circle overlaps the chassis footprint.
    """
    dx, dy = point_x - ego.x, point_y - ego.y
    cos_yaw, sin_yaw = math.cos(ego.yaw), math.sin(ego.yaw)
    local_x = cos_yaw * dx + sin_yaw * dy
    local_y = -sin_yaw * dx + cos_yaw * dy
    out_x = max(abs(local_x) - EGO_LENGTH / 2.0, 0.0)
    out_y = max(abs(local_y) - EGO_WIDTH / 2.0, 0.0)
    if out_x == 0.0 and out_y == 0.0:
        inside = min(EGO_LENGTH / 2.0 - abs(local_x), EGO_WIDTH / 2.0 - abs(local_y))
        return -inside - PEDESTRIAN_RADIUS
    return math.hypot(out_x, out_y) - PEDESTRIAN_RADIUS


class SuddenPedestrianScenario:
    """Deterministic trigger and pedestrian-motion calculation.

    With a non-zero ``sidewalk_approach_offset`` the pedestrian first walks
    along the sidewalk to the crossing and turns into it without stopping, so
    the crossing does not look like a reaction to the vehicle. The state stays
    ``ARMED`` on the sidewalk and becomes ``ACTIVE`` at the curb.
    In ``approach`` mode the sidewalk walk starts at the trigger distance. In
    ``after_vehicle`` mode it starts at once, and the pedestrian then waits at
    the curb until the vehicle has passed.
    """

    def __init__(self, config: SuddenPedestrianConfig) -> None:
        self.config = config
        self.state = ScenarioState.WAITING_FOR_EGO
        self.crossing_x: float | None = None
        self.pedestrian_x: float | None = None
        self.pedestrian_y = config.pedestrian_start_y
        self.walking_on_sidewalk = False
        self.elapsed = 0.0
        self.waiting_for_ego = False
        self.waited_seconds = 0.0
        self.detour_x: float | None = None
        self.detours = 0
        self._current_wait = 0.0

    @property
    def at_curb(self) -> bool:
        """Return whether the pedestrian has reached the crossing start."""
        return self.pedestrian_x == self.crossing_x

    @property
    def heading(self) -> float:
        """Return the yaw the pedestrian faces, in radians."""
        if self.state == ScenarioState.ACTIVE:
            if self.detour_x is not None:
                assert self.pedestrian_x is not None
                return 0.0 if self.detour_x > self.pedestrian_x else math.pi
            return self.config.direction * math.pi / 2.0
        if not self.at_curb:
            assert self.pedestrian_x is not None and self.crossing_x is not None
            return 0.0 if self.crossing_x > self.pedestrian_x else math.pi
        return self.config.direction * math.pi / 2.0

    def arm(self, initial_ego_x: float) -> None:
        """Place the crossing point ahead of the first observed ego pose."""
        if self.state != ScenarioState.WAITING_FOR_EGO:
            raise RuntimeError('scenario can only be armed once')
        self.crossing_x = initial_ego_x + self.config.pedestrian_spawn_distance
        self.pedestrian_x = self.crossing_x + self.config.sidewalk_approach_offset
        self.state = ScenarioState.ARMED
        self.walking_on_sidewalk = (
            not self.at_curb and self.config.trigger_mode == 'after_vehicle')

    def _walk_sidewalk(self, elapsed_seconds: float) -> None:
        assert self.pedestrian_x is not None and self.crossing_x is not None
        travelled = self.config.pedestrian_speed * elapsed_seconds
        remaining = self.crossing_x - self.pedestrian_x
        if travelled >= abs(remaining):
            self.pedestrian_x = self.crossing_x
            self.walking_on_sidewalk = False
        else:
            self.pedestrian_x += math.copysign(travelled, remaining)

    def step(self, ego_x: float, elapsed_seconds: float,
             ego_pose: EgoPose | None = None) -> ScenarioState:
        """Advance the scenario using elapsed simulation time.

        ``ego_pose`` is needed only when the reaction is enabled.
        """
        if self.state == ScenarioState.WAITING_FOR_EGO:
            raise RuntimeError('scenario must be armed before stepping')
        if self.state in (ScenarioState.COMPLETED, ScenarioState.TIMED_OUT):
            return self.state
        if elapsed_seconds < 0.0:
            raise ValueError('elapsed_seconds must not be negative')

        self.elapsed += elapsed_seconds
        if self.elapsed >= self.config.timeout:
            self.state = ScenarioState.TIMED_OUT
            return self.state

        if self.state == ScenarioState.ARMED:
            assert self.crossing_x is not None
            distance_to_crossing = self.crossing_x - ego_x
            if self.config.trigger_mode == 'approach':
                if (distance_to_crossing <= self.config.trigger_distance
                        and not self.at_curb):
                    self.walking_on_sidewalk = True
                ready = distance_to_crossing <= self.config.trigger_distance
            else:
                ready = ego_x >= (self.crossing_x
                                  + self.config.vehicle_clearance_distance)
            if self.walking_on_sidewalk:
                self._walk_sidewalk(elapsed_seconds)
                # The turn into the crossing starts on the next update.
                return self.state
            if ready and self.at_curb:
                self.state = ScenarioState.ACTIVE

        if self.state == ScenarioState.ACTIVE:
            # Walk toward the configured end point in either y direction.
            direction = self.config.direction
            travelled = self.config.pedestrian_speed * elapsed_seconds
            remaining = abs(self.config.pedestrian_end_y - self.pedestrian_y)
            if self.detour_x is not None:
                self._walk_detour(travelled)
                return self.state
            if elapsed_seconds > 0.0:
                # Without elapsed time there is no step to judge; keep the
                # previous decision so the state does not flicker.
                self.waiting_for_ego = self._blocked_by_ego(
                    direction * min(travelled, remaining), ego_pose)
            if self.waiting_for_ego:
                self.waited_seconds += elapsed_seconds
                self._current_wait += elapsed_seconds
                if self._current_wait >= self.config.detour_after and ego_pose is not None:
                    self._start_detour(ego_pose)
            elif travelled >= remaining:
                self.pedestrian_y = self.config.pedestrian_end_y
                self.state = ScenarioState.COMPLETED
            else:
                self.pedestrian_y += direction * travelled
            if not self.waiting_for_ego:
                self._current_wait = 0.0

        return self.state

    def _start_detour(self, ego_pose: EgoPose) -> None:
        """Pick an x clear of the stopped car's rear (or front) end."""
        assert self.pedestrian_x is not None
        dx, dy = self.pedestrian_x - ego_pose.x, self.pedestrian_y - ego_pose.y
        local_x = math.cos(ego_pose.yaw) * dx + math.sin(ego_pose.yaw) * dy
        ahead = local_x > EGO_LENGTH / 2.0
        reach = EGO_LENGTH / 2.0 + self.config.reaction_margin + PEDESTRIAN_RADIUS + 0.2
        # The crossing is perpendicular to the road, so only the car's x
        # extent matters for walking around it.
        along = math.copysign(1.0, math.cos(ego_pose.yaw))
        self.detour_x = ego_pose.x + along * (reach if ahead else -reach)
        self.waiting_for_ego = False
        self._current_wait = 0.0
        self.detours += 1

    def _walk_detour(self, travelled: float) -> None:
        assert self.pedestrian_x is not None and self.detour_x is not None
        remaining = self.detour_x - self.pedestrian_x
        if travelled >= abs(remaining):
            self.pedestrian_x = self.detour_x
            self.detour_x = None
        else:
            self.pedestrian_x += math.copysign(travelled, remaining)

    def _blocked_by_ego(self, step_y: float, ego_pose: EgoPose | None) -> bool:
        """Return whether the next step would enter the inflated ego footprint.

        Moving away from the car is always allowed, so a pedestrian that a
        moving car has already reached is not frozen in place.
        """
        if not self.config.reactive or ego_pose is None or step_y == 0.0:
            return False
        assert self.pedestrian_x is not None
        now = clearance_to_ego(self.pedestrian_x, self.pedestrian_y, ego_pose)
        after = clearance_to_ego(self.pedestrian_x, self.pedestrian_y + step_y, ego_pose)
        return after < self.config.reaction_margin and after < now
