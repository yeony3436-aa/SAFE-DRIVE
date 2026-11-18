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

    @property
    def at_curb(self) -> bool:
        """Return whether the pedestrian has reached the crossing start."""
        return self.pedestrian_x == self.crossing_x

    @property
    def heading(self) -> float:
        """Return the yaw the pedestrian faces, in radians."""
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

    def step(self, ego_x: float, elapsed_seconds: float) -> ScenarioState:
        """Advance the scenario using elapsed simulation time."""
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
            if travelled >= remaining:
                self.pedestrian_y = self.config.pedestrian_end_y
                self.state = ScenarioState.COMPLETED
            else:
                self.pedestrian_y += direction * travelled

        return self.state
