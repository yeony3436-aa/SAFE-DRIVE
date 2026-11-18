import math
from pathlib import Path

import pytest

from safe_drive_scenario.sudden_pedestrian import (
    load_sudden_pedestrian_config,
    ScenarioState,
    SuddenPedestrianConfig,
    SuddenPedestrianScenario,
)


def make_config(**overrides):
    values = {
        'scenario_id': 'SCENARIO-TEST',
        'seed': 42,
        'ego_speed': 2.0,
        'pedestrian_speed': 1.0,
        'pedestrian_spawn_distance': 10.0,
        'trigger_distance': 3.0,
        'timeout': 30.0,
        'pedestrian_start_y': -4.0,
        'pedestrian_end_y': 4.0,
        'update_rate_hz': 20.0,
    }
    values.update(overrides)
    return SuddenPedestrianConfig(**values)


def test_scenario_arms_relative_to_initial_ego_pose():
    scenario = SuddenPedestrianScenario(make_config())

    scenario.arm(initial_ego_x=-15.0)

    assert scenario.state == ScenarioState.ARMED
    assert scenario.crossing_x == pytest.approx(-5.0)
    assert scenario.pedestrian_y == pytest.approx(-4.0)


def test_pedestrian_stays_armed_before_trigger_distance():
    scenario = SuddenPedestrianScenario(make_config())
    scenario.arm(initial_ego_x=-15.0)

    scenario.step(ego_x=-9.0, elapsed_seconds=0.5)

    assert scenario.state == ScenarioState.ARMED
    assert scenario.pedestrian_y == pytest.approx(-4.0)


def test_pedestrian_moves_after_trigger():
    scenario = SuddenPedestrianScenario(make_config())
    scenario.arm(initial_ego_x=-15.0)

    scenario.step(ego_x=-8.0, elapsed_seconds=0.5)

    assert scenario.state == ScenarioState.ACTIVE
    assert scenario.pedestrian_y == pytest.approx(-3.5)


def test_scenario_completes_after_pedestrian_crosses_road():
    scenario = SuddenPedestrianScenario(
        make_config(pedestrian_start_y=-1.0, pedestrian_end_y=1.0)
    )
    scenario.arm(initial_ego_x=-15.0)

    scenario.step(ego_x=-8.0, elapsed_seconds=2.0)

    assert scenario.state == ScenarioState.COMPLETED
    assert scenario.pedestrian_y == pytest.approx(1.0)


def test_scenario_times_out_without_trigger():
    scenario = SuddenPedestrianScenario(make_config(timeout=2.0))
    scenario.arm(initial_ego_x=-15.0)

    scenario.step(ego_x=-15.0, elapsed_seconds=2.0)

    assert scenario.state == ScenarioState.TIMED_OUT


def test_waiting_pedestrian_crosses_only_after_rear_clears():
    scenario = SuddenPedestrianScenario(make_config(
        trigger_mode='after_vehicle', vehicle_clearance_distance=4.4))
    scenario.arm(initial_ego_x=-15.0)
    scenario.step(ego_x=-0.7, elapsed_seconds=1.0)
    assert scenario.state == ScenarioState.ARMED
    scenario.step(ego_x=-0.5, elapsed_seconds=0.1)
    assert scenario.state == ScenarioState.ACTIVE


def test_repository_config_loads():
    config_path = Path(__file__).parents[1] / 'config' / 'sudden_pedestrian.yaml'

    config = load_sudden_pedestrian_config(config_path)

    assert config.scenario_id == 'SCENARIO-0001'
    assert config.ego_speed == pytest.approx(2.0)
    assert config.pedestrian_end_y > config.pedestrian_start_y


def test_southbound_pedestrian_walks_toward_negative_y_and_completes():
    scenario = SuddenPedestrianScenario(
        make_config(pedestrian_start_y=5.0, pedestrian_end_y=-5.0))
    assert scenario.config.direction == -1
    scenario.arm(0.0)
    scenario.step(8.0, 0.1)
    assert scenario.state == ScenarioState.ACTIVE
    scenario.step(8.0, 4.0)
    assert scenario.pedestrian_y == pytest.approx(5.0 - 4.1)
    assert scenario.step(8.0, 6.0) == ScenarioState.COMPLETED
    assert scenario.pedestrian_y == -5.0


def test_equal_start_and_end_is_rejected(tmp_path):
    with pytest.raises(ValueError):
        from safe_drive_scenario.sudden_pedestrian import _validate_config
        _validate_config(make_config(pedestrian_start_y=1.0, pedestrian_end_y=1.0))


def test_repository_southbound_config_loads():
    path = (Path(__file__).resolve().parents[1]
            / 'config/unsignalized_crossing_southbound.yaml')
    config = load_sudden_pedestrian_config(path)
    assert config.direction == -1


def test_sidewalk_lead_in_walks_to_curb_then_crosses_without_stopping():
    scenario = SuddenPedestrianScenario(make_config(sidewalk_approach_offset=-2.0))
    scenario.arm(initial_ego_x=-15.0)
    assert scenario.pedestrian_x == pytest.approx(-7.0)
    assert scenario.heading == pytest.approx(0.0)
    # Before the trigger the pedestrian stands on the sidewalk.
    scenario.step(ego_x=-9.0, elapsed_seconds=0.5)
    assert scenario.pedestrian_x == pytest.approx(-7.0)
    # The trigger starts the sidewalk walk; the state stays ARMED off the road.
    scenario.step(ego_x=-8.0, elapsed_seconds=1.0)
    assert scenario.state == ScenarioState.ARMED
    assert scenario.pedestrian_x == pytest.approx(-6.0)
    assert scenario.pedestrian_y == pytest.approx(-4.0)
    scenario.step(ego_x=-8.0, elapsed_seconds=1.0)
    assert scenario.pedestrian_x == pytest.approx(-5.0)
    assert scenario.heading == pytest.approx(math.pi / 2.0)
    scenario.step(ego_x=-8.0, elapsed_seconds=0.5)
    assert scenario.state == ScenarioState.ACTIVE
    assert scenario.pedestrian_y == pytest.approx(-3.5)


def test_sidewalk_lead_in_keeps_walking_after_trigger_even_if_ego_stops():
    scenario = SuddenPedestrianScenario(make_config(sidewalk_approach_offset=3.0))
    scenario.arm(initial_ego_x=-15.0)
    assert scenario.heading == pytest.approx(math.pi)
    scenario.step(ego_x=-8.0, elapsed_seconds=0.1)
    for _ in range(40):
        scenario.step(ego_x=-8.0, elapsed_seconds=0.1)
    assert scenario.state == ScenarioState.ACTIVE
    assert scenario.pedestrian_x == pytest.approx(-5.0)


def test_waiting_pedestrian_walks_to_curb_at_once_and_waits_for_vehicle():
    scenario = SuddenPedestrianScenario(make_config(
        trigger_mode='after_vehicle', sidewalk_approach_offset=-1.0))
    scenario.arm(initial_ego_x=-15.0)
    scenario.step(ego_x=-15.0, elapsed_seconds=1.0)
    scenario.step(ego_x=-10.0, elapsed_seconds=1.0)
    assert scenario.at_curb
    assert scenario.state == ScenarioState.ARMED
    scenario.step(ego_x=-0.5, elapsed_seconds=0.1)
    assert scenario.state == ScenarioState.ACTIVE


def test_repository_unsignalized_configs_use_sidewalk_lead_in():
    root = Path(__file__).resolve().parents[1] / 'config'
    north = load_sudden_pedestrian_config(root / 'unsignalized_crossing.yaml')
    south = load_sudden_pedestrian_config(root / 'unsignalized_crossing_southbound.yaml')
    assert north.sidewalk_approach_offset < 0.0 < south.sidewalk_approach_offset


def test_occluded_config_places_van_outside_sensor_corridor():
    root = Path(__file__).resolve().parents[1] / 'config'
    config = load_sudden_pedestrian_config(root / 'unsignalized_crossing_occluded.yaml')
    assert config.occluder is not None and config.direction == -1
    x_min, x_max, y_min, y_max = config.occluder.footprint(27.0)
    # The sensor decision watches x = 26.1..27.9; the van must stay outside.
    assert x_max < 26.1 and 0.0 < y_min and y_max < 4.0


def test_occluder_rejects_non_positive_size():
    from safe_drive_scenario.occluder import occluder_from_mapping
    with pytest.raises(ValueError):
        occluder_from_mapping({'offset_x': -4.0, 'center_y': 1.75, 'length': 0.0})
    assert occluder_from_mapping(None) is None
