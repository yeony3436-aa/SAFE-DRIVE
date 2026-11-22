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


def _reactive_config(**changes):
    from dataclasses import replace
    return replace(make_config(), reactive=True, reaction_margin=0.5, **changes)


def test_clearance_to_ego_rectangle():
    from safe_drive_scenario.sudden_pedestrian import clearance_to_ego, EgoPose
    ego = EgoPose(0.0, 0.0, 0.0)
    assert clearance_to_ego(0.0, 2.0, ego) == pytest.approx(2.0 - 0.9 - 0.28)
    assert clearance_to_ego(3.1, 0.0, ego) == pytest.approx(3.1 - 2.1 - 0.28)
    assert clearance_to_ego(0.0, 0.0, ego) < 0.0
    rotated = EgoPose(0.0, 0.0, math.pi / 2.0)
    assert clearance_to_ego(0.0, 3.1, rotated) == pytest.approx(3.1 - 2.1 - 0.28)


def _activate(scenario):
    scenario.arm(initial_ego_x=-15.0)
    crossing = scenario.crossing_x
    while scenario.state != ScenarioState.ACTIVE:
        scenario.step(ego_x=crossing - 1.0, elapsed_seconds=0.05)
    return crossing


def test_reactive_pedestrian_waits_beside_stopped_car_then_resumes():
    from safe_drive_scenario.sudden_pedestrian import clearance_to_ego, EgoPose
    scenario = SuddenPedestrianScenario(_reactive_config(detour_after=100.0))
    crossing = _activate(scenario)
    stopped = EgoPose(crossing, 0.0, 0.0)  # car stopped across the crossing
    for _ in range(200):
        scenario.step(ego_x=crossing, elapsed_seconds=0.05, ego_pose=stopped)
        # A zero-length update keeps the decision instead of flickering.
        scenario.step(ego_x=crossing, elapsed_seconds=0.0, ego_pose=stopped)
        assert scenario.waiting_for_ego or scenario.pedestrian_y < -1.0
    assert scenario.waiting_for_ego
    assert scenario.state == ScenarioState.ACTIVE
    gap = clearance_to_ego(scenario.pedestrian_x, scenario.pedestrian_y, stopped)
    assert 0.0 < gap < 0.5 + 0.1
    moved_away = EgoPose(crossing + 20.0, 0.0, 0.0)
    for _ in range(400):
        scenario.step(ego_x=crossing + 20.0, elapsed_seconds=0.05, ego_pose=moved_away)
    assert scenario.state == ScenarioState.COMPLETED
    assert scenario.waited_seconds > 5.0
    assert scenario.detours == 0


def test_reactive_pedestrian_walks_behind_stopped_car_without_overlap():
    from safe_drive_scenario.sudden_pedestrian import clearance_to_ego, EgoPose
    scenario = SuddenPedestrianScenario(_reactive_config())
    crossing = _activate(scenario)
    stopped = EgoPose(crossing, 0.0, 0.0)
    clearances = []
    for _ in range(600):
        scenario.step(ego_x=crossing, elapsed_seconds=0.05, ego_pose=stopped)
        clearances.append(clearance_to_ego(
            scenario.pedestrian_x, scenario.pedestrian_y, stopped))
        if scenario.state == ScenarioState.COMPLETED:
            break
    assert scenario.state == ScenarioState.COMPLETED
    assert scenario.detours == 1
    assert scenario.pedestrian_x < crossing - 2.1  # passed behind the rear bumper
    assert min(clearances) > 0.45


def test_reactive_pedestrian_ahead_of_bumper_detours_in_front():
    from safe_drive_scenario.sudden_pedestrian import EgoPose
    scenario = SuddenPedestrianScenario(_reactive_config())
    crossing = _activate(scenario)
    stopped = EgoPose(crossing - 2.6, 0.0, 0.0)  # front bumper 0.5 m short of x
    for _ in range(600):
        scenario.step(ego_x=crossing - 2.6, elapsed_seconds=0.05, ego_pose=stopped)
        if scenario.state == ScenarioState.COMPLETED:
            break
    assert scenario.state == ScenarioState.COMPLETED
    assert scenario.pedestrian_x > crossing - 2.6 + 2.1


def test_default_pedestrian_ignores_ego_pose():
    from safe_drive_scenario.sudden_pedestrian import EgoPose
    scenario = SuddenPedestrianScenario(make_config())
    scenario.arm(initial_ego_x=-15.0)
    crossing = scenario.crossing_x
    for _ in range(2000):
        scenario.step(ego_x=crossing, elapsed_seconds=0.05,
                      ego_pose=EgoPose(crossing, 0.0, 0.0))
    assert scenario.state in (ScenarioState.COMPLETED, ScenarioState.TIMED_OUT)
    assert not scenario.waiting_for_ego
