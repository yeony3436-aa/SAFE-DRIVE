"""Configuration and result checks for the two crossing conditions."""

import copy
import json
from pathlib import Path
import sqlite3
import sys
import tempfile

import pytest
import yaml

import run_unsignalized_validation
from run_unsignalized_validation import (
    DEFAULT_CONFIG, passed, route_variant, scenario_variant, validate,
)
from unsignalized_result_store import clear_runs, list_runs, save_runs


def config():
    return yaml.safe_load(DEFAULT_CONFIG.read_text(encoding='utf-8'))


def test_config_rejects_ambiguous_presence_and_bad_speed():
    value = config()
    validate(value)
    value['cases']['empty_crossing']['pedestrian_present'] = 'false'
    with pytest.raises(ValueError):
        validate(value)
    value = config()
    value['cases']['pedestrian_crossing']['requested_speed_mps'] = -1
    with pytest.raises(ValueError):
        validate(value)
    value = config()
    value['crossing_clear_y_m'] = 4.0
    with pytest.raises(ValueError):
        validate(value)
    value = config()
    value['cases']['pedestrian_crossing']['trigger_distance_m'] = 7.0
    with pytest.raises(ValueError):
        validate(value)
    value = config()
    value['cases']['pedestrian_waiting']['vehicle_clearance_distance_m'] = float('nan')
    with pytest.raises(ValueError):
        validate(value)


def test_generated_variants_change_only_requested_inputs():
    value = config()
    route = {'waypoint_follower': {'ros__parameters': {
        'target_speed': 1.2, 'max_linear_speed': 1.2,
        'yield_hold_seconds': 1.5}}}
    case = copy.deepcopy(value['cases']['pedestrian_crossing'])
    case['requested_speed_mps'] = 1.5
    updated = route_variant(route, case)
    assert updated['waypoint_follower']['ros__parameters']['target_speed'] == 1.5
    assert route['waypoint_follower']['ros__parameters']['target_speed'] == 1.2
    assert updated['waypoint_follower']['ros__parameters']['yield_hold_seconds'] == 1.5
    scenario = {'scenario': {'id': 'OLD', 'seed': 0, 'parameters': {
        'ego_speed': 1.2, 'trigger_distance': 9.0,
        'pedestrian_speed': 1.0}}}
    generated = scenario_variant(scenario, case, 'pedestrian_crossing')
    assert generated['scenario']['parameters']['ego_speed'] == 1.5
    assert scenario['scenario']['parameters']['ego_speed'] == 1.2


def test_waiting_variant_delays_crossing_until_vehicle_clears():
    case = config()['cases']['pedestrian_waiting']
    template = yaml.safe_load((Path(__file__).parents[1] /
        config()['scenario_template']).read_text(encoding='utf-8'))
    generated = scenario_variant(template, case, 'pedestrian_waiting')
    assert generated['scenario']['parameters']['trigger_mode'] == 'after_vehicle'
    assert generated['scenario']['parameters']['vehicle_clearance_distance'] == 4.4
    assert generated['scenario']['termination']['timeout'] == 60.0


def test_outcome_requires_stop_clear_entry_route_and_no_contact():
    acceptance = config()['acceptance']
    record = {
        'parameters': {'pedestrian_present': True},
        'yield_result': {'passed': True, 'entry_state': 'COMPLETED',
                         'entry_models_fresh': True,
                         'actor_clear_at_entry': True,
                         'max_stop_duration_s': 1.2,
                         'minimum_front_gap_while_active_m': 0.9},
        'route_result': {'passed': True},
        'safety_result': {'scenario_completed': True, 'collision': False,
                          'min_distance': 7.0},
    }
    assert passed(record, acceptance)
    record['safety_result']['collision'] = True
    assert not passed(record, acceptance)
    record['safety_result']['collision'] = False
    record['yield_result']['entry_state'] = 'ACTIVE'
    assert not passed(record, acceptance)
    record['parameters']['pedestrian_present'] = False
    record['yield_result']['entry_state'] = 'NO_PEDESTRIAN'
    record['yield_result']['collision'] = False
    assert passed(record, acceptance)


def test_waiting_pedestrian_requires_measured_rear_clearance():
    record = {
        'parameters': {'pedestrian_present': True, 'trigger_mode': 'after_vehicle'},
        'yield_result': {'passed': True, 'entry_state': 'ARMED',
                         'entry_waiting_at_curb': True,
                         'entry_models_fresh': True, 'actor_clear_at_entry': True,
                         'max_stop_duration_s': 1.9},
        'route_result': {'passed': True},
        'safety_result': {'scenario_completed': True, 'collision': False,
                          'min_distance': 2.5,
                          'rear_clearance_at_crossing_start_m': 0.45},
    }
    assert passed(record, config()['acceptance'])
    record['safety_result']['rear_clearance_at_crossing_start_m'] = -0.01
    assert not passed(record, config()['acceptance'])


def test_sqlite_save_list_and_clear_retains_evidence(tmp_path):
    output = tmp_path / 'output'
    run_dir = output / 'empty_crossing'
    run_dir.mkdir(parents=True)
    (run_dir / 'route.yaml').write_text('route: configured\n')
    (run_dir / 'launch.log').write_text('vehicle stopped\n')
    database = tmp_path / 'runs.sqlite3'
    summary = {'finished_utc': '2026-11-07T00:00:00+00:00'}
    record = {'case': 'empty_crossing', 'passed': True}
    row = {'stop_duration_s': 1.9, 'collision': False,
           'route_completed': True}
    assert save_runs(database, summary, output, [record], [row]) == [1]
    saved = list_runs(database)
    assert len(saved) == 1
    assert saved[0]['case_name'] == 'empty_crossing'
    with sqlite3.connect(database) as connection:
        bundle = json.loads(connection.execute(
            'SELECT bundle_json FROM runs').fetchone()[0])
    assert bundle['route_yaml'] == 'route: configured\n'
    assert bundle['launch_log'] == 'vehicle stopped\n'
    assert bundle['scenario_yaml'] is None
    assert clear_runs(database) == 1
    assert list_runs(database) == []


def test_default_run_is_temporary_and_save_is_opt_in(tmp_path, monkeypatch):
    created: list[Path] = []
    actual_temporary_directory = tempfile.TemporaryDirectory

    def tracked_temporary_directory(*args, **kwargs):
        kwargs['dir'] = tmp_path
        temporary = actual_temporary_directory(*args, **kwargs)
        created.append(Path(temporary.name))
        return temporary

    def fake_run_case(name, case, _route_template, _scenario_template,
                      output, _timeout, _gui, _acceptance, _clear_y,
                      _lane_clear_margin=1.0):
        run_dir = output / name
        run_dir.mkdir()
        (run_dir / 'route.yaml').write_text('route: configured\n')
        (run_dir / 'launch.log').write_text('simulated run\n')
        return {
            'case': name, 'parameters': case, 'passed': True,
            'yield_result': {
                'passed': True, 'entry_state': 'NO_PEDESTRIAN',
                'entry_models_fresh': True, 'actor_clear_at_entry': True,
                'max_stop_duration_s': 1.9, 'collision': False},
            'route_result': {'passed': True, 'goal_reached': True},
        }

    monkeypatch.setattr(run_unsignalized_validation.tempfile,
                        'TemporaryDirectory', tracked_temporary_directory)
    monkeypatch.setattr(run_unsignalized_validation, 'run_case', fake_run_case)
    database = tmp_path / 'saved.sqlite3'
    arguments = ['run_unsignalized_validation.py', '--case', 'empty_crossing',
                 '--db-file', str(database)]
    monkeypatch.setattr(sys, 'argv', arguments)
    assert run_unsignalized_validation.main() == 0
    assert not created[-1].exists()
    assert not database.exists()

    monkeypatch.setattr(sys, 'argv', arguments + ['--save'])
    assert run_unsignalized_validation.main() == 0
    assert not created[-1].exists()
    assert len(list_runs(database)) == 1

    monkeypatch.setattr(sys, 'argv', arguments[:1] + [
        '--db-file', str(database), '--clear-db'])
    assert run_unsignalized_validation.main() == 0
    assert list_runs(database) == []

    kept = tmp_path / 'kept'
    monkeypatch.setattr(sys, 'argv', arguments + ['--output-dir', str(kept)])
    assert run_unsignalized_validation.main() == 0
    assert (kept / 'summary.json').is_file()
    assert run_unsignalized_validation.main() == 0
    assert len(list(kept.glob('run_*/summary.json'))) == 1


def test_southbound_variant_mirrors_crossing_and_lane_clear_accepts_active_entry():
    value = config()
    template = yaml.safe_load(
        (run_unsignalized_validation.ROOT / value['scenario_template']).read_text())
    case = value['cases']['approaching_crossing']
    generated = scenario_variant(template, case, 'approaching_crossing')
    environment = generated['scenario']['environment']
    assert environment['pedestrian_start_y'] == 5.2
    assert environment['pedestrian_end_y'] == -5.2
    assert environment['sidewalk_approach_offset'] == 4.0
    record = {
        'parameters': {'pedestrian_present': True, 'yield_release': 'lane_clear'},
        'yield_result': {'passed': True, 'entry_state': 'ACTIVE',
                         'entry_models_fresh': True, 'actor_clear_at_entry': True,
                         'max_stop_duration_s': 1.5,
                         'minimum_front_gap_while_active_m': 0.9},
        'route_result': {'passed': True},
        'safety_result': {'scenario_completed': True, 'collision': False,
                          'min_distance': 3.0},
    }
    assert passed(record, value['acceptance'])
    record['parameters']['yield_release'] = 'full_crossing'
    assert not passed(record, value['acceptance'])
    bad = copy.deepcopy(value)
    bad['cases']['approaching_crossing']['yield_release'] = 'eager'
    with pytest.raises(ValueError):
        validate(bad)
