#!/usr/bin/env python3
"""Run pedestrian-present and empty unsignalized crossing cases in Gazebo."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import tempfile
import time

import yaml

from run_pedestrian_sweep import ROOT, git_value, sha256, utc_now
from unsignalized_result_store import clear_runs, list_runs, save_runs


DEFAULT_CONFIG = ROOT / 'config/unsignalized_validation.yaml'
DEFAULT_DATABASE = ROOT / 'data/unsignalized_runs.sqlite3'
RELEASE_POLICIES = ('full_crossing', 'lane_clear')
DIRECTIONS = ('northbound', 'southbound')


def validate(config: dict) -> None:
    if not isinstance(config.get('cases'), dict) or not config['cases']:
        raise ValueError('cases must be a nonempty mapping')
    clear_y = config['crossing_clear_y_m']
    if (isinstance(clear_y, bool) or not isinstance(clear_y, (float, int))
            or not math.isfinite(clear_y) or clear_y <= 4.25):
        raise ValueError('crossing_clear_y_m must be beyond the north road edge')
    trigger_minimum = config.get('minimum_trigger_distance_m', 8.0)
    if (isinstance(trigger_minimum, bool)
            or not isinstance(trigger_minimum, (float, int))
            or not math.isfinite(trigger_minimum) or trigger_minimum <= 0):
        raise ValueError('minimum_trigger_distance_m must be positive and finite')
    margin = config.get('lane_clear_margin_m', 1.0)
    if (isinstance(margin, bool) or not isinstance(margin, (float, int))
            or not 0 < margin < 4):
        raise ValueError('lane_clear_margin_m must be between 0 and 4 m')
    acceptance = config['acceptance']
    for name in ('minimum_stop_seconds', 'minimum_front_gap_while_active_m'):
        value = acceptance[name]
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not (
                math.isfinite(value) and value > 0):
            raise ValueError(f'{name} must be a positive finite number')
    for name, case in config['cases'].items():
        if not isinstance(case.get('pedestrian_present'), bool):
            raise ValueError(f'{name}: pedestrian_present must be boolean')
        if not isinstance(case.get('sensor_decision', False), bool):
            raise ValueError(f'{name}: sensor_decision must be boolean')
        if isinstance(case.get('seed'), bool) or not isinstance(case.get('seed'), int):
            raise ValueError(f'{name}: seed must be an integer')
        for key in (('requested_speed_mps', 'trigger_distance_m',
                     'pedestrian_speed_mps') if case['pedestrian_present']
                    else ('requested_speed_mps',)):
            value = case.get(key)
            if isinstance(value, bool) or not isinstance(value, (float, int)) or not (
                    math.isfinite(value) and value > 0):
                raise ValueError(f'{name}: {key} must be a positive finite number')
        mode = case.get('trigger_mode', 'approach')
        if mode not in ('approach', 'after_vehicle'):
            raise ValueError(f'{name}: invalid trigger_mode')
        if case.get('yield_release', 'full_crossing') not in RELEASE_POLICIES:
            raise ValueError(f'{name}: yield_release must be one of {RELEASE_POLICIES}')
        if case.get('pedestrian_direction', 'northbound') not in DIRECTIONS:
            raise ValueError(f'{name}: pedestrian_direction must be one of {DIRECTIONS}')
        if (case.get('pedestrian_direction', 'northbound') == 'southbound'
                and mode != 'approach'):
            raise ValueError(f'{name}: southbound crossings use the approach trigger')
        if (case['pedestrian_present'] and mode == 'approach'
                and case['trigger_distance_m'] < trigger_minimum):
            raise ValueError(
                f'{name}: trigger distance starts after the mandatory stop; '
                f'use at least {trigger_minimum:g} m')
        if case['pedestrian_present'] and mode == 'after_vehicle':
            clearance = case.get('vehicle_clearance_distance_m')
            if (isinstance(clearance, bool)
                    or not isinstance(clearance, (int, float))
                    or not math.isfinite(clearance) or clearance < 4.4):
                raise ValueError(f'{name}: vehicle clearance must be at least 4.4 m')
            timeout = case.get('timeout_s')
            if (isinstance(timeout, bool) or not isinstance(timeout, (int, float))
                    or not math.isfinite(timeout) or timeout <= 0):
                raise ValueError(f'{name}: timeout_s must be positive')


def route_variant(template: dict, case: dict) -> dict:
    result = json.loads(json.dumps(template))
    params = result['waypoint_follower']['ros__parameters']
    speed = float(case['requested_speed_mps'])
    params['target_speed'] = speed
    params['max_linear_speed'] = speed
    return result


def scenario_variant(template: dict, case: dict, name: str) -> dict:
    result = json.loads(json.dumps(template))
    scenario = result['scenario']
    scenario['id'] = f'UNSIGNALIZED-{name.upper()}'
    scenario['seed'] = case['seed']
    params = scenario['parameters']
    params['ego_speed'] = float(case['requested_speed_mps'])
    params['pedestrian_speed'] = float(case['pedestrian_speed_mps'])
    params['trigger_distance'] = float(case['trigger_distance_m'])
    params['trigger_mode'] = case.get('trigger_mode', 'approach')
    if params['trigger_mode'] == 'after_vehicle':
        params['vehicle_clearance_distance'] = float(
            case['vehicle_clearance_distance_m'])
        scenario['termination']['timeout'] = float(case['timeout_s'])
    if 'occluder' in case:
        scenario['environment']['occluder'] = dict(case['occluder'])
    if 'sidewalk_approach_offset_m' in case:
        scenario['environment']['sidewalk_approach_offset'] = float(
            case['sidewalk_approach_offset_m'])
    if case.get('pedestrian_direction', 'northbound') == 'southbound' \
            and scenario['environment']['pedestrian_start_y'] < 0:
        # Start on the north sidewalk and finish on the south sidewalk at the
        # same distances from the road edges as the northbound template.
        environment = scenario['environment']
        start, end = environment['pedestrian_start_y'], environment['pedestrian_end_y']
        environment['pedestrian_start_y'] = float(end)
        environment['pedestrian_end_y'] = -float(end)
        # Mirror the sidewalk lead-in so the pedestrian walks toward the ego.
        environment['sidewalk_approach_offset'] = -float(
            environment.get('sidewalk_approach_offset', 0.0))
        if not start < 0 < end:
            raise ValueError('template must cross northbound from south to north')
    return result


def passed(record: dict, acceptance: dict) -> bool:
    yield_result = record.get('yield_result') or {}
    route_result = record.get('route_result') or {}
    safety = record.get('safety_result') or {}
    present = record['parameters']['pedestrian_present']
    if (record.get('error') or not yield_result.get('passed')
            or not route_result.get('passed')
            or yield_result.get('entry_models_fresh') is not True
            or yield_result.get('actor_clear_at_entry') is not True
            or yield_result.get('max_stop_duration_s', 0)
            < acceptance['minimum_stop_seconds']):
        return False
    if present:
        # The blocking gap equals the active gap for full_crossing; older
        # records without it fall back to the active gap.
        gap = yield_result.get('minimum_front_gap_while_blocking_m',
                               yield_result.get('minimum_front_gap_while_active_m'))
        distance = safety.get('min_distance')
        waiting = record['parameters'].get('trigger_mode') == 'after_vehicle'
        lane_clear = record['parameters'].get('yield_release') == 'lane_clear'
        # lane_clear may enter while the pedestrian still walks on the far
        # side; full_crossing requires the scenario to have completed.
        release_states = ('ACTIVE', 'COMPLETED') if lane_clear else ('COMPLETED',)
        crossing_valid = (
            yield_result.get('entry_state') == 'ARMED'
            and yield_result.get('entry_waiting_at_curb') is True
            and isinstance(safety.get('rear_clearance_at_crossing_start_m'),
                           (float, int))
            and safety['rear_clearance_at_crossing_start_m'] >= 0
            if waiting else
            yield_result.get('entry_state') in release_states
            and isinstance(gap, (float, int))
            and gap >= acceptance['minimum_front_gap_while_active_m'])
        return (crossing_valid
                and isinstance(distance, (float, int))
                and math.isfinite(distance) and distance >= 0
                and safety.get('scenario_completed') is True
                and safety.get('collision') is False)
    return (yield_result.get('entry_state') == 'NO_PEDESTRIAN'
            and yield_result.get('collision') is False)


def run_case(name: str, case: dict, route_template: dict,
             scenario_template: dict, output: Path, timeout_wall: float,
             gui: bool, acceptance: dict, crossing_clear_y: float,
             lane_clear_margin: float = 1.0, extra_launch_args: tuple = (),
             required_keys: tuple = ('yield', 'route_result', 'safety'),
             grace_seconds: float = 0.0) -> dict:
    """Run one fresh Gazebo case and collect its result files.

    Risk experiments pass ``extra_launch_args`` (sensor degradation, seed),
    wait only for ``required_keys`` (a collision may stop the route from
    finishing) and allow ``grace_seconds`` for the remaining monitors.
    """
    import rclpy
    from gazebo_msgs.msg import PerformanceMetrics

    run_dir = output / name
    run_dir.mkdir()
    route_path = run_dir / 'route.yaml'
    route_path.write_text(yaml.safe_dump(route_variant(route_template, case),
                                         sort_keys=False), encoding='utf-8')
    scenario_path = run_dir / 'scenario.yaml'
    if case['pedestrian_present']:
        scenario_path.write_text(yaml.safe_dump(
            scenario_variant(scenario_template, case, name), sort_keys=False),
            encoding='utf-8')
    files = {key: run_dir / f'{key}.json'
             for key in ('yield', 'route_result', 'safety')}
    command = [
        'ros2', 'launch', 'safe_drive_bringup',
        'unsignalized_right_turn.launch.py',
        f'gui:={str(gui).lower()}',
        f'pedestrian_present:={str(case["pedestrian_present"]).lower()}',
        f'sensor_decision:={str(case.get("sensor_decision", False)).lower()}',
        f'crossing_clear_y:={crossing_clear_y}',
        f'yield_release:={case.get("yield_release", "full_crossing")}',
        f'pedestrian_direction:={case.get("pedestrian_direction", "northbound")}',
        f'lane_clear_margin:={lane_clear_margin}',
        f'route_file:={route_path}',
        f'yield_result_file:={files["yield"]}',
        f'route_result_file:={files["route_result"]}',
        *extra_launch_args,
    ]
    if case['pedestrian_present']:
        command.extend((f'scenario_config:={scenario_path}',
                        f'safety_result_file:={files["safety"]}'))
    record = {
        'case': name, 'parameters': case, 'started_utc': utc_now(),
        'command': command, 'route_sha256': sha256(route_path),
        'scenario_sha256': (sha256(scenario_path)
                            if case['pedestrian_present'] else None),
        'seed_note': 'The current crossing scenario has no random draw.',
    }
    factors: list[float] = []
    rclpy.init()
    node = rclpy.create_node('safe_drive_unsignalized_performance_recorder')

    def on_performance(message: PerformanceMetrics) -> None:
        if math.isfinite(message.real_time_factor):
            factors.append(message.real_time_factor)

    node.create_subscription(PerformanceMetrics, '/performance_metrics',
                             on_performance, 10)
    environment = os.environ.copy()
    environment['ROS_LOG_DIR'] = str(run_dir / 'ros_logs')
    environment['GAZEBO_LOG_PATH'] = str(run_dir / 'gazebo_logs')
    required = [files[key] for key in required_keys
                if key != 'safety' or case['pedestrian_present']]
    start = time.monotonic()
    with (run_dir / 'launch.log').open('w', encoding='utf-8') as log:
        process = subprocess.Popen(command, cwd=ROOT / 'ros2_ws',
                                   stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True, env=environment)
        try:
            while not all(path.is_file() and path.stat().st_size > 0
                          for path in required):
                if process.poll() is not None:
                    record['error'] = f'launch exited before results: {process.returncode}'
                    break
                if time.monotonic() - start > timeout_wall:
                    record['error'] = f'wall timeout after {timeout_wall:g} s'
                    break
                rclpy.spin_once(node, timeout_sec=0.5)
            grace_end = time.monotonic() + grace_seconds
            while ('error' not in record and time.monotonic() < grace_end
                   and process.poll() is None
                   and not all(path.is_file() for path in files.values())):
                rclpy.spin_once(node, timeout_sec=0.5)
        except KeyboardInterrupt:
            record['error'] = 'interrupted by user'
            record['interrupted'] = True
        finally:
            if process.poll() is None:
                # Let ros2 launch forward one interrupt to its child nodes.
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=8)
            node.destroy_node()
            rclpy.shutdown()
    for key, filename in files.items():
        if filename.is_file():
            try:
                record[f'{key}_result' if key != 'route_result' else key] = json.loads(
                    filename.read_text(encoding='utf-8'))
            except json.JSONDecodeError as error:
                record['error'] = f'invalid {key} JSON: {error}'
    record['median_real_time_factor'] = (
        statistics.median(factors) if factors else None)
    record['real_time_factor_samples'] = factors
    record['elapsed_wall_seconds'] = round(time.monotonic() - start, 3)
    record['finished_utc'] = utc_now()
    record['passed'] = passed(record, acceptance)
    (run_dir / 'record.json').write_text(
        json.dumps(record, indent=2) + '\n', encoding='utf-8')
    return record


def run_validation(args: argparse.Namespace, parser: argparse.ArgumentParser,
                   output: Path) -> int:
    """Execute selected cases while their temporary or requested files exist."""
    config = yaml.safe_load(args.config.read_text(encoding='utf-8'))
    validate(config)
    if args.timeout_wall <= 0:
        parser.error('--timeout-wall must be positive')
    names = args.case or list(config['cases'])
    if len(set(names)) != len(names) or any(name not in config['cases'] for name in names):
        parser.error('case names must be unique and present in config')
    route_path = ROOT / config['route_template']
    scenario_path = ROOT / config['scenario_template']
    route_template = yaml.safe_load(route_path.read_text(encoding='utf-8'))
    scenario_template = yaml.safe_load(scenario_path.read_text(encoding='utf-8'))
    summary = {
        'schema_version': 1, 'kind': 'unsignalized_crossing_validation',
        'started_utc': utc_now(), 'config': config,
        'config_sha256': sha256(args.config),
        'route_template_sha256': sha256(route_path),
        'scenario_template_sha256': sha256(scenario_path),
        'world_sha256': sha256(ROOT / 'ros2_ws/src/safe_drive_sim/worlds/connected_road.world'),
        'git_commit': git_value('rev-parse', 'HEAD'),
        'working_tree_dirty': bool(git_value('status', '--porcelain')),
        'gui': args.gui, 'runs': [],
    }
    rows = []
    records = []
    for name in names:
        print(f'Running {name}', flush=True)
        record = run_case(name, config['cases'][name], route_template,
                          scenario_template, output, args.timeout_wall,
                          args.gui, config['acceptance'],
                          float(config['crossing_clear_y_m']),
                          float(config.get('lane_clear_margin_m', 1.0)))
        records.append(record)
        summary['runs'].append({
            'case': name, 'passed': record['passed'],
            'record_file': f'{name}/record.json',
            'error': record.get('error'),
        })
        yield_result = record.get('yield_result') or {}
        route_result = record.get('route_result') or {}
        safety = record.get('safety_result') or {}
        rows.append({
            'case': name, 'pedestrian_present': config['cases'][name]['pedestrian_present'],
            'requested_speed_mps': config['cases'][name]['requested_speed_mps'],
            'yield_release': config['cases'][name].get('yield_release', 'full_crossing'),
            'pedestrian_direction': config['cases'][name].get(
                'pedestrian_direction', 'northbound'),
            'entry_actor_vy_mps': yield_result.get('entry_actor_vy_mps'),
            'stop_duration_s': yield_result.get('max_stop_duration_s'),
            'stop_while_active_s': yield_result.get(
                'max_stop_duration_while_active_s'),
            'entry_state': yield_result.get('entry_state'),
            'entry_models_fresh': yield_result.get('entry_models_fresh'),
            'entry_actor_y_m': yield_result.get('entry_actor_y_m'),
            'actor_clear_at_entry': yield_result.get('actor_clear_at_entry'),
            'minimum_active_front_gap_m': yield_result.get(
                'minimum_front_gap_while_active_m'),
            'rear_clearance_at_crossing_start_m': safety.get(
                'rear_clearance_at_crossing_start_m'),
            'collision': safety.get('collision', yield_result.get('collision')),
            'minimum_actor_center_distance_m': safety.get('min_distance'),
            'route_completed': route_result.get('goal_reached'),
            'max_route_corner_error_m': route_result.get('max_corner_error_m'),
            'median_real_time_factor': record.get('median_real_time_factor'),
            'passed': record['passed'],
        })
        stop = rows[-1]['stop_duration_s']
        stop_text = f'{stop:.2f} s' if isinstance(stop, (int, float)) else 'n/a'
        print(f'{name}: {"PASS" if record["passed"] else "FAIL"}; '
              f'stop={stop_text}; entry={rows[-1]["entry_state"]}; '
              f'contact={rows[-1]["collision"]}; '
              f'route_completed={rows[-1]["route_completed"]}', flush=True)
        if record.get('interrupted'):
            break
    summary['finished_utc'] = utc_now()
    summary['all_passed'] = len(summary['runs']) == len(names) and all(
        item['passed'] for item in summary['runs'])
    (output / 'summary.json').write_text(
        json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    with (output / 'runs.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    if args.save:
        ids = save_runs(args.db_file.resolve(), summary, output, records, rows)
        print(f'Saved {len(ids)} run(s) in {args.db_file.resolve()}; '
              f'IDs: {", ".join(map(str, ids))}', flush=True)
    if args.output_dir is not None:
        print(f'Detailed files: {output}', flush=True)
    elif not args.save:
        print('Temporary results removed after this run. Use --save to keep them.',
              flush=True)
    return 0 if summary['all_passed'] else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--output-dir', type=Path,
                        help='Optionally keep detailed files in this directory.')
    parser.add_argument('--case', action='append')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--timeout-wall', type=float, default=240.0)
    parser.add_argument('--save', action='store_true',
                        help='Save run records and evidence in the local SQLite database.')
    parser.add_argument('--db-file', type=Path, default=DEFAULT_DATABASE)
    database_actions = parser.add_mutually_exclusive_group()
    database_actions.add_argument('--list-saved', action='store_true')
    database_actions.add_argument('--clear-db', action='store_true')
    args = parser.parse_args()

    if args.list_saved or args.clear_db:
        if args.save or args.output_dir or args.case or args.gui:
            parser.error('database actions cannot be combined with a simulation run')
        database = args.db_file.resolve()
        if args.clear_db:
            count = clear_runs(database)
            print(f'Deleted {count} saved run(s) from {database}')
        else:
            saved = list_runs(database)
            if not saved:
                print(f'No saved runs in {database}')
            for item in saved:
                stop = item['stop_duration_s']
                stop_text = f'{stop:.2f} s' if stop is not None else 'n/a'
                print(f'#{item["id"]} {item["saved_utc"]} '
                      f'{item["case_name"]} '
                      f'{"PASS" if item["passed"] else "FAIL"} '
                      f'stop={stop_text} contact={item["collision"]} '
                      f'route_completed={item["route_completed"]}')
        return 0

    if args.output_dir is None:
        with tempfile.TemporaryDirectory(prefix='safe_drive_unsignalized_') as temporary:
            return run_validation(args, parser, Path(temporary))

    requested = args.output_dir.resolve()
    if requested.exists() and not requested.is_dir():
        parser.error(f'output path is not a directory: {requested}')
    if requested.exists():
        output = Path(tempfile.mkdtemp(prefix='run_', dir=requested))
    else:
        requested.mkdir(parents=True)
        output = requested
    return run_validation(args, parser, output)


if __name__ == '__main__':
    raise SystemExit(main())
