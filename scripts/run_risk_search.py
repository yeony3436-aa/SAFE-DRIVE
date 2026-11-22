#!/usr/bin/env python3
"""Compare random and adaptive selection of risky conditions in Gazebo.

One configuration file fixes the scenario family, parameter bounds, fixed
settings, risk rule, budget, and seeds before any run. Each selected condition
starts a fresh Gazebo process through the validated launch path, and the
independent monitors' JSON decides the outcome. Results are written per run
and summarised as discovery curves of unique risky cells on a fixed
evaluation grid, so both methods are scored on the same cells.

Families:
  occluded_crossing  pedestrian behind a stopped van at the unsignalized
                     crossing; camera/LiDAR decision (``sensor_decision``)
  yellow_dilemma     the central signal turns yellow at a chosen distance;
                     the controller's dilemma rule decides; a pedestrian
                     starts on WALK after the all-red interval
"""

import argparse
import collections
import csv
import heapq
import itertools
import json
import math
from pathlib import Path
from typing import Optional
import os
import random
import signal
import statistics
import subprocess
import sys
import time

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_unsignalized_validation import ROOT, run_case  # noqa: E402

CROSSING_X_M = 27.0
CROSSWALK_HALF_WIDTH_M = 1.8
FAMILY_PARAMETERS = {
    'occluded_crossing': ('ego_speed_mps', 'trigger_distance_m', 'occluder_gap_m',
                          'pedestrian_speed_mps'),
    'yellow_dilemma': ('ego_speed_mps', 'yellow_trigger_distance_m', 'yellow_seconds',
                       'yellow_comfort_deceleration_mps2'),
}
METHODS = ('random', 'adaptive', 'grid')


def load_config(path: Path) -> dict:
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    validate(config)
    return config


def validate(config: dict) -> None:
    family = config.get('family')
    if family not in FAMILY_PARAMETERS:
        raise ValueError(f'family must be one of {sorted(FAMILY_PARAMETERS)}')
    allowed = FAMILY_PARAMETERS[family]
    bounds = config.get('parameters')
    if not isinstance(bounds, dict) or not bounds:
        raise ValueError('parameters must map names to [low, high]')
    for name, value in bounds.items():
        if name not in allowed:
            raise ValueError(f'unknown parameter {name}')
        if (not isinstance(value, list) or len(value) != 2
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in value)
                or not value[0] < value[1]):
            raise ValueError(f'{name} needs finite increasing bounds')
    fixed = config.get('fixed', {})
    for name in allowed:
        if name not in bounds and name not in fixed:
            raise ValueError(f'{name} must be varied or fixed')
    risk = config.get('risk', {})
    if not isinstance(risk.get('collision_is_risk'), bool):
        raise ValueError('risk.collision_is_risk must be true or false')
    threshold = risk.get('minimum_distance_below_m')
    if not isinstance(threshold, (int, float)) or threshold <= 0:
        raise ValueError('risk.minimum_distance_below_m must be positive')
    for key in ('budget_per_method', 'cells_per_dimension', 'adaptive_max_depth'):
        value = config.get(key)
        if isinstance(value, bool) or not isinstance(value, int) or value < 1:
            raise ValueError(f'{key} must be a positive integer')
    seeds = config.get('seeds')
    if (not isinstance(seeds, list) or not seeds or len(set(seeds)) != len(seeds)
            or not all(isinstance(s, int) and not isinstance(s, bool) for s in seeds)):
        raise ValueError('seeds must be distinct integers')


def names(config: dict) -> list[str]:
    return list(config['parameters'])


def center(bounds: dict) -> dict:
    return {key: (low + high) / 2 for key, (low, high) in bounds.items()}


def sample_random(bounds: dict, rng: random.Random) -> dict:
    return {key: rng.uniform(low, high) for key, (low, high) in bounds.items()}


def split(bounds: dict) -> list[dict]:
    """Halve every dimension: 2**N children in a stable order."""
    children = [{}]
    for key, (low, high) in bounds.items():
        mid = (low + high) / 2
        children = [{**child, key: interval} for child in children
                    for interval in ((low, mid), (mid, high))]
    return children


def risk_score(record: dict, risk: dict) -> float:
    """Collision 2 plus a clearance shortfall in [0, 1]; -1 when invalid."""
    if not record['measurement_valid']:
        return -1.0
    threshold = risk['minimum_distance_below_m']
    distance = record['minimum_distance_m']
    shortfall = (0.0 if distance is None
                 else max(0.0, threshold - distance) / threshold)
    return ((2.0 if record['collision'] else 0.0) + shortfall
            + (1.0 if record.get('red_light_violation') else 0.0))


class AdaptiveGrid:
    """Evaluate a cell centre, then refine children of riskier cells first."""

    def __init__(self, bounds: dict, max_depth: int):
        self.bounds = {key: tuple(value) for key, value in bounds.items()}
        self.max_depth = max_depth
        self.pending: list = []
        self.serial = 0
        self.started = False
        self.last_cell = (self.bounds, 0)

    def next(self, rng: random.Random) -> dict:
        if not self.started:
            self.started = True
            return center(self.bounds)
        if not self.pending:
            # Every allowed cell is evaluated; spend the rest uniformly.
            self.last_cell = (self.bounds, self.max_depth)
            return sample_random(self.bounds, rng)
        _, _, bounds, depth = heapq.heappop(self.pending)
        self.last_cell = (bounds, depth)
        return center(bounds)

    def observe(self, score: float) -> None:
        bounds, depth = self.last_cell
        if depth >= self.max_depth:
            return
        for child in split(bounds):
            self.serial += 1
            heapq.heappush(self.pending, (-score, self.serial, child, depth + 1))


def grid_points(config: dict) -> list[dict]:
    """Cell centres of the evaluation grid, for a reference risk map."""
    cells = config['cells_per_dimension']
    axes = []
    for key, (low, high) in config['parameters'].items():
        step = (high - low) / cells
        axes.append([(key, low + (index + 0.5) * step) for index in range(cells)])
    return [dict(point) for point in itertools.product(*axes)]


def cell_of(point: dict, config: dict) -> tuple:
    cells = config['cells_per_dimension']
    index = []
    for key, (low, high) in config['parameters'].items():
        fraction = (point[key] - low) / (high - low)
        index.append(min(cells - 1, max(0, int(fraction * cells))))
    return tuple(index)


def case_for(point: dict, config: dict, run_seed: int) -> tuple[dict, tuple]:
    """Map a parameter point to an unsignalized case and extra launch args."""
    values = {**config.get('fixed', {}), **point}
    length = float(config.get('occluder_length_m', 4.8))
    gap = float(values['occluder_gap_m'])
    case = {
        'pedestrian_present': True, 'sensor_decision': True, 'seed': run_seed,
        'requested_speed_mps': float(values['ego_speed_mps']),
        'trigger_distance_m': float(values['trigger_distance_m']),
        'pedestrian_speed_mps': float(values['pedestrian_speed_mps']),
        'yield_release': config.get('yield_release', 'full_crossing'),
        'pedestrian_direction': 'southbound',
        # The van's rear edge stands ``gap`` metres before the crosswalk.
        'occluder': {'offset_x': -(CROSSWALK_HALF_WIDTH_M + gap + length / 2),
                     'center_y': 1.75, 'length': length},
    }
    degradation = config.get('sensor_degradation', {})
    extra = (
        f'lidar_noise_stddev:={float(degradation.get("lidar_noise_stddev", 0.0))}',
        f'scan_drop_probability:={float(degradation.get("scan_drop_probability", 0.0))}',
        f'degradation_seed:={run_seed}', f'seed:={run_seed}',
    )
    return case, extra


def summarize_run(record: dict, risk: dict) -> dict:
    safety = record.get('safety_result') or {}
    dilemma = record.get('dilemma_result')
    valid = (not record.get('error') and 'min_distance' in safety
             and (dilemma is None or dilemma.get('outcome') not in (None, 'NO_YELLOW')))
    result = {
        'measurement_valid': valid,
        'collision': bool(safety.get('collision')) if valid else None,
        'minimum_distance_m': safety.get('min_distance') if valid else None,
        'minimum_ttc_s': safety.get('min_ttc') if valid else None,
        'ego_speed_at_first_contact_mps':
            safety.get('ego_speed_at_first_contact_mps') if valid else None,
        'error': record.get('error'),
        'attempts': record.get('attempts', 1),
        'median_real_time_factor': record.get('median_real_time_factor'),
        'elapsed_wall_seconds': record.get('elapsed_wall_seconds'),
    }
    if dilemma is not None:
        result.update({
            'dilemma_outcome': dilemma.get('outcome'),
            'red_light_violation': dilemma.get('red_light_violation'),
            'yellow_onset_front_distance_m': dilemma.get('yellow_onset_front_distance_m'),
            'yellow_onset_speed_mps': dilemma.get('yellow_onset_speed_mps'),
            'max_deceleration_after_yellow_mps2': dilemma.get(
                'max_deceleration_after_yellow_mps2'),
        })
    result['contact_type'] = contact_type(result, risk)
    if valid:
        distance = result['minimum_distance_m']
        risky = ((risk['collision_is_risk'] and result['collision'])
                 or (distance is not None and distance < risk['minimum_distance_below_m'])
                 or (risk.get('red_light_violation_is_risk', False)
                     and bool(result.get('red_light_violation'))))
        result['risk_classification'] = 'risky' if risky else 'safe'
    else:
        result['risk_classification'] = 'invalid'
    return result


def contact_type(result: dict, risk: dict) -> Optional[str]:
    """Post-hoc descriptor of a collision; it never changes the risk label.

    ``impact`` means the ego was moving at or above ``impact_speed_min_mps``
    (default 1.0 m/s) at first contact; ``stopped_contact`` means a slower
    ego, typically one that had already stopped while a non-reactive
    pedestrian walked into it. None without a collision or a recorded speed.
    """
    speed = result.get('ego_speed_at_first_contact_mps')
    if not result.get('collision') or speed is None:
        return None
    threshold = float(risk.get('impact_speed_min_mps', 1.0))
    return 'impact' if speed >= threshold else 'stopped_contact'


def crashed(record: dict) -> bool:
    """True when the simulator failed to produce a result, not a scene outcome."""
    if record.get('interrupted'):
        return False
    return bool(record.get('error')) or not record.get('safety_result')


def run_dilemma_case(name: str, point: dict, config: dict, run_seed: int,
                     group: Path, timeout_wall: float) -> dict:
    """One fresh signal-scene run with a distance-triggered yellow."""
    import rclpy
    from gazebo_msgs.msg import PerformanceMetrics

    values = {**config.get('fixed', {}), **point}
    run_dir = group / name
    run_dir.mkdir()
    route = yaml.safe_load((ROOT / config['route_template']).read_text(encoding='utf-8'))
    parameters = route['waypoint_follower']['ros__parameters']
    parameters['target_speed'] = parameters['max_linear_speed'] = float(values['ego_speed_mps'])
    route_path = run_dir / 'route.yaml'
    route_path.write_text(yaml.safe_dump(route, sort_keys=False), encoding='utf-8')
    files = {key: run_dir / f'{key}.json' for key in ('dilemma', 'safety', 'crossing')}
    command = [
        'ros2', 'launch', 'safe_drive_bringup', 'signal_intersection.launch.py', 'gui:=false',
        f'route_config:={route_path}', f'spawn_x:={config.get("spawn_x", -38.0)}',
        'yellow_policy:=dilemma',
        f'yellow_trigger_distance:={float(values["yellow_trigger_distance_m"])}',
        f'yellow_seconds:={float(values["yellow_seconds"])}',
        f'yellow_comfort_deceleration:={float(values["yellow_comfort_deceleration_mps2"])}',
        f'all_red_seconds:={float(config.get("all_red_seconds", 1.0))}',
        f'pedestrian:={str(config.get("pedestrian", True)).lower()}',
        f'dilemma_result_file:={files["dilemma"]}',
        f'pedestrian_safety_file:={files["safety"]}',
        f'pedestrian_result_file:={files["crossing"]}',
        f'seed:={run_seed}',
    ]
    record = {'case': name, 'parameters': values, 'run_seed': run_seed, 'command': command}
    factors: list[float] = []
    rclpy.init()
    node = rclpy.create_node('safe_drive_risk_performance_recorder')
    node.create_subscription(PerformanceMetrics, '/performance_metrics',
                             lambda m: factors.append(m.real_time_factor)
                             if math.isfinite(m.real_time_factor) else None, 10)
    environment = os.environ.copy()
    environment['ROS_LOG_DIR'] = str(run_dir / 'ros_logs')
    start = time.monotonic()
    with (run_dir / 'launch.log').open('w', encoding='utf-8') as log:
        process = subprocess.Popen(command, cwd=ROOT / 'ros2_ws', stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True,
                                   env=environment)
        try:
            while not all(files[k].is_file() for k in ('dilemma', 'safety')):
                if process.poll() is not None:
                    record['error'] = f'launch exited before results: {process.returncode}'
                    break
                if time.monotonic() - start > timeout_wall:
                    record['error'] = f'wall timeout after {timeout_wall:g} s'
                    break
                rclpy.spin_once(node, timeout_sec=0.5)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=8)
            node.destroy_node()
            rclpy.shutdown()
    for key, path in files.items():
        if path.is_file():
            record[f'{key}_result'] = json.loads(path.read_text(encoding='utf-8'))
    record['median_real_time_factor'] = statistics.median(factors) if factors else None
    record['elapsed_wall_seconds'] = round(time.monotonic() - start, 3)
    (run_dir / 'record.json').write_text(json.dumps(record, indent=2) + '\n',
                                         encoding='utf-8')
    return record


def execute_run(name: str, point: dict, config: dict, run_seed: int, group: Path,
                timeout_wall: float, route_template: Optional[dict],
                scenario_template: Optional[dict]) -> dict:
    """Run one point once in a fresh Gazebo process."""
    if config['family'] == 'yellow_dilemma':
        return run_dilemma_case(name, point, config, run_seed, group, timeout_wall)
    case, extra = case_for(point, config, run_seed)
    route = json.loads(json.dumps(route_template))
    route['waypoint_follower']['ros__parameters'].update(config.get('route_overrides', {}))
    return run_case(name, case, route, scenario_template, group,
                    timeout_wall, False, {'minimum_stop_seconds': 0.0,
                                          'minimum_front_gap_while_active_m': 0.0},
                    4.5, extra_launch_args=extra, required_keys=('safety',),
                    grace_seconds=8.0)


def run_method(method: str, seed: int, config: dict, templates: tuple,
               output: Path, timeout_wall: float, crash_retries: int = 1) -> list[dict]:
    route_template, scenario_template = templates
    rng = random.Random(seed)
    bounds = config['parameters']
    adaptive = AdaptiveGrid(bounds, config['adaptive_max_depth'])
    points = grid_points(config) if method == 'grid' else None
    budget = len(points) if method == 'grid' else config['budget_per_method']
    group = output / method / f'seed_{seed}'
    group.mkdir(parents=True, exist_ok=True)
    rows = []
    for index in range(budget):
        if method == 'grid':
            point = points[index]
        elif method == 'random':
            point = sample_random(bounds, rng)
        else:
            point = adaptive.next(rng)
        run_seed = seed * 1000 + index
        name = f'run_{index:03d}'
        record_path = group / name / 'record.json'
        if record_path.is_file():  # resume an interrupted batch
            record = json.loads(record_path.read_text(encoding='utf-8'))
        else:
            attempt = 1
            while True:
                record = execute_run(name, point, config, run_seed, group,
                                     timeout_wall, route_template, scenario_template)
                if not crashed(record) or attempt > crash_retries:
                    break
                # Keep the failed attempt for inspection and rerun the same
                # point and seed; a retry does not consume the budget.
                (group / name).rename(group / f'{name}_failed_attempt{attempt}')
                print(f'{method} seed={seed} #{index}: retry after '
                      f'{record.get("error") or "missing safety result"}', flush=True)
                attempt += 1
            record['attempts'] = attempt
            record_path.write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')
        outcome = summarize_run(record, config['risk'])
        if method == 'adaptive':
            adaptive.observe(risk_score(outcome, config['risk']))
        row = {'method': method, 'seed': seed, 'index': index, 'run_seed': run_seed,
               **{f'param_{key}': value for key, value in point.items()},
               'cell': '-'.join(map(str, cell_of(point, config))), **outcome}
        rows.append(row)
        print(f'{method} seed={seed} #{index}: {outcome["risk_classification"]} '
              f'min_d={outcome["minimum_distance_m"]} {point}', flush=True)
    return rows


def discovery(rows: list[dict]) -> list[int]:
    """Cumulative count of distinct risky evaluation cells after each run."""
    seen, curve = set(), []
    for row in rows:
        if row['risk_classification'] == 'risky':
            seen.add(row['cell'])
        curve.append(len(seen))
    return curve


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--methods', nargs='+', choices=METHODS,
                        default=['random', 'adaptive'])
    parser.add_argument('--seeds', nargs='+', type=int)
    parser.add_argument('--timeout-wall', type=float, default=150.0)
    parser.add_argument('--crash-retries', type=int, default=1,
                        help='Rerun a point with the same seed when Gazebo produced '
                             'no result (default 1; 0 restores the old behaviour)')
    args = parser.parse_args()
    config = load_config(args.config)
    # Launch files resolve relative route paths against their package, so
    # every generated file must be referenced by an absolute path.
    args.output_dir = args.output_dir.resolve()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    (args.output_dir / 'config.yaml').write_text(
        yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
    templates = tuple(yaml.safe_load((ROOT / config[key]).read_text(encoding='utf-8'))
                      if key in config else None
                      for key in ('route_template', 'scenario_template'))
    seeds = args.seeds or config['seeds']
    all_rows, curves = [], {}
    for method in args.methods:
        for seed in (seeds if method != 'grid' else seeds[:1]):
            rows = run_method(method, seed, config, templates, args.output_dir,
                              args.timeout_wall, args.crash_retries)
            all_rows += rows
            curves[f'{method}/seed_{seed}'] = discovery(rows)
    fields = sorted({key for row in all_rows for key in row})
    with (args.output_dir / 'runs.csv').open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(all_rows)
    summary = {
        'config': str(args.config), 'methods': args.methods, 'seeds': seeds,
        'discovery_curves': curves,
        'final_unique_risky_cells': {key: curve[-1] if curve else 0
                                     for key, curve in curves.items()},
        'invalid_runs': sum(row['risk_classification'] == 'invalid' for row in all_rows),
        'retried_runs': sum(row.get('attempts', 1) > 1 for row in all_rows),
        'collision_contact_types': dict(collections.Counter(
            row['contact_type'] for row in all_rows if row.get('contact_type'))),
        'note': 'Scene-specific simulation results; not real-world accident rates.',
    }
    (args.output_dir / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n',
                                                  encoding='utf-8')
    print(json.dumps(summary['final_unique_risky_cells'], indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
