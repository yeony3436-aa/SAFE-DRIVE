#!/usr/bin/env python3
"""Run the eight central-signal regression cases and keep their monitor JSON.

These are the cases recorded in docs/validation/scene_freeze_20261117/signal.
Each case starts a fresh headless signal_intersection.launch.py, waits for the
listed monitor files, stops the launch by process group, and records whether
every written monitor reported ``passed``. Run from a sourced ros2_ws shell:

    python3 scripts/run_signal_cases.py --output-dir docs/validation/<folder>/signal
"""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

CASES = {
    'fixed_red_stop': (['fixed_state:=RED', 'route_config:=fast_straight.yaml',
                        'monitor_red_stop:=true'], ['red']),
    'fixed_green_straight_grid': (['fixed_state:=GREEN',
                                   'route_config:=fast_straight.yaml'], ['result']),
    'straight_track_speed': (['fixed_state:=GREEN', 'route_config:=straight_track.yaml',
                              'spawn_x:=-230.0', 'spawn_y:=-101.75'], ['result']),
    'pedestrian_red_stop': (['fixed_state:=RED', 'pedestrian:=true',
                             'route_config:=fast_straight.yaml', 'monitor_red_stop:=true'],
                            ['red', 'pedestrian']),
    'pedestrian_then_green': (['pedestrian:=true', 'route_config:=fast_straight.yaml'],
                              ['pedestrian', 'result']),
    'camera_red_stop': (['signal_source:=camera', 'fixed_state:=RED', 'spawn_x:=-25.0',
                         'monitor_red_stop:=true'], ['red']),
    'camera_green_right_loop': (['signal_source:=camera', 'fixed_state:=GREEN'], ['result']),
    'timed_default_right_loop': ([], ['result']),
}
FILES = {'result': 'route_result.json', 'red': 'red_result.json',
         'pedestrian': 'pedestrian_result.json', 'lane': 'lane_lines.json'}


def run(name: str, args: list[str], wait_for: list[str], out: Path, timeout: float) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    paths = {key: out / filename for key, filename in FILES.items()}
    for path in paths.values():
        path.unlink(missing_ok=True)
    command = ['ros2', 'launch', 'safe_drive_bringup', 'signal_intersection.launch.py',
               'gui:=false', *args, f'result_file:={paths["result"]}',
               f'red_result_file:={paths["red"]}',
               f'pedestrian_result_file:={paths["pedestrian"]}',
               f'lane_result_file:={paths["lane"]}']
    start = time.monotonic()
    with (out / 'launch.log').open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            while not all(paths[key].is_file() for key in wait_for):
                if process.poll() is not None or time.monotonic() - start > timeout:
                    break
                time.sleep(1.0)
            time.sleep(2.0)  # let the other monitors flush
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
    results = {key: json.loads(path.read_text()) for key, path in paths.items()
               if path.is_file()}
    missing = [key for key in wait_for if key not in results]
    failed = [key for key, value in results.items() if value.get('passed') is False]
    return {'args': args, 'waited_for': wait_for, 'missing': missing,
            'failed_monitors': failed, 'passed': not missing and not failed,
            'elapsed_wall_s': round(time.monotonic() - start, 1)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--case', action='append', choices=sorted(CASES))
    parser.add_argument('--timeout-wall', type=float, default=240.0)
    options = parser.parse_args()
    summary = {}
    for name in options.case or CASES:
        args, wait_for = CASES[name]
        summary[name] = run(name, args, wait_for, options.output_dir / name,
                            options.timeout_wall)
        print(name, 'PASS' if summary[name]['passed'] else 'FAIL',
              summary[name]['missing'], summary[name]['failed_monitors'], flush=True)
    (options.output_dir / 'signal_cases_summary.json').write_text(
        json.dumps(summary, indent=2) + '\n')
    return 0 if all(case['passed'] for case in summary.values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
