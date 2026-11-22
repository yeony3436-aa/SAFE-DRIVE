#!/usr/bin/env python3
"""Replay stored experiment runs headless and record ego speed at first contact.

Stored runs record whether the ego touched the pedestrian, not how fast the
ego was moving at that moment. This script re-runs each run's recorded launch
command unchanged (except output paths and ``gui:=false``) and keeps the new
safety monitor field ``ego_speed_at_first_contact_mps``. Run from a sourced
ros2_ws shell:

    python3 scripts/replay_contact_speed.py --output-dir <dir> RUN_DIR [RUN_DIR ...]

Each RUN_DIR holds a ``record.json`` written by run_risk_search.py. Results go
to ``<output-dir>/contact_speed.json``. The replay uses the current world and
code, so it is a re-measurement, not a copy of the stored outcome.
"""

import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

SAFETY_KEYS = ('safety_result_file', 'pedestrian_safety_file')


def replay(run_dir: Path, out: Path, timeout: float) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    command = json.loads((run_dir / 'record.json').read_text())['command']
    args, safety = [], None
    for arg in command[4:]:
        key, _, value = arg.partition(':=')
        if key == 'gui':
            value = 'false'
        elif value.startswith(str(run_dir) + '/'):
            target = out / Path(value).name
            if value.endswith('.yaml'):
                shutil.copy(value, target)
            else:
                target.unlink(missing_ok=True)
            value = str(target)
            if key in SAFETY_KEYS:
                safety = target
        args.append(f'{key}:={value}')
    if safety is None:
        raise ValueError(f'{run_dir}: no safety result path in the command')
    start = time.monotonic()
    with (out / 'launch.log').open('w') as log:
        process = subprocess.Popen(command[:4] + args, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            while not safety.is_file():
                if process.poll() is not None or time.monotonic() - start > timeout:
                    break
                time.sleep(1.0)
            time.sleep(2.0)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
    stored = json.loads((run_dir / 'safety.json').read_text()) \
        if (run_dir / 'safety.json').is_file() else {}
    result = json.loads(safety.read_text()) if safety.is_file() else None
    return {
        'run_dir': str(run_dir),
        'stored_collision': stored.get('collision'),
        'stored_min_distance_m': stored.get('min_distance'),
        'replay_valid': result is not None,
        'replay_collision': None if result is None else result.get('collision'),
        'replay_min_distance_m': None if result is None else result.get('min_distance'),
        'ego_speed_at_first_contact_mps':
            None if result is None else result.get('ego_speed_at_first_contact_mps'),
        'elapsed_wall_s': round(time.monotonic() - start, 1),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--timeout-wall', type=float, default=150.0)
    parser.add_argument('run_dirs', type=Path, nargs='+')
    options = parser.parse_args()
    # Launch files resolve relative config paths against their package share
    # directory, so every rewritten path must be absolute.
    options.output_dir = options.output_dir.resolve()
    summary_path = options.output_dir / 'contact_speed.json'
    results = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    for run_dir in options.run_dirs:
        run_dir = run_dir.resolve()
        name = '_'.join(run_dir.parts[-4:])
        if results.get(name, {}).get('replay_valid'):
            continue  # resume
        results[name] = replay(run_dir, options.output_dir / name, options.timeout_wall)
        print(name, json.dumps(results[name]), flush=True)
        summary_path.write_text(json.dumps(results, indent=2) + '\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
