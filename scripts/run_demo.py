#!/usr/bin/env python3
"""Launch one presentation scene with the Gazebo GUI in a single command.

Run from a sourced ros2_ws shell:

    python3 scripts/run_demo.py --list
    python3 scripts/run_demo.py dilemma_collision

Scenes and their fixed parameters are in ``config/demo/scenes.yaml``. Results
go to ``data/demo/<scene>/`` (or ``--output-dir``). The launch keeps running
after the scene finishes so the view can be inspected; press Ctrl+C to stop,
or pass ``--exit-when-done`` to stop a few seconds after the result is saved.
"""

import argparse
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
SCENES = ROOT / 'config/demo/scenes.yaml'


def build_command(name: str, scene: dict, out: Path, gui: bool) -> list[str]:
    out.mkdir(parents=True, exist_ok=True)
    for file_name in scene.get('files', []):
        shutil.copy(SCENES.parent / name / file_name, out / file_name)
    for result in out.glob('*.json'):
        result.unlink()  # a stale result would end the scene immediately
    args = [f'gui:={str(gui).lower()}']
    for key, value in scene.get('args', {}).items():
        if isinstance(value, bool):
            value = str(value).lower()
        args.append(f'{key}:={str(value).format(out=out)}')
    return ['ros2', 'launch', 'safe_drive_bringup', scene['launch'], *args]


def main() -> int:
    scenes = yaml.safe_load(SCENES.read_text(encoding='utf-8'))
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('scene', nargs='?', choices=sorted(scenes))
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--exit-when-done', action='store_true')
    parser.add_argument('--timeout-wall', type=float, default=300.0)
    options = parser.parse_args()
    if options.list or not options.scene:
        for name, scene in scenes.items():
            print(f'{name:20s} {scene["title"]}')
        return 0
    scene = scenes[options.scene]
    out = (options.output_dir or ROOT / 'data/demo' / options.scene).resolve()
    command = build_command(options.scene, scene, out, not options.headless)
    print(scene['title'], flush=True)
    process = subprocess.Popen(command, start_new_session=True)
    done = out / scene['done']
    start = time.monotonic()
    try:
        while process.poll() is None:
            if done.is_file() and options.exit_when_done:
                time.sleep(4.0)
                break
            if time.monotonic() - start > options.timeout_wall and options.exit_when_done:
                print('timed out before the scene result was saved', file=sys.stderr)
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                import os
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
    if done.is_file():
        print(f'result: {done}')
        return 0
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
