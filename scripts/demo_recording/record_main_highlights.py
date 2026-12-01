#!/usr/bin/env python3
"""Record 6 representative runs from the main experiments with live telemetry HUD.

Run from a desktop shell with ROS 2 + ros2_ws sourced (DISPLAY=:0):

    cd /home/suyeon/workspace/SAFE_DRIVE
    source /opt/ros/humble/setup.bash
    source ros2_ws/install/setup.bash
    python3 scripts/demo_recording/record_main_highlights.py

Pass specific IDs (e.g. ``dilemma_impact_fast occluded_near``) to record a subset.
Outputs are saved under ``data/recordings/main_highlights/<exp_id>/<method>_<seed>_<run>/clip.mp4``
and are automatically picked up by the SAFE-Drive web dashboard.
"""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
EXP_ROOT = ROOT / 'data' / 'experiments'
OUT_ROOT = ROOT / 'data' / 'recordings' / 'main_highlights'

HIGHLIGHTS = [
    (
        'dilemma_impact_fast',
        'main_dilemma',
        'adaptive/seed_11/run_036',
        '황색신호 딜레마 · 정면 주행 충돌 (3.59 m/s, 정지선 3.6 m 앞 전환)',
    ),
    (
        'dilemma_red_violation',
        'main_dilemma',
        'adaptive/seed_23/run_023',
        '황색신호 딜레마 · 적색신호 진입 정면 충돌 (4.03 m/s, 황색 1.19초)',
    ),
    (
        'dilemma_safe_stop',
        'main_dilemma',
        'random/seed_11/run_002',
        '황색신호 딜레마 · 정지선 앞 안전 정지 (3.15 m/s, 최소 거리 6.59 m)',
    ),
    (
        'occluded_stopped_contact',
        'main_occluded',
        'adaptive/seed_37/run_023',
        '시야 가림 보행자 · 급정지 후 접촉 (3.03 m/s, 밴 간격 0.19 m)',
    ),
    (
        'occluded_near_miss',
        'main_occluded',
        'random/seed_23/run_040',
        '시야 가림 보행자 · 비충돌 근접 위험 (2.41 m/s, 최소 거리 2.44 m)',
    ),
    (
        'occluded_safe_yield',
        'main_occluded',
        'random/seed_11/run_038',
        '시야 가림 보행자 · 저속 안전 통과 (1.49 m/s, 최소 거리 7.31 m)',
    ),
]


def main() -> int:
    only = set(sys.argv[1:])
    for clip_id, exp_id, run_rel, title in HIGHLIGHTS:
        if only and clip_id not in only:
            continue
        src = EXP_ROOT / exp_id / run_rel
        record_path = src / 'record.json'
        if not record_path.is_file():
            print(f'[skip] missing record.json: {record_path}', file=sys.stderr)
            continue
        slug = run_rel.replace('/', '_')
        out = OUT_ROOT / exp_id / slug
        out.mkdir(parents=True, exist_ok=True)
        command = json.loads(record_path.read_text(encoding='utf-8'))['command']
        launch_file, args = command[3], command[4:]
        new_args = []
        src_prefix = str(src) + '/'
        for arg in args:
            key, _, value = arg.partition(':=')
            if key == 'gui':
                value = 'true'
            elif value.startswith(src_prefix):
                base = os.path.basename(value)
                if base.endswith('.yaml'):
                    shutil.copy(value, out / base)
                value = str(out / base)
            new_args.append(f'{key}:={value}')
        if os.environ.get('REC_STOP_ON_CONTACT', '1') == '1':
            new_args.append('stop_on_contact:=true')
        done = out / 'safety.json'
        print(f'=== Recording {clip_id} ({exp_id}/{run_rel}) ===', flush=True)
        env = dict(
            os.environ,
            REC_TAIL=os.environ.get('REC_TAIL', '4'),
            REC_PAUSE=os.environ.get('REC_PAUSE', '0'),
            REC_TELEMETRY='1',
        )
        subprocess.run(
            [sys.executable, str(HERE / 'record.py'), str(out), title, launch_file, '150', str(done), *new_args],
            env=env,
            check=True,
        )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
