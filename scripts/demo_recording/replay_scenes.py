"""Re-run saved pilot runs with the Gazebo GUI and record each one."""
import json
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
EXP = os.path.join(ROOT, 'data', 'experiments')
OUT_ROOT = os.environ.get('REC_OUT', os.path.join(ROOT, 'data', 'recordings', 'work'))
SCENES = [
    ('occluded_collision', 'pilot_occluded_v2/grid/seed_11/run_057',
     '가려진 보행자 · 위험: 3.2 m/s, 밴 간격 1.1 m, 보행자 출발 15.5 m'),
    ('occluded_safe', 'pilot_occluded_v2/grid/seed_11/run_009',
     '가려진 보행자 · 안전: 1.3 m/s, 밴 간격 1.1 m, 보행자 출발 15.5 m'),
    ('dilemma_collision', 'pilot_dilemma/grid/seed_11/run_017',
     '노란불 딜레마 · 위험: 3.5 m/s, 노란불 정지선 3.4 m 앞'),
    ('dilemma_safe', 'pilot_dilemma/grid/seed_11/run_021',
     '노란불 딜레마 · 안전: 3.5 m/s, 노란불 정지선 8.1 m 앞'),
]
only = set(sys.argv[1:])
for name, run, title in SCENES:
    if only and name not in only:
        continue
    src = os.path.join(EXP, run)
    out = os.path.join(OUT_ROOT, name)
    os.makedirs(out, exist_ok=True)
    command = json.load(open(os.path.join(src, 'record.json')))['command']
    launch_file, args = command[3], command[4:]
    new_args = []
    for a in args:
        key, _, value = a.partition(':=')
        if key == 'gui':
            value = 'true'
        elif value.startswith(src + '/'):
            base = os.path.basename(value)
            if base.endswith('.yaml'):
                shutil.copy(value, os.path.join(out, base))
            value = os.path.join(out, base)
        new_args.append(f'{key}:={value}')
    # Demonstration: the ego stops and holds after pedestrian contact instead
    # of driving on (REC_STOP_ON_CONTACT=0 replays the stored behaviour).
    if os.environ.get('REC_STOP_ON_CONTACT', '1') == '1':
        new_args.append('stop_on_contact:=true')
    done = os.path.join(out, 'safety.json')
    print(name, launch_file, flush=True)
    subprocess.run([sys.executable, os.path.join(HERE, 'record.py'), out, title, launch_file,
                    '150', done, *new_args], env=dict(os.environ, REC_TAIL='4', REC_PAUSE='1'))
