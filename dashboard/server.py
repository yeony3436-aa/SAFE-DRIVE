#!/usr/bin/env python3
"""Local SAFE-Drive results dashboard server.

Serves the static workbench UI and a read-only JSON API over saved main
experiment folders (``summary.json``, ``runs.csv``, per-run ``record.json``,
``contact_audit.json``). It never computes safety or risk classifications:
all risk labels, distances, and outcomes come directly from stored monitor
outputs.

Extra local actions:
- Replay a stored experiment run in Gazebo GUI as a *new* execution.
- Launch a frozen presentation scene from ``config/demo/scenes.yaml``.
- Stop the currently active Gazebo process group.

Run from the repository root:  python3 dashboard/server.py
Then open http://127.0.0.1:8765
"""

import argparse
import csv
import hashlib
import json
import math
import mimetypes
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

import yaml

ROOT = Path(__file__).resolve().parents[1]
STATIC = Path(__file__).resolve().parent / 'static'
DEFAULT_ROOTS = [ROOT / 'data' / 'experiments', ROOT / 'docs' / 'validation']
DEMO_SCENES_PATH = ROOT / 'config' / 'demo' / 'scenes.yaml'
HIGHLIGHTS_ROOT = ROOT / 'data' / 'recordings' / 'main_highlights'
ROS_SETUP_BASH = Path('/opt/ros/humble/setup.bash')
WS_SETUP_BASH = ROOT / 'ros2_ws' / 'install' / 'setup.bash'
SIM_LOG_PATH = Path(tempfile.gettempdir()) / 'safe_drive_dashboard_sim.log'
ALLOWED_LAUNCH_FILES = {
    'unsignalized_right_turn.launch.py',
    'signal_intersection.launch.py',
    'full_course.launch.py',
}

DEMO_VIDEOS = {
    'full_course': ROOT / 'data' / 'recordings' / 'demo_20261118' / '01_full_course_x4.mp4',
    'dilemma_collision': ROOT / 'data' / 'recordings' / 'demo_20261118' / '04_dilemma_collision_v2.mp4',
    'dilemma_safe': ROOT / 'data' / 'recordings' / 'demo_20261118' / '05_dilemma_safe.mp4',
    'occluded_contact': ROOT / 'data' / 'recordings' / 'demo_20261118' / '02_occluded_contact_v2.mp4',
    'occluded_safe': ROOT / 'data' / 'recordings' / 'demo_20261118' / '03_occluded_safe.mp4',
    'occluded_reactive': ROOT / 'data' / 'recordings' / 'demo_20261122' / 'occluded_reactive' / 'clip.mp4',
}

# Canonical Korean metadata for main experiments
MAIN_EXPERIMENT_META = {
    'main_dilemma': {
        'title': '황색신호 딜레마 시나리오',
        'short_title': '황색신호 딜레마',
        'subtitle': '신호 교차로 · 동서 진입 구간',
        'family': 'yellow_dilemma',
        'order': 1,
        'description': (
            '차량이 정지선에 접근할 때 황색신호가 점등되는 딜레마 구간에서 '
            '자차 속도, 황색신호 시작 거리, 황색신호 지속 시간을 변화시키며 '
            '적색신호 진입 및 보행자 충돌 위험을 탐색한 본 실험입니다.'
        ),
    },
    'main_occluded': {
        'title': '시야 가림 보행자 시나리오',
        'short_title': '시야 가림 보행자',
        'subtitle': '비신호 횡단보도 · 카메라·LiDAR 판단',
        'family': 'occluded_crossing',
        'order': 2,
        'description': (
            '정차된 배달 밴 뒤에서 보행자가 진입하는 비신호 횡단보도에서 '
            '자차 속도, 보행자 출발 거리, 정차 차량 간격을 변화시키며 '
            '센서 기반 양보 제어의 위험 경계를 탐색한 본 실험입니다.'
        ),
    },
}

DEMO_META = {
    'full_course': {
        'category': '통합 주행',
        'badge': 'safe',
        'short_title': '통합 코스 주행',
        'summary': '직진, 격자 교차로 회전, 신호등 정지·출발, 횡단보도, 곡선 주행을 한 번에 시연합니다.',
        'expected': '전 구간 경로 추종 및 목적지 정상 정지',
    },
    'dilemma_collision': {
        'category': '위험 재현',
        'badge': 'risky',
        'short_title': '황색신호 딜레마 · 주행 충돌',
        'summary': '자차 속도 3.5 m/s, 정지선 3.4 m 앞 황색신호 전환 조건에서 통과 중 보행자와 충돌하는 위험 장면입니다.',
        'expected': '황색신호 통과 후 보행자 주행 충돌 (접촉 후 정지 적용)',
    },
    'dilemma_safe': {
        'category': '안전 대조',
        'badge': 'safe',
        'short_title': '황색신호 딜레마 · 안전 정지',
        'summary': '자차 속도 3.5 m/s, 정지선 8.1 m 앞 황색신호 전환 조건에서 정지선 앞에 여유 있게 멈추는 대조 장면입니다.',
        'expected': '정지선 앞 안전 정지 · 충돌 없음',
    },
    'occluded_contact': {
        'category': '위험 재현',
        'badge': 'near',
        'short_title': '시야 가림 보행자 · 정지 접촉',
        'summary': '자차 속도 3.2 m/s, 밴 간격 1.1 m 조건에서 차량이 급정지한 뒤 비반응형 보행자가 측면에 접촉하는 장면입니다.',
        'expected': '급정지 후 정지 차량 접촉 (< 0.1 m/s)',
    },
    'occluded_safe': {
        'category': '안전 대조',
        'badge': 'safe',
        'short_title': '시야 가림 보행자 · 안전 통과',
        'summary': '자차 속도 1.3 m/s, 밴 간격 1.1 m 조건에서 보행자를 조기에 인지하고 여유 있게 양보하는 안전 장면입니다.',
        'expected': '양보선 앞 정지 및 보행자 통과 후 안전 주행',
    },
    'occluded_reactive': {
        'category': '모델 개선',
        'badge': 'accent',
        'short_title': '시야 가림 · 반응형 보행자',
        'summary': '위험 조건과 동일한 환경에서 반응형 보행자가 정지한 차량을 피해 잠시 대기한 뒤 차량 뒤쪽으로 우회해 횡단합니다.',
        'expected': '접촉 없음 · 최소 표면 간격 약 0.56 m 확보',
    },
}


def diagnose_sim_log(log_text: str) -> str:
    lower = log_text.lower()
    if '11345' in log_text or 'gazebo_master_uri' in lower or 'address already in use' in lower:
        return '이전 Gazebo 서버가 기본 포트(11345)를 사용 중입니다. 기존 Gazebo 창을 닫고 다시 시도하세요.'
    if 'not found' in lower and 'safe_drive_bringup' in lower:
        return 'safe_drive_bringup 패키지를 찾지 못했습니다. ros2_ws 빌드를 확인하세요.'
    if 'cannot connect to x server' in lower or 'qt.qpa.xcb' in lower or 'display' in lower:
        return 'GUI 화면(DISPLAY)에 연결할 수 없습니다. 로컬 데스크톱 세션에서 대시보드를 실행하세요.'
    if 'ros2: command not found' in lower or 'no such file' in lower:
        return 'ROS 2 Humble 실행 환경을 찾지 못했습니다. /opt/ros/humble 설치를 확인하세요.'
    return '시뮬레이터가 시작 직후 종료되었습니다. Gazebo 포트 충돌이나 로컬 디스플레이 설정을 확인하세요.'


def wrap_ros2_command(command: list[str]) -> list[str]:
    """Ensure ROS 2 Humble and the local ros2_ws are sourced before running ros2 launch."""
    setup_parts = []
    if ROS_SETUP_BASH.is_file():
        setup_parts.append(f'source "{ROS_SETUP_BASH}"')
    if WS_SETUP_BASH.is_file():
        setup_parts.append(f'source "{WS_SETUP_BASH}"')
    if not setup_parts:
        return command
    script = ' && '.join(setup_parts) + ' && exec "$@"'
    return ['bash', '-c', script, '_', *command]


class ProcessManager:
    """Manages at most one Gazebo replay or demo process group at a time."""

    def __init__(self) -> None:
        self.process: subprocess.Popen | None = None
        self.log_handle = None
        self.label: str = ''
        self.kind: str = ''
        self.last_error: str = ''
        self.lock = threading.Lock()

    def start(self, command: list[str], cwd: Path, label: str, kind: str) -> None:
        with self.lock:
            self.stop_locked()
            self.last_error = ''
            self.log_handle = SIM_LOG_PATH.open('w+', encoding='utf-8')
            wrapped = wrap_ros2_command(command)
            print(f'[SAFE-Drive] 시뮬레이션 시작 ({kind}): {label}', flush=True)
            self.process = subprocess.Popen(
                wrapped,
                cwd=cwd,
                start_new_session=True,
                stdout=self.log_handle,
                stderr=subprocess.STDOUT,
            )
            self.label = label
            self.kind = kind
            # Wait briefly to catch immediate launch/environment failures.
            time.sleep(0.7)
            if self.process.poll() is not None:
                self._capture_error_locked()
                print(f'[SAFE-Drive] 시뮬레이션 시작 실패: {self.last_error}', flush=True)
                raise RuntimeError(self.last_error)

    def _capture_error_locked(self) -> None:
        log_text = ''
        try:
            if self.log_handle:
                self.log_handle.flush()
            if SIM_LOG_PATH.is_file():
                log_text = SIM_LOG_PATH.read_text(encoding='utf-8', errors='replace')
        except OSError:
            pass
        self.last_error = diagnose_sim_log(log_text)
        self._close_log_locked()
        self.process = None
        self.label = ''
        self.kind = ''

    def _close_log_locked(self) -> None:
        if self.log_handle:
            try:
                self.log_handle.close()
            except OSError:
                pass
            self.log_handle = None

    def stop(self) -> bool:
        with self.lock:
            was_running = self._running_locked()
            self.stop_locked()
            self.last_error = ''
            return was_running

    def stop_locked(self) -> None:
        if self.process and self.process.poll() is None:
            try:
                os.killpg(self.process.pid, signal.SIGINT)
                self.process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self.process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.process.wait()
            except ProcessLookupError:
                pass
        self._close_log_locked()
        self.process = None
        self.label = ''
        self.kind = ''

    def _running_locked(self) -> bool:
        if self.process and self.process.poll() is None:
            return True
        if self.process is not None:
            code = self.process.poll()
            if code and code != 0:
                self._capture_error_locked()
            else:
                self._close_log_locked()
                self.process = None
                self.label = ''
                self.kind = ''
        return False

    def status(self) -> dict:
        with self.lock:
            running = self._running_locked()
            return {
                'running': running,
                'label': self.label if running else '',
                'kind': self.kind if running else '',
                'error': '' if running else self.last_error,
            }


class LiveTelemetry:
    """Optional ROS 2 subscriber for live speed, line-of-sight TTC, and signal state."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.available = False
        self.speed_mps: float | None = None
        self.ttc_s: float | None = None
        self.signal_state: str = ''
        self.scenario_state: str = ''
        self.last_update: float = 0.0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def snapshot(self) -> dict:
        with self.lock:
            age = (time.monotonic() - self.last_update) if self.last_update else None
            fresh = age is not None and age < 3.0
            return {
                'available': self.available,
                'active': fresh,
                'speed_mps': self.speed_mps if fresh else None,
                'ttc_s': self.ttc_s if fresh else None,
                'signal_state': self.signal_state if fresh else '',
                'scenario_state': self.scenario_state if fresh else '',
            }

    def _run(self) -> None:
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from nav_msgs.msg import Odometry
            from std_msgs.msg import Float64, String
        except Exception:
            return

        try:
            rclpy.init(args=None)
            node = Node('safe_drive_dashboard_telemetry')
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            with self.lock:
                self.available = True

            def on_odom(msg: Odometry) -> None:
                vx = msg.twist.twist.linear.x
                vy = msg.twist.twist.linear.y
                with self.lock:
                    self.speed_mps = math.hypot(vx, vy)
                    self.last_update = time.monotonic()

            def on_ttc(msg: Float64) -> None:
                val = float(msg.data)
                with self.lock:
                    self.ttc_s = val if math.isfinite(val) else None
                    self.last_update = time.monotonic()

            def on_sig(msg: String) -> None:
                with self.lock:
                    self.signal_state = msg.data
                    self.last_update = time.monotonic()

            def on_state(msg: String) -> None:
                with self.lock:
                    self.scenario_state = msg.data
                    self.last_update = time.monotonic()

            node.create_subscription(Odometry, '/safe_drive/ego/odom', on_odom, 10)
            node.create_subscription(Float64, '/safe_drive/safety/ttc', on_ttc, 10)
            node.create_subscription(String, '/safe_drive/vehicle_signal/state', on_sig, latched)
            node.create_subscription(String, '/safe_drive/scenario/state', on_state, latched)

            while not self._stop.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)

            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            return


def discover_recorded_runs(exp_id: str) -> dict[str, str]:
    """Find per-run highlight MP4 clips under data/recordings/main_highlights/<exp_id>/."""
    base = HIGHLIGHTS_ROOT / exp_id
    if not base.is_dir():
        return {}
    mapping: dict[str, str] = {}
    for clip in sorted(base.glob('*/clip.mp4')):
        parts = clip.parent.name.split('_')
        # Expected slug: <method>_seed_<N>_run_<NNN>
        if len(parts) == 5 and parts[1] == 'seed' and parts[3] == 'run':
            method, seed, run = parts[0], f'seed_{parts[2]}', f'run_{parts[4]}'
            key = f'{method}/{seed}/{run}'
            mapping[key] = f'/api/run_video/{exp_id}/{method}/{seed}/{run}'
    return mapping


def experiment_dirs(roots: list[Path], include_pilots: bool = False) -> dict[str, Path]:
    """Return experiment folders with discovery curves.

    By default only main experiments (``main_*``) are exposed so pilot or
    temporary test runs do not clutter the presentation dashboard.
    """
    found: dict[str, Path] = {}
    for root in roots:
        if not root.is_dir():
            continue
        for summary in sorted(root.glob('**/summary.json')):
            folder_name = summary.parent.name
            if not include_pilots and not folder_name.startswith('main_'):
                continue
            try:
                data = json.loads(summary.read_text(encoding='utf-8'))
            except (OSError, json.JSONDecodeError):
                continue
            has_runs = any(
                (summary.parent / m).is_dir() for m in ('random', 'adaptive', 'grid')
            )
            if 'discovery_curves' in data and has_runs:
                key = f'{root.name}/{summary.parent.relative_to(root)}'
                found[key] = summary.parent
    return dict(
        sorted(
            found.items(),
            key=lambda item: (
                MAIN_EXPERIMENT_META.get(item[1].name, {}).get('order', 99),
                item[0],
            ),
        )
    )


def read_runs(folder: Path) -> list[dict]:
    path = folder / 'runs.csv'
    if not path.is_file():
        return []
    with path.open(encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def load_experiment_payload(name: str, folder: Path) -> dict:
    summary = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
    config_path = folder / 'config.yaml'
    config_text = config_path.read_text(encoding='utf-8') if config_path.is_file() else ''
    config_data = yaml.safe_load(config_text) if config_text else {}
    config_sha256 = (
        hashlib.sha256(config_path.read_bytes()).hexdigest()
        if config_path.is_file()
        else ''
    )
    audit_path = folder / 'contact_audit.json'
    contact_audit = (
        json.loads(audit_path.read_text(encoding='utf-8'))
        if audit_path.is_file()
        else None
    )
    meta = MAIN_EXPERIMENT_META.get(
        folder.name,
        {
            'title': folder.name,
            'short_title': folder.name,
            'subtitle': '저장된 실험',
            'family': config_data.get('family', ''),
            'description': '',
        },
    )
    return {
        'name': name,
        'id': folder.name,
        'meta': meta,
        'summary': summary,
        'runs': read_runs(folder),
        'config': config_data,
        'config_sha256': config_sha256,
        'contact_audit': contact_audit,
        'recorded_runs': discover_recorded_runs(folder.name),
    }


def replay_command(record: dict) -> list[str]:
    command = list(record.get('command') or [])
    if (
        len(command) < 4
        or command[:3] != ['ros2', 'launch', 'safe_drive_bringup']
        or command[3] not in ALLOWED_LAUNCH_FILES
    ):
        raise ValueError('저장된 실행 명령이 허용된 SAFE-Drive 런치 파일이 아닙니다.')
    command = [arg for arg in command if not arg.startswith('gui:=')]
    command.insert(4, 'gui:=true')
    return [
        arg
        for arg in command
        if not arg.split(':=')[0].endswith(('_result_file', '_file'))
        or arg.split(':=')[0] in ('route_file', 'scenario_config')
    ]


def load_demos() -> list[dict]:
    if not DEMO_SCENES_PATH.is_file():
        return []
    scenes = yaml.safe_load(DEMO_SCENES_PATH.read_text(encoding='utf-8')) or {}
    items = []
    for scene_id, scene in scenes.items():
        meta = DEMO_META.get(scene_id, {})
        video_path = DEMO_VIDEOS.get(scene_id)
        has_video = bool(video_path and video_path.is_file())
        items.append({
            'id': scene_id,
            'title': meta.get('short_title', scene.get('title', scene_id)),
            'raw_title': scene.get('title', scene_id),
            'category': meta.get('category', '시연'),
            'badge': meta.get('badge', 'accent'),
            'summary': meta.get('summary', scene.get('title', '')),
            'expected': meta.get('expected', ''),
            'launch': scene.get('launch', ''),
            'video_url': f'/api/video/{scene_id}' if has_video else '',
        })
    return items


def build_demo_command(scene_id: str) -> tuple[list[str], str]:
    scenes = yaml.safe_load(DEMO_SCENES_PATH.read_text(encoding='utf-8')) or {}
    if scene_id not in scenes:
        raise KeyError(scene_id)
    scene = scenes[scene_id]
    launch_file = scene.get('launch', '')
    if launch_file not in ALLOWED_LAUNCH_FILES:
        raise ValueError('허용되지 않은 시연 런치 파일입니다.')
    out = (ROOT / 'data' / 'demo' / scene_id).resolve()
    out.mkdir(parents=True, exist_ok=True)
    for file_name in scene.get('files', []):
        shutil.copy(DEMO_SCENES_PATH.parent / scene_id / file_name, out / file_name)
    for result in out.glob('*.json'):
        result.unlink()
    args = ['gui:=true']
    for key, value in (scene.get('args') or {}).items():
        if isinstance(value, bool):
            value = str(value).lower()
        args.append(f'{key}:={str(value).format(out=out)}')
    label = DEMO_META.get(scene_id, {}).get('short_title', scene.get('title', scene_id))
    return ['ros2', 'launch', 'safe_drive_bringup', launch_file, *args], label


def make_handler(
    roots: list[Path],
    processes: ProcessManager,
    telemetry: LiveTelemetry,
    include_pilots: bool,
):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args) -> None:
            return

        def send_json(self, value, status: int = 200) -> None:
            body = json.dumps(value, ensure_ascii=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def send_bytes(self, body: bytes, content_type: str, filename: str | None = None) -> None:
            self.send_response(200)
            self.send_header('Content-Type', content_type)
            if filename:
                self.send_header('Content-Disposition', f'attachment; filename="{filename}"')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def experiment(self, name: str) -> Path:
            folders = experiment_dirs(roots, include_pilots=include_pilots)
            if name not in folders:
                raise KeyError(name)
            return folders[name]

        def run_record(self, name: str, method: str, seed: str, run: str) -> tuple[dict, Path]:
            folder = self.experiment(name)
            for part in (method, seed, run):
                if '/' in part or part.startswith('.'):
                    raise KeyError(part)
            path = folder / method / seed / run / 'record.json'
            return json.loads(path.read_text(encoding='utf-8')), path.parent

        def do_GET(self) -> None:
            url = urlparse(self.path)
            parts = [unquote(p) for p in url.path.strip('/').split('/') if p]
            try:
                if not parts or parts[0] != 'api':
                    return self.serve_static(url.path)
                if parts[1:] == ['experiments']:
                    folders = experiment_dirs(roots, include_pilots=include_pilots)
                    return self.send_json([
                        {
                            'name': name,
                            'id': folder.name,
                            'meta': MAIN_EXPERIMENT_META.get(
                                folder.name,
                                {'title': folder.name, 'short_title': folder.name, 'subtitle': ''},
                            ),
                        }
                        for name, folder in folders.items()
                    ])
                if parts[1:] == ['overview']:
                    folders = experiment_dirs(roots, include_pilots=include_pilots)
                    payloads = [
                        load_experiment_payload(name, folder)
                        for name, folder in folders.items()
                    ]
                    return self.send_json({'experiments': payloads})
                if parts[1] == 'experiment' and len(parts) >= 3:
                    name = '/'.join(parts[2:])
                    folder = self.experiment(name)
                    return self.send_json(load_experiment_payload(name, folder))
                if parts[1] == 'export' and len(parts) >= 3:
                    name = '/'.join(parts[2:])
                    folder = self.experiment(name)
                    csv_path = folder / 'runs.csv'
                    if not csv_path.is_file():
                        raise FileNotFoundError(csv_path)
                    return self.send_bytes(
                        csv_path.read_bytes(),
                        'text/csv; charset=utf-8',
                        filename=f'{folder.name}_runs.csv',
                    )
                if parts[1] == 'run' and len(parts) >= 6:
                    name = '/'.join(parts[2:-3])
                    record, run_dir = self.run_record(name, *parts[-3:])
                    images = sorted(p.name for p in run_dir.glob('*.png'))
                    return self.send_json({'record': record, 'images': images})
                if parts[1:] == ['demos']:
                    return self.send_json({'demos': load_demos()})
                if parts[1] == 'video' and len(parts) == 3:
                    return self.serve_video_file(DEMO_VIDEOS.get(parts[2]))
                if parts[1] == 'run_video' and len(parts) == 6:
                    exp_id, method, seed, run = parts[2:6]
                    for part in (exp_id, method, seed, run):
                        if '/' in part or part.startswith('.'):
                            raise KeyError(part)
                    clip = HIGHLIGHTS_ROOT / exp_id / f'{method}_{seed}_{run}' / 'clip.mp4'
                    return self.serve_video_file(clip)
                if parts[1:] == ['telemetry']:
                    return self.send_json(telemetry.snapshot())
                if parts[1:] == ['replay', 'status']:
                    return self.send_json(processes.status())
                return self.send_json({'error': '요청한 경로를 찾을 수 없습니다.'}, 404)
            except (KeyError, FileNotFoundError):
                return self.send_json({'error': '요청한 실험 자료를 찾을 수 없습니다.'}, 404)

        def do_POST(self) -> None:
            url = urlparse(self.path)
            length = int(self.headers.get('Content-Length', '0'))
            try:
                body = json.loads(self.rfile.read(length) or b'{}') if length else {}
                if url.path == '/api/replay':
                    record, _ = self.run_record(
                        body['experiment'], body['method'], body['seed'], body['run']
                    )
                    exp_id = body['experiment'].split('/')[-1]
                    exp_title = MAIN_EXPERIMENT_META.get(exp_id, {}).get('short_title', exp_id)
                    method_kr = '무작위' if body['method'] == 'random' else '적응형'
                    seed_num = body['seed'].replace('seed_', '')
                    run_num = body['run'].replace('run_', '')
                    label = f'{exp_title} · {method_kr} 시드 {seed_num} #{int(run_num)}'
                    processes.start(
                        replay_command(record), ROOT / 'ros2_ws', label=label, kind='replay'
                    )
                    return self.send_json({'started': True, **processes.status()})
                if url.path == '/api/demos/run':
                    scene_id = body['scene']
                    command, label = build_demo_command(scene_id)
                    processes.start(command, ROOT / 'ros2_ws', label=label, kind='demo')
                    return self.send_json({'started': True, **processes.status()})
                if url.path == '/api/replay/stop':
                    stopped = processes.stop()
                    return self.send_json({'stopped': stopped, **processes.status()})
                return self.send_json({'error': '지원하지 않는 요청입니다.'}, 404)
            except (KeyError, FileNotFoundError, ValueError, RuntimeError, json.JSONDecodeError) as error:
                return self.send_json({'error': str(error)}, 400)

        def serve_video_file(self, path: Path | None) -> None:
            if not path or not path.is_file():
                return self.send_json({'error': '녹화 영상을 찾을 수 없습니다.'}, 404)
            file_size = path.stat().st_size
            range_header = self.headers.get('Range')
            start, end = 0, file_size - 1
            status = 200
            if range_header:
                match = re.match(r'bytes=(\d*)-(\d*)', range_header)
                if match:
                    if match.group(1):
                        start = int(match.group(1))
                    if match.group(2):
                        end = min(int(match.group(2)), file_size - 1)
                    if start > end or start >= file_size:
                        self.send_response(416)
                        self.send_header('Content-Range', f'bytes */{file_size}')
                        self.end_headers()
                        return
                    status = 206
            length = end - start + 1
            self.send_response(status)
            self.send_header('Content-Type', 'video/mp4')
            self.send_header('Accept-Ranges', 'bytes')
            self.send_header('Content-Length', str(length))
            if status == 206:
                self.send_header('Content-Range', f'bytes {start}-{end}/{file_size}')
            self.end_headers()
            with path.open('rb') as handle:
                handle.seek(start)
                remaining = length
                while remaining > 0:
                    chunk = handle.read(min(65536, remaining))
                    if not chunk:
                        break
                    try:
                        self.wfile.write(chunk)
                    except BrokenPipeError:
                        break
                    remaining -= len(chunk)

        def serve_static(self, path: str) -> None:
            target = (STATIC / (path.lstrip('/') or 'index.html')).resolve()
            if (
                (STATIC not in target.parents and target != STATIC / 'index.html')
                or not target.is_file()
            ):
                target = STATIC / 'index.html'
            body = target.read_bytes()
            self.send_response(200)
            self.send_header(
                'Content-Type',
                mimetypes.guess_type(target.name)[0] or 'application/octet-stream',
            )
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    return Handler


def main() -> int:
    parser = argparse.ArgumentParser(description='SAFE-Drive local results dashboard')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument(
        '--root',
        type=Path,
        action='append',
        help='Experiment root folder (repeatable).',
    )
    parser.add_argument(
        '--include-pilots',
        action='store_true',
        help='Also expose pilot/non-main experiment folders.',
    )
    args = parser.parse_args()
    roots = [path.resolve() for path in (args.root or DEFAULT_ROOTS)]
    processes = ProcessManager()
    telemetry = LiveTelemetry()
    telemetry.start()
    ThreadingHTTPServer.allow_reuse_address = True
    server = ThreadingHTTPServer(
        ('127.0.0.1', args.port),
        make_handler(roots, processes, telemetry, include_pilots=args.include_pilots),
    )
    print(f'SAFE-Drive dashboard: http://127.0.0.1:{args.port}')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        telemetry.stop()
        processes.stop()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
