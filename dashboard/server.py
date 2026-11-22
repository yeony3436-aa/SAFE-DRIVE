#!/usr/bin/env python3
"""Local SAFE-Drive results dashboard.

Serves the static page and a small read-only JSON API over saved experiment
folders (``summary.json``, ``runs.csv``, per-run ``record.json``). It never
computes safety values: risk labels, distances and outcomes come from the
stored monitor results. One extra action, replay, re-launches a stored run
with the Gazebo GUI as a *new* execution; it only accepts runs found under the
configured experiment roots and only the SAFE-Drive launch files listed below.

Run from the repository root:  python3 dashboard/server.py
Then open http://127.0.0.1:8765
"""

import argparse
import csv
import json
import mimetypes
import os
from pathlib import Path
import signal
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

ROOT = Path(__file__).resolve().parents[1]
STATIC = Path(__file__).resolve().parent / 'static'
DEFAULT_ROOTS = [ROOT / 'data' / 'experiments', ROOT / 'docs' / 'validation']
ALLOWED_LAUNCH_FILES = {'unsignalized_right_turn.launch.py', 'signal_intersection.launch.py',
                        'full_course.launch.py'}


class Replays:
    """At most one replay process group at a time."""

    def __init__(self) -> None:
        self.process: subprocess.Popen | None = None
        self.lock = threading.Lock()

    def start(self, command: list[str], cwd: Path) -> None:
        with self.lock:
            self.stop_locked()
            self.process = subprocess.Popen(command, cwd=cwd, start_new_session=True,
                                            stdout=subprocess.DEVNULL,
                                            stderr=subprocess.DEVNULL)

    def stop_locked(self) -> None:
        if self.process and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
        self.process = None

    def running(self) -> bool:
        return bool(self.process and self.process.poll() is None)


def experiment_dirs(roots: list[Path]) -> dict[str, Path]:
    """Folders that contain a risk-search ``summary.json`` with discovery curves."""
    found = {}
    for root in roots:
        if not root.is_dir():
            continue
        for summary in sorted(root.glob('**/summary.json')):
            try:
                data = json.loads(summary.read_text(encoding='utf-8'))
            except (OSError, json.JSONDecodeError):
                continue
            # Require per-method run folders, so backup copies of a summary
            # (e.g. ``seed37_only_summary/``) are not listed as experiments.
            has_runs = any((summary.parent / m).is_dir() for m in ('random', 'adaptive', 'grid'))
            if 'discovery_curves' in data and has_runs:
                found[f'{root.name}/{summary.parent.relative_to(root)}'] = summary.parent
    return found


def read_runs(folder: Path) -> list[dict]:
    path = folder / 'runs.csv'
    if not path.is_file():
        return []
    with path.open(encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def replay_command(record: dict) -> list[str]:
    command = list(record.get('command') or [])
    if (len(command) < 4 or command[:3] != ['ros2', 'launch', 'safe_drive_bringup']
            or command[3] not in ALLOWED_LAUNCH_FILES):
        raise ValueError('stored command is not a SAFE-Drive launch')
    command = [arg for arg in command if not arg.startswith('gui:=')]
    command.insert(4, 'gui:=true')
    # A replay must not overwrite the stored evidence files.
    return [arg for arg in command
            if not arg.split(':=')[0].endswith(('_result_file', '_file'))
            or arg.split(':=')[0] in ('route_file', 'scenario_config')]


def make_handler(roots: list[Path], replays: Replays):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args) -> None:
            return

        def send_json(self, value, status: int = 200) -> None:
            body = json.dumps(value).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def experiment(self, name: str) -> Path:
            folders = experiment_dirs(roots)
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
                    return self.send_json(sorted(experiment_dirs(roots)))
                if parts[1] == 'experiment' and len(parts) >= 3:
                    name = '/'.join(parts[2:])
                    folder = self.experiment(name)
                    summary = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
                    config_path = folder / 'config.yaml'
                    audit_path = folder / 'contact_audit.json'
                    return self.send_json({
                        'name': name, 'summary': summary, 'runs': read_runs(folder),
                        'config_text': config_path.read_text(encoding='utf-8')
                        if config_path.is_file() else '',
                        # Post-hoc replay of stored collisions; see
                        # scripts/summarize_contact_audit.py.
                        'contact_audit': json.loads(audit_path.read_text(encoding='utf-8'))
                        if audit_path.is_file() else None})
                if parts[1] == 'run' and len(parts) >= 6:
                    name = '/'.join(parts[2:-3])
                    record, run_dir = self.run_record(name, *parts[-3:])
                    images = sorted(p.name for p in run_dir.glob('*.png'))
                    return self.send_json({'record': record, 'images': images})
                if parts[1:] == ['replay', 'status']:
                    return self.send_json({'running': replays.running()})
                return self.send_json({'error': 'not found'}, 404)
            except (KeyError, FileNotFoundError):
                return self.send_json({'error': 'not found'}, 404)

        def do_POST(self) -> None:
            url = urlparse(self.path)
            if url.path != '/api/replay':
                return self.send_json({'error': 'not found'}, 404)
            length = int(self.headers.get('Content-Length', '0'))
            try:
                body = json.loads(self.rfile.read(length) or b'{}')
                record, _ = self.run_record(body['experiment'], body['method'],
                                            body['seed'], body['run'])
                replays.start(replay_command(record), ROOT / 'ros2_ws')
                return self.send_json({'started': True})
            except (KeyError, FileNotFoundError, ValueError, json.JSONDecodeError) as error:
                return self.send_json({'error': str(error)}, 400)

        def serve_static(self, path: str) -> None:
            target = (STATIC / (path.lstrip('/') or 'index.html')).resolve()
            if STATIC not in target.parents and target != STATIC / 'index.html' \
                    or not target.is_file():
                target = STATIC / 'index.html'
            body = target.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', mimetypes.guess_type(target.name)[0]
                             or 'application/octet-stream')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    return Handler


def main() -> int:
    parser = argparse.ArgumentParser(description='SAFE-Drive local results dashboard')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--root', type=Path, action='append',
                        help='Experiment root folder (repeatable).')
    args = parser.parse_args()
    roots = [path.resolve() for path in (args.root or DEFAULT_ROOTS)]
    replays = Replays()
    server = ThreadingHTTPServer(('127.0.0.1', args.port), make_handler(roots, replays))
    print(f'SAFE-Drive dashboard: http://127.0.0.1:{args.port}')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        with replays.lock:
            replays.stop_locked()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
