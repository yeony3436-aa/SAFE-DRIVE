"""Opt-in local SQLite storage for unsignalized crossing validation runs."""

import json
from pathlib import Path
import sqlite3
from uuid import uuid4


SCHEMA = '''
CREATE TABLE IF NOT EXISTS runs (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    batch_id TEXT NOT NULL,
    saved_utc TEXT NOT NULL,
    case_name TEXT NOT NULL,
    passed INTEGER NOT NULL,
    stop_duration_s REAL,
    collision INTEGER,
    route_completed INTEGER,
    bundle_json TEXT NOT NULL
)
'''


def save_runs(database: Path, summary: dict, output: Path,
              records: list[dict], rows: list[dict]) -> list[int]:
    """Store exact inputs, raw results, and launch logs for requested runs."""
    database.parent.mkdir(parents=True, exist_ok=True)
    batch_id = uuid4().hex
    ids = []
    with sqlite3.connect(database) as connection:
        connection.execute(SCHEMA)
        for record, row in zip(records, rows, strict=True):
            run_dir = output / record['case']
            scenario_file = run_dir / 'scenario.yaml'
            bundle = {
                'summary': summary,
                'record': record,
                'route_yaml': (run_dir / 'route.yaml').read_text(encoding='utf-8'),
                'scenario_yaml': (scenario_file.read_text(encoding='utf-8')
                                  if scenario_file.is_file() else None),
                'launch_log': (run_dir / 'launch.log').read_text(encoding='utf-8'),
            }
            cursor = connection.execute(
                'INSERT INTO runs '
                '(batch_id, saved_utc, case_name, passed, stop_duration_s, '
                'collision, route_completed, bundle_json) '
                'VALUES (?, ?, ?, ?, ?, ?, ?, ?)',
                (batch_id, summary['finished_utc'], record['case'],
                 int(record['passed']), row['stop_duration_s'],
                 int(row['collision']) if row['collision'] is not None else None,
                 (int(row['route_completed'])
                  if row['route_completed'] is not None else None),
                 json.dumps(bundle, ensure_ascii=False)),
            )
            ids.append(cursor.lastrowid)
    return ids


def list_runs(database: Path) -> list[dict]:
    """List saved runs without creating a database on a read-only request."""
    if not database.is_file():
        return []
    with sqlite3.connect(database) as connection:
        connection.row_factory = sqlite3.Row
        connection.execute(SCHEMA)
        return [dict(row) for row in connection.execute(
            'SELECT id, saved_utc, case_name, passed, stop_duration_s, '
            'collision, route_completed FROM runs ORDER BY id DESC')]


def clear_runs(database: Path) -> int:
    """Delete only rows in this runner's database; keep its schema in place."""
    if not database.is_file():
        return 0
    with sqlite3.connect(database) as connection:
        connection.execute(SCHEMA)
        count = connection.execute('SELECT COUNT(*) FROM runs').fetchone()[0]
        connection.execute('DELETE FROM runs')
        connection.execute("DELETE FROM sqlite_sequence WHERE name = 'runs'")
    with sqlite3.connect(database) as connection:
        connection.execute('VACUUM')
    return count
