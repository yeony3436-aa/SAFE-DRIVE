#!/usr/bin/env python3
"""Join the contact-speed replay audit with stored risk-search runs.

The main experiment predates ``ego_speed_at_first_contact_mps``. The replay
audit (``scripts/replay_contact_speed.py``) re-measured it for every stored
collision. This script:

* writes ``<experiment>/contact_audit.json`` so the dashboard can show the
  re-measured speed next to each stored run, and
* writes a per-method table of impacts versus stopped contacts.

It is post-hoc: the predefined risk label is reported unchanged. Run:

    python3 scripts/summarize_contact_audit.py \
        --audit data/experiments/contact_audit_20261118/contact_speed.json \
        --output docs/validation/collision_scene_20261118/contact_types.json \
        data/experiments/main_dilemma data/experiments/main_occluded
"""

import argparse
import collections
import csv
import json
from pathlib import Path

IMPACT_SPEED_MIN_MPS = 1.0


def audit_key(experiment: Path, method: str, seed: str, index: str) -> str:
    """Key used by replay_contact_speed.py: the last four path parts."""
    return f'{experiment.name}_{method}_seed_{seed}_run_{int(index):03d}'


def summarize(experiment: Path, audit: dict) -> tuple[dict, dict]:
    with (experiment / 'runs.csv').open(newline='', encoding='utf-8') as handle:
        rows = list(csv.DictReader(handle))
    per_run, table = {}, collections.defaultdict(collections.Counter)
    for row in rows:
        method = row['method']
        counts = table[method]
        counts['runs'] += 1
        counts[row['risk_classification']] += 1
        if row['collision'] != 'True':
            continue
        counts['stored_collisions'] += 1
        entry = audit.get(audit_key(experiment, method, row['seed'], row['index']))
        if not entry or not entry.get('replay_valid'):
            counts['not_replayed'] += 1
            continue
        speed = entry.get('ego_speed_at_first_contact_mps')
        if not entry.get('replay_collision') or speed is None:
            kind = 'not_reproduced'
        elif speed >= IMPACT_SPEED_MIN_MPS:
            kind = 'impact'
        else:
            kind = 'stopped_contact'
        counts[kind] += 1
        per_run[f'{method}/seed_{row["seed"]}/run_{int(row["index"]):03d}'] = {
            'ego_speed_at_first_contact_mps': speed,
            'contact_type': kind,
            'replay_min_distance_m': entry.get('replay_min_distance_m'),
        }
    return per_run, {method: dict(counts) for method, counts in sorted(table.items())}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--audit', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('experiments', type=Path, nargs='+')
    options = parser.parse_args()
    audit = json.loads(options.audit.read_text(encoding='utf-8'))
    report = {
        'source': str(options.audit),
        'impact_speed_min_mps': IMPACT_SPEED_MIN_MPS,
        'note': ('Post-hoc replay measurement; the predefined risk label is unchanged. '
                 'impact: ego at or above the threshold at first contact; '
                 'stopped_contact: slower ego.'),
        'experiments': {},
    }
    for experiment in options.experiments:
        per_run, table = summarize(experiment, audit)
        (experiment / 'contact_audit.json').write_text(json.dumps({
            'source': str(options.audit), 'impact_speed_min_mps': IMPACT_SPEED_MIN_MPS,
            'runs': per_run}, indent=2) + '\n', encoding='utf-8')
        report['experiments'][experiment.name] = table
        print(experiment.name, json.dumps(table))
    options.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
