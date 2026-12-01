#!/usr/bin/env python3
"""Summarise a risk-search output folder and draw SVG figures from it.

Reads only the stored ``runs.csv``, ``summary.json`` and ``config.yaml``; it
never re-classifies runs. Prints the overall risk share, the share per
variable band, and the minimum-distance spread, and writes
``risk_map_<x>_<y>.svg`` and ``discovery.svg`` with the presentation palette.
SVG needs no plotting library and can be inserted into slides directly.
"""

import argparse
import csv
import json
from pathlib import Path
import statistics

import yaml

SAFE, NEAR, RISK, IDLE, INK, MUTED = '#4E9A85', '#F2B84B', '#D9604C', '#8E9AAB', '#2F3A46', '#6B7785'
METHOD_COLOR = {'adaptive': '#3D6B8E', 'random': IDLE, 'grid': '#B9A88A'}
LABEL = {
    'ego_speed_mps': '자차 속도 (m/s)', 'trigger_distance_m': '보행자 출발 거리 (m)',
    'occluder_gap_m': '밴-횡단보도 간격 (m)', 'pedestrian_speed_mps': '보행자 속도 (m/s)',
    'yellow_trigger_distance_m': '노란불 시작 거리 (m)', 'yellow_seconds': '노란불 시간 (s)',
}
FONT = 'font-family="Pretendard, Noto Sans CJK KR, sans-serif"'


def load(folder: Path) -> tuple[list[dict], dict, dict]:
    with (folder / 'runs.csv').open(encoding='utf-8') as handle:
        rows = list(csv.DictReader(handle))
    summary = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
    config = yaml.safe_load((folder / 'config.yaml').read_text(encoding='utf-8'))
    return rows, summary, config


def band_report(rows: list[dict], config: dict) -> list[str]:
    lines = []
    cells = config['cells_per_dimension']
    for key, (low, high) in config['parameters'].items():
        parts = []
        for band in range(cells):
            lo, hi = low + (high - low) * band / cells, low + (high - low) * (band + 1) / cells
            inside = [r for r in rows if r['risk_classification'] != 'invalid'
                      and lo <= float(r[f'param_{key}']) <= hi + 1e-9]
            risky = sum(r['risk_classification'] == 'risky' for r in inside)
            parts.append(f'{lo:.1f}-{hi:.1f}: {risky}/{len(inside)}')
        lines.append(f'  {key}: ' + ', '.join(parts))
    return lines


def risk_map_svg(rows: list[dict], config: dict, x_key: str, y_key: str) -> str:
    cells = config['cells_per_dimension']
    (x0, x1), (y0, y1) = config['parameters'][x_key], config['parameters'][y_key]
    bins: dict = {}
    for row in rows:
        if row['risk_classification'] == 'invalid':
            continue
        i = min(cells - 1, max(0, int((float(row[f'param_{x_key}']) - x0) / (x1 - x0) * cells)))
        j = min(cells - 1, max(0, int((float(row[f'param_{y_key}']) - y0) / (y1 - y0) * cells)))
        cell = bins.setdefault((i, j), [0, 0])
        cell[0] += 1
        cell[1] += row['risk_classification'] == 'risky'
    width, height, left, bottom = 520, 420, 70, 56
    cw, ch = (width - left - 16) / cells, (height - bottom - 16) / cells
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" {FONT}>',
           f'<rect width="{width}" height="{height}" fill="#FFFFFF"/>']
    for i in range(cells):
        for j in range(cells):
            x, y = left + i * cw, height - bottom - (j + 1) * ch
            if (i, j) not in bins:
                out.append(f'<rect x="{x + 2:.1f}" y="{y + 2:.1f}" width="{cw - 4:.1f}" '
                           f'height="{ch - 4:.1f}" rx="5" fill="none" stroke="#C9C2B4" '
                           'stroke-dasharray="5 4"/>')
                continue
            total, risky = bins[(i, j)]
            rate = risky / total
            color = SAFE if rate == 0 else NEAR if rate < 0.5 else RISK
            out.append(f'<rect x="{x + 2:.1f}" y="{y + 2:.1f}" width="{cw - 4:.1f}" '
                       f'height="{ch - 4:.1f}" rx="5" fill="{color}" '
                       f'fill-opacity="{0.35 + 0.65 * max(rate, 0.15):.2f}"/>')
            out.append(f'<text x="{x + cw / 2:.1f}" y="{y + ch / 2 + 5:.1f}" text-anchor="middle" '
                       f'font-size="14" fill="{INK}">{risky}/{total}</text>')
    for k in range(cells + 1):
        out.append(f'<text x="{left + k * cw:.1f}" y="{height - bottom + 20}" text-anchor="middle" '
                   f'font-size="12" fill="{MUTED}">{x0 + (x1 - x0) * k / cells:.1f}</text>')
        out.append(f'<text x="{left - 8}" y="{height - bottom - k * ch + 4:.1f}" text-anchor="end" '
                   f'font-size="12" fill="{MUTED}">{y0 + (y1 - y0) * k / cells:.1f}</text>')
    out.append(f'<text x="{left + (width - left) / 2:.1f}" y="{height - 12}" text-anchor="middle" '
               f'font-size="14" fill="{INK}">{LABEL.get(x_key, x_key)}</text>')
    mid = (height - bottom) / 2
    out.append(f'<text x="18" y="{mid:.1f}" text-anchor="middle" font-size="14" fill="{INK}" '
               f'transform="rotate(-90 18 {mid:.1f})">{LABEL.get(y_key, y_key)}</text>')
    out.append('</svg>')
    return '\n'.join(out)


def discovery_svg(curves: dict) -> str:
    curves = {k: v for k, v in curves.items() if not k.startswith('grid')}
    max_x = max([len(c) for c in curves.values()] + [1])
    max_y = max([max(c) if c else 0 for c in curves.values()] + [1])
    width, height, left, bottom = 520, 420, 60, 56

    def px(i: float) -> float:
        return left + i / max_x * (width - left - 16)

    def py(v: float) -> float:
        return height - bottom - v / max_y * (height - bottom - 20)

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" {FONT}>',
           f'<rect width="{width}" height="{height}" fill="#FFFFFF"/>',
           f'<line x1="{left}" y1="{height - bottom}" x2="{width - 10}" y2="{height - bottom}" stroke="#C9C2B4"/>',
           f'<line x1="{left}" y1="14" x2="{left}" y2="{height - bottom}" stroke="#C9C2B4"/>']
    step_y = max(1, round(max_y / 5))
    for v in range(0, max_y + 1, step_y):
        out.append(f'<text x="{left - 8}" y="{py(v) + 4:.1f}" text-anchor="end" font-size="12" '
                   f'fill="{MUTED}">{v}</text>')
    step_x = max(1, round(max_x / 5))
    for i in range(0, max_x + 1, step_x):
        out.append(f'<text x="{px(i):.1f}" y="{height - bottom + 20}" text-anchor="middle" '
                   f'font-size="12" fill="{MUTED}">{i}</text>')
    for key, curve in curves.items():
        method = key.split('/')[0]
        points = ' '.join(f'{px(i + 1):.1f},{py(v):.1f}' for i, v in enumerate(curve))
        dash = ' stroke-dasharray="7 5"' if method == 'random' else ''
        out.append(f'<polyline points="{points}" fill="none" stroke="{METHOD_COLOR.get(method, INK)}" '
                   f'stroke-width="2.5"{dash}/>')
    out.append(f'<text x="{left + (width - left) / 2:.1f}" y="{height - 12}" text-anchor="middle" '
               f'font-size="14" fill="{INK}">실행 수 (예산)</text>')
    mid = (height - bottom) / 2
    out.append(f'<text x="16" y="{mid:.1f}" text-anchor="middle" font-size="14" fill="{INK}" '
               f'transform="rotate(-90 16 {mid:.1f})">찾은 위험 셀 수</text>')
    out.append('</svg>')
    return '\n'.join(out)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('folder', type=Path)
    parser.add_argument('--figures', type=Path, help='Where to write SVG files (default: folder).')
    args = parser.parse_args()
    rows, summary, config = load(args.folder)
    valid = [r for r in rows if r['risk_classification'] != 'invalid']
    risky = [r for r in valid if r['risk_classification'] == 'risky']
    distances = [float(r['minimum_distance_m']) for r in valid if r['minimum_distance_m']]
    print(f'runs {len(rows)}, valid {len(valid)}, risky {len(risky)} '
          f'({100 * len(risky) / max(1, len(valid)):.0f}%), collisions '
          f'{sum(r["collision"] == "True" for r in valid)}')
    if distances:
        q = statistics.quantiles(distances, n=4) if len(distances) > 3 else distances
        print(f'minimum distance m: min {min(distances):.2f}, quartiles '
              + ', '.join(f'{v:.2f}' for v in q) + f', max {max(distances):.2f}')
    if any('dilemma_outcome' in r for r in rows):
        outcomes: dict = {}
        for r in valid:
            outcomes[r.get('dilemma_outcome')] = outcomes.get(r.get('dilemma_outcome'), 0) + 1
        print('dilemma outcomes:', outcomes)
    print('risky share by variable band:')
    print('\n'.join(band_report(rows, config)))
    figures = args.figures or args.folder
    figures.mkdir(parents=True, exist_ok=True)
    keys = list(config['parameters'])
    for a in range(len(keys)):
        for b in range(a + 1, len(keys)):
            (figures / f'risk_map_{keys[a]}_{keys[b]}.svg').write_text(
                risk_map_svg(rows, config, keys[a], keys[b]), encoding='utf-8')
    (figures / 'discovery.svg').write_text(discovery_svg(summary['discovery_curves']),
                                           encoding='utf-8')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
