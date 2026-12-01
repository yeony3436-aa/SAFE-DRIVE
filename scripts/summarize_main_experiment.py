#!/usr/bin/env python3
"""Compare Random and Adaptive on the stored main-experiment runs.

Reads ``runs.csv`` of each family folder (rebuilt from per-run records by
``run_risk_search.py``), never re-classifies, and writes:

- ``results.json``: per method and seed, unique risky evaluation cells (the
  pre-declared metric), risky/invalid run counts and visited cells;
- ``discovery_compare.svg``: mean cumulative unique risky cells per run with
  the per-seed range, Random dashed and Adaptive solid, with a legend.
"""

import argparse
import csv
import json
from pathlib import Path
import statistics

COLOR = {'random': '#8E9AAB', 'adaptive': '#3D6B8E'}
NAME = {'random': '무작위 (Random)', 'adaptive': '적응형 (Adaptive)'}
INK, MUTED, GRID = '#2F3A46', '#6B7785', '#C9C2B4'
FONT = 'font-family="Pretendard, Noto Sans CJK KR, sans-serif"'


def curves_by_method(rows: list[dict]) -> dict:
    result: dict = {}
    for method in ('random', 'adaptive'):
        for seed in sorted({r['seed'] for r in rows if r['method'] == method}):
            runs = sorted((r for r in rows if r['method'] == method and r['seed'] == seed),
                          key=lambda r: int(r['index']))
            seen, curve = set(), []
            for row in runs:
                if row['risk_classification'] == 'risky':
                    seen.add(row['cell'])
                curve.append(len(seen))
            result.setdefault(method, {})[seed] = (runs, curve)
    return result


def summarize(rows: list[dict]) -> dict:
    out = {}
    for method, seeds in curves_by_method(rows).items():
        per_seed = {}
        for seed, (runs, curve) in seeds.items():
            per_seed[seed] = {
                'unique_risky_cells': curve[-1],
                'unique_risky_cells_at_25': curve[24],
                'risky_runs': sum(r['risk_classification'] == 'risky' for r in runs),
                'invalid_runs': sum(r['risk_classification'] == 'invalid' for r in runs),
                'visited_cells': len({r['cell'] for r in runs}),
            }
        finals = [v['unique_risky_cells'] for v in per_seed.values()]
        union = {r['cell'] for runs, _ in seeds.values() for r in runs
                 if r['risk_classification'] == 'risky'}
        out[method] = {'per_seed': per_seed, 'mean_unique_risky_cells': statistics.mean(finals),
                       'stdev_unique_risky_cells': statistics.stdev(finals),
                       'union_risky_cells_over_seeds': len(union)}
    return out


def compare_svg(rows: list[dict], title: str) -> str:
    data = curves_by_method(rows)
    budget = max(len(c) for seeds in data.values() for _, c in seeds.values())
    top = max(c[-1] for seeds in data.values() for _, c in seeds.values())
    top = (top // 5 + 1) * 5
    width, height, left, bottom, upper = 560, 440, 60, 56, 70

    def px(i: float) -> float:
        return left + i / budget * (width - left - 20)

    def py(v: float) -> float:
        return height - bottom - v / top * (height - bottom - upper)

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" {FONT}>',
           f'<rect width="{width}" height="{height}" fill="#FFFFFF"/>',
           f'<text x="{left}" y="26" font-size="16" font-weight="700" fill="{INK}">{title}</text>']
    for v in range(0, top + 1, 5):
        out.append(f'<line x1="{left}" y1="{py(v):.1f}" x2="{width - 20}" y2="{py(v):.1f}" '
                   f'stroke="{GRID}" stroke-opacity="0.5"/>')
        out.append(f'<text x="{left - 8}" y="{py(v) + 4:.1f}" text-anchor="end" font-size="12" '
                   f'fill="{MUTED}">{v}</text>')
    for i in range(0, budget + 1, 10):
        out.append(f'<text x="{px(i):.1f}" y="{height - bottom + 20}" text-anchor="middle" '
                   f'font-size="12" fill="{MUTED}">{i}</text>')
    for n, method in enumerate(('random', 'adaptive')):
        curves = [c for _, c in data[method].values()]
        lo = [min(c[i] for c in curves) for i in range(budget)]
        hi = [max(c[i] for c in curves) for i in range(budget)]
        mean = [statistics.mean(c[i] for c in curves) for i in range(budget)]
        band = ([f'{px(i + 1):.1f},{py(v):.1f}' for i, v in enumerate(hi)]
                + [f'{px(i + 1):.1f},{py(v):.1f}' for i, v in reversed(list(enumerate(lo)))])
        out.append(f'<polygon points="{" ".join(band)}" fill="{COLOR[method]}" fill-opacity="0.18"/>')
        dash = ' stroke-dasharray="7 5"' if method == 'random' else ''
        line = ' '.join(f'{px(i + 1):.1f},{py(v):.1f}' for i, v in enumerate(mean))
        out.append(f'<polyline points="{line}" fill="none" stroke="{COLOR[method]}" '
                   f'stroke-width="3"{dash}/>')
        lx = left + n * 210
        out.append(f'<line x1="{lx}" y1="48" x2="{lx + 28}" y2="48" stroke="{COLOR[method]}" '
                   f'stroke-width="3"{dash}/>')
        out.append(f'<text x="{lx + 36}" y="53" font-size="13" fill="{INK}">{NAME[method]} '
                   f'평균 {mean[-1]:.1f}</text>')
    out.append(f'<text x="{left + (width - left) / 2:.1f}" y="{height - 12}" text-anchor="middle" '
               f'font-size="14" fill="{INK}">실행 수 (예산)</text>')
    mid = (height - bottom + upper) / 2
    out.append(f'<text x="18" y="{mid:.1f}" text-anchor="middle" font-size="14" fill="{INK}" '
               f'transform="rotate(-90 18 {mid:.1f})">찾은 위험 칸 수 (5×5×5 격자)</text>')
    out.append('</svg>')
    return '\n'.join(out)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('folder', type=Path, help='Family folder with runs.csv.')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--title', default='')
    args = parser.parse_args()
    with (args.folder / 'runs.csv').open(encoding='utf-8') as handle:
        rows = list(csv.DictReader(handle))
    args.out.mkdir(parents=True, exist_ok=True)
    result = summarize(rows)
    result['note'] = ('Scene-specific simulation results under a fixed controller; '
                      'not real-world accident rates.')
    (args.out / 'results.json').write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n',
                                           encoding='utf-8')
    (args.out / 'discovery_compare.svg').write_text(compare_svg(rows, args.title),
                                                    encoding='utf-8')
    for method in ('random', 'adaptive'):
        r = result[method]
        print(f"{method}: mean {r['mean_unique_risky_cells']:.1f} "
              f"sd {r['stdev_unique_risky_cells']:.1f} union {r['union_risky_cells_over_seeds']}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
