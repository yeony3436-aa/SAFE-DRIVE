# Main comparison: Random vs Adaptive (2026-11-18)

Status: **completed and analysed.** The 600 runs were made with the settings frozen in
`docs/experiments.md` ("Frozen comparison settings").

- **Families:** `occluded_crossing` and `yellow_dilemma`.
- **Budget:** 50 runs per method per seed.
- **Seeds:** 11, 23 and 37.
- **Run time:** 04:02–09:19.

Scope: these are scene-specific simulation outcomes for a fixed controller. They are not
real-world accident rates.

## Data and reproduction

- Raw per-run records are in `data/experiments/main_{dilemma,occluded}/{random,adaptive}/seed_*/run_*/`. They are git-ignored.
- `runs.csv` and `summary.json` in each family folder were rebuilt for all three seeds.
  - The rebuild ran `scripts/run_risk_search.py` once more with all seeds. The runner reads the existing `record.json` files, so no simulation was re-run, and it classifies each run with the same code as the original run.
  - The regenerated parameters match every stored record in the yellow family: 0 mismatches out of 300.
  - The runner had been called once per seed, so the original summary held seed 37 only. That file is kept in `seed37_only_summary/`.
- The figures and `results.json` here come from:
  - `scripts/summarize_main_experiment.py`: comparison curve and per-seed counts.
  - `scripts/analyze_risk_search.py`: risk maps.

## Pre-declared metric: unique risky cells

The metric is the number of distinct cells on the 5×5×5 evaluation grid (125 cells) in which
at least one run was risky.

| Family | Random (seeds 11 / 23 / 37) | Adaptive (11 / 23 / 37) | Random mean ± sd | Adaptive mean ± sd |
| --- | --- | --- | --- | --- |
| yellow_dilemma | 23 / 25 / 21 | 18 / 18 / 17 | 23.0 ± 2.0 | 17.7 ± 0.6 |
| occluded_crossing | 9 / 12 / 12 | 10 / 9 / 12 | 11.0 ± 1.7 | 10.3 ± 1.5 |

Under this metric, Adaptive Grid Refinement did **not** find more risky cells than Random sampling.

- **Yellow dilemma:** Random found more risky cells for every seed.
- **Occluded crossing:** the two methods overlap. Three seeds are too few for a significance claim.

## Descriptive measures (not the pre-declared metric)

| Family | Method | Risky runs / 150 | Invalid runs | Cells visited per seed |
| --- | --- | --- | --- | --- |
| yellow_dilemma | Random | 76 | 7 | 45 / 40 / 43 |
| yellow_dilemma | Adaptive | 134 | 4 | 20 / 20 / 20 |
| occluded_crossing | Random | 34 | 0 | 45 / 40 / 43 |
| occluded_crossing | Adaptive | 74 | 3 | 28 / 27 / 24 |

Adaptive placed far more of its runs in risky conditions: 89% vs 53% (yellow) and
50% vs 23% (occluded). However, it concentrated them in fewer evaluation cells.

The likely cause is its search order. Adaptive starts at the centre, splits each cell into
8 children and refines the riskiest cells first, down to depth 3. With a budget of 50, it keeps
refining inside the cells it has already found.

The two families also differ in how common risk is:

- **Yellow dilemma:** risk is widespread in the frozen range. 53% of Random's valid runs were risky. Uniform coverage therefore reaches more risky cells.
- **Occluded crossing:** risk is sparser, and the gap between the methods disappears.

This mechanism is an interpretation of the visited-cell counts. It has not been tested separately.

## Invalid runs

All 14 invalid runs (11 yellow, 3 occluded) hit the 150 s wall timeout because `gzserver`
exited with a segmentation fault (exit code -11) mid-run. No safety result was written.

- These runs count against the budget and are excluded from risk counts, the same for both methods.
- The yellow family had 7 invalid runs for Random and 4 for Adaptive.

## Where risk appeared (Random runs only)

The `random_only_risk_map_*.svg` maps use Random's uniform samples, so they show the space
without the bias of Adaptive's search. The `risk_map_*.svg` maps pool both methods.

Risky share per variable band, from all valid runs:

**Yellow dilemma**

- Risk falls with yellow onset distance: 90/110 in 1.0–2.2 m, 14/30 in 5.8–7.0 m.
- Risk falls with yellow duration: 99/116 in 1.0–1.6 s, 9/26 in 3.4–4.0 s.
- Outcomes:

  | Outcome | Runs |
  | --- | --- |
  | Entered on yellow | 206 |
  | Stopped before the line | 46 |
  | Entered on red | 37 |

**Occluded crossing**

- No risk below 1.5 m/s: 0/49.
- Risk is highest with a small van gap (48/94 in 0–0.6 m) and an early pedestrian start (48/95 in 8–10.4 m).

## Files

- `{family}/discovery_compare.svg`: mean cumulative unique risky cells per run, with the min–max band over seeds. Random is dashed, Adaptive solid.
- `{family}/results.json`: per-seed counts behind the tables.
- `{family}/random_only_risk_map_*.svg`, `{family}/risk_map_*.svg`: risk maps for each variable pair. Each cell shows risky runs / valid runs.
