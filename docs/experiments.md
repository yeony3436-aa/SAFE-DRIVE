# Risk-Scenario Exploration and Validation

The proposed next research milestone is a **sensor-based, closed-loop risk
comparison** with a local condition-setting and replay dashboard. Its
experiment protocol, data contract, UI screens, and acceptance order are in
[research-dashboard-plan.md](research-dashboard-plan.md). This is a design
direction; the existing comparison below still uses a pedestrian-unaware
controller and must not be relabeled as the new study.

The project topic is risk-scenario exploration. The current implementation
priority is to validate the ROS 2 / Gazebo scene so each later search run has
repeatable conditions and measured outcomes. Scene-validation results are
prerequisites, not evidence that a search algorithm already works.

## Core validation cases

| Case | Intended observation |
|---|---|
| Open road | Ego follows the configured route and stops at its goal. |
| Red signal | Ego stops before the configured stop line. |
| Green signal | Ego proceeds when permitted. |
| Pedestrian crossing | Pedestrian moves visibly; collision and clearance are measured; vehicle response is recorded. |
| Sensor target | Camera and LiDAR ROS topics publish timestamped data with correct frames and a visible target. |

Fixed red and green vehicle-signal behavior, faster turn routes, and one
signal-coordinated pedestrian crossing have stored results in
[validation/results.md](validation/results.md). The earlier fast straight run
reached about 61 km/h but failed its geometric lane-corridor threshold; two
later runs at about 50 km/h passed after steering changes. A stationary
camera/LiDAR target case passed; broader repeated integrated runs remain
planned. See [sensors.md](sensors.md). Record
configuration, model/world version or revision, ROS/Gazebo versions, seed when
used, timestamp, measured outcomes, and simulator real-time factor. Save JSON
or CSV directly from runs; do not transcribe or fabricate results.

A connected-scene validation runner is implemented in
`scripts/run_connected_validation.py`, with cases in
`config/connected_validation.yaml`. It starts a fresh Gazebo process for each
case and stores actual JSON outcomes, launch logs, selected settings, input
file hashes, Git revision, and wall time. Two separate fixed-RED
signal-plus-pedestrian runs passed on 2026-11-03. That runner checks fixed
scene cases.

The `continuous_right` case adds one uninterrupted cyclic-signal mission:
red stop and pedestrian crossing first, then green departure and right-loop
completion. It records the independent stop, crossing, safety, route, and
painted-line outcomes from one Gazebo process. The current pedestrian clears
the crossing before green, so this is a safe integrated baseline rather than
a new close-conflict condition or a search-performance result.

The `continuous_late_crossing` case is a separate event-driven risk check.
During one run, the vehicle first holds at the red signal, then a pedestrian
enters against DONT_WALK when the green-moving ego is within a configured
3 m of the crossing. The case stops after the crossing outcome is measured;
its validity pass is distinct from the collision/risk classification and
does not imply that the route finished.

`scripts/run_late_crossing_sweep.py` uses
`config/late_crossing_sweep.yaml` to repeat this event at requested ego speeds
of 1.2 and 1.6 m/s and entry-distance thresholds of 2, 4, and 8 m. Each
combination starts a fresh Gazebo process and saves the exact generated route
and crossing YAML, input hashes, raw outcomes, actual ego speed at entry,
and a CSV row. The crossing starts only after the green-moving ego exceeds
0.3 m/s. The validity flag checks a moving GREEN/DONT_WALK entry and measured
outcomes; the risk flag uses contact or actor-center distance below 1.5 m.
Only one deterministic run per condition has been stored, so the matrix
illustrates parameter sensitivity in this simulator, not a probability.
The original matrix used a pose-driven static pedestrian with physical
contact force; this could shove the ego after contact and distort subsequent
distance and lane measurements. The revised collision surface keeps Gazebo
contact detection but disables contact force. Treat any new matrix as a
different simulator configuration and compare only like-for-like runs.
The opt-in `config/quality_demo.yaml` exercises a measured crossing stop and
a first-contact cutoff. Its pass criteria validate the demonstration behavior;
these cases are separate from the six-condition risk matrix and do not measure
search-method performance.

`scripts/run_speed_validation.py` and `config/speed_validation.yaml` now
repeat selected connected-map cases at configured requested speeds. The runner
copies route YAML per speed, changing target and maximum speed together, and
records the actual maximum speed plus route-corridor or fixed-red stop-line
measurements. Initial 1.2 and 1.6 m/s right-loop checks and a 1.6 m/s red
stop check have stored results. A speed request is not evidence that the car
actually reached that speed. The current 1.75 m corridor is distance from
chassis corners to a route polyline. Connected-road runs now additionally
save independent centerline and lane-edge overlap measurements from the
generated map's painted intervals. The checker samples chassis corners from
odometry on painted straight arms and excludes unpainted junction gaps.
For a continuous mission, the summary reports whole-route maximum speed and
separate maximum speed during the initial red approach. The fixed-red case has
only the latter. Recorded single runs at requested 4 and 6 m/s passed for the
straight loop, fixed-red stop, and continuous right mission after route-length
braking and straight-loop bend limiting. Achieved straight-loop maxima were
3.321 and 4.921 m/s; the 6 m/s fixed-red approach achieved only 2.535 m/s.
These are controller and scene checks, not search-method comparisons.

The fixed sudden-pedestrian sweep in
`scripts/run_pedestrian_sweep.py` varies the sudden-pedestrian trigger
distance and stores each run's YAML, seed, raw safety JSON, JSON summary, and
CSV. Its predefined exploratory label is collision or measured actor-center
distance below 3.0 m. The current scenario draws no random values, so the
seed is recorded but has no behavioral effect. Neither validation runner
measures a true simulator real-time factor.

The separate `config/unsignalized_validation.yaml` and
`scripts/run_unsignalized_validation.py` define three controlled scene checks:
a crossing pedestrian, a pedestrian waiting for the vehicle, and an empty
crossing. All require a measured stop
before the same painted line, a fresh Gazebo actor check at entry, route
completion, and no pedestrian contact. The crossing-first case additionally
requires an active-phase stop and actor clearance beyond the road edge. The
vehicle-first case requires the actor to remain at the curb until the vehicle
rear clears the painted crossing, followed by a completed crossing. The
vehicle decision comes from camera and LiDAR; the actor checks are independent
simulator-truth acceptance measurements. Requested ego speed, trigger mode, and
walking speed are configuration values; the runner retains generated YAML,
raw outcomes, seed, wall duration, and Gazebo real-time-factor samples only
when `--save` or `--output-dir` is requested. Default runs use temporary
files and print a brief result. This
is environment and controller validation, not a Random/Adaptive search trial.
These cases confirm a limited sensor-driven behavior in the fixed scene;
they do not measure camera or LiDAR precision and recall across varied
objects or lighting. See the [stored sensor-decision results](validation/sensor_decisions_20261107/summary.json).

The separate measured comparison is implemented by
`scripts/run_risk_exploration.py` and `config/risk_exploration.yaml`. The
configuration fixes three parameter ranges, a crossing position, a collision
or actor-center distance risk criterion, two selection seeds, and four runs
per method per seed. Both selectors begin at the same center point. Random
uses seeded continuous uniform draws; Adaptive divides a measured region
into eight cells and gives priority to children of collision or smaller
clearance. Each run starts a fresh Gazebo process and saves its exact scenario
YAML, launch log, raw safety JSON, seed, selected point, selection order,
classification, wall time, and Gazebo real-time-factor samples. A missing
measurement remains `unknown` and
consumes a run budget. This is an executable small-budget demonstration, not
evidence of which method is generally better. The Adaptive tie order is
deterministic; the current scenario seed affects selection only for Random.
The real-time-factor median is a per-run simulator performance diagnostic,
not a risk score. The first 16-run comparison predates its collection; the
sensor-equipped repeat collected it for every run. See
[validation/results.md](validation/results.md).

Possible result fields include `scenario_id`, `case`, `seed`,
`route_completed`, `stop_line_violation`, `collision`,
`min_distance_m`, `min_ttc_s`, `camera_available`,
`lidar_available`, `real_time_factor`, and `result`.
The existing minimum distance measures actor centers, and existing TTC uses
line-of-sight closing speed; preserve those definitions in results.

These tests validate behavior in a defined simulator scene. They do not
estimate real-world accident probability or real-vehicle sensor performance.

## Small implemented comparison and planned larger study

The implemented small comparison is Random Scenario Sampling versus
Risk-Guided Adaptive Grid Refinement. It uses one sudden-pedestrian scenario
space whose current
YAML already exposes the following tunable values:

```text
S = (ego_speed, trigger_distance, pedestrian_speed)
```

Keep the crossing point (`pedestrian_spawn_distance`) fixed for the first
comparison so the physical road geometry is unchanged. The trigger distance
controls when the pedestrian enters relative to the ego's approach. Define
parameter ranges and a risk criterion before running the comparison. Collision
and measured actor-center minimum separation are primary candidates. The
existing TTC is a line-of-sight value, not a path-intersection predictor, so report it as a
separate diagnostic rather than an unqualified danger score.

The current waypoint controller does not react to pedestrian observations.
Initial search results therefore describe the risk of this fixed controller
under the configured pedestrian conditions, not pedestrian-aware avoidance.

The fixed sweep validates the scene and measurement pipeline. The new
comparison records risky conditions discovered per run and the first risky
run under equal budgets, ranges, controller, environment, metrics, and
initialization. Larger budgets and independent scenario variation are needed
before an efficiency claim; the present pedestrian scenario has no random
draw and the default budget is only four runs per method and seed.

### Planned live web dashboard

The [revised dashboard plan](research-dashboard-plan.md) makes replay depend
on time-stamped recorded camera frames and telemetry, adds local condition
setting and opt-in persistence, and keeps the browser separate from risk
calculation. The earlier display requirements below remain useful but are not
yet implemented.

The search backend is implemented. Runs may look similar in Gazebo while search
covers different parameter combinations. A web dashboard is requested for the
simulation demonstration; it has not yet been implemented. It should show the
simulator beside live measurements and the saved result of each run.

The initial display should show:

- Ego speed measured from `/safe_drive/ego/odom`, in m/s and km/h (multiply
  m/s by 3.6). Label it as measured speed, separate from requested speed.
- The published `/safe_drive/safety/ttc` value in seconds, with a clear
  unavailable state for NaN or when the safety monitor is not running. This
  is line-of-sight TTC, not a path-intersection prediction.
- `/safe_drive/vehicle_signal/state` when the signal scene is active, plus
  the latest saved route, stop, contact, and minimum-distance outcomes.

Later scenario-search views may include:

- A grid heatmap of two selected scenario parameters, with the third fixed or
  filtered. Distinguish untested cells from measured cells and display the
  recorded outcome or risk score for each visited cell.
- A history of measured TTC over simulation time, leaving gaps when it is
  undefined instead of drawing invented values.
- The cumulative count of scenarios meeting a risk threshold defined before
  the run, alongside completed runs and the total search budget.

Each update must come from a saved or streamed run record containing the
configuration, seed, timestamp, raw TTC and collision measurements, and
derived outcome. The search backend computes metrics and risk; the dashboard
only displays them. Plotly or Streamlit are possible implementation choices
after the repeatable validation and search backend exist. A saved-run replay
can support a reliable demo, but it must be labeled as replay rather than live
simulation.

## Sensor-based risk search (in progress, 2026-11-17)

`scripts/run_risk_search.py` compares Random sampling, Adaptive Grid
Refinement and a reference grid under one configuration file:

- `config/risk_search_occluded.yaml`: pedestrian behind a stopped van at the
  outer crossing; the ego decides from camera and LiDAR. Variables: requested
  ego speed, the ego distance at which the pedestrian starts walking, and the
  gap between the van's rear and the crosswalk. LiDAR noise and seeded scan
  dropout are fixed, so repeated conditions can differ.
- `config/risk_search_dilemma.yaml`: the central signal turns yellow at a
  chosen distance; variables are requested speed, onset distance and yellow
  duration; a pedestrian starts on WALK after the all-red interval.

Every selected condition starts a fresh Gazebo process; risk comes from the
independent monitors (collision, ego-pedestrian centre distance below a
threshold, and for the dilemma family a red-light violation). Both search
methods are scored on the same evaluation grid as cumulative unique risky
cells per run. Bounds and thresholds are provisional until a pilot sweep and
are frozen before the comparison; no comparison result exists yet.


### Frozen comparison settings (2026-11-18)

Pilot sweeps (`data/experiments/pilot_*`, 4 cells per variable, 64 runs each)
were used only to choose ranges; they are not part of the comparison.

| Family | Ranges | Pilot basis | Config SHA-256 |
| --- | --- | --- | --- |
| occluded_crossing | speed 1.0-3.5 m/s, pedestrian start 8-20 m, van gap 0-3 m; pedestrian 1.0 m/s; LiDAR noise 0.02 m, scan drop 0.1 | pilot_occluded_v2: 16/64 risky, rising with speed and smaller gap | `3ea2430b…aa2ee08a` |
| yellow_dilemma | speed 2.5-6.0 m/s, yellow onset 1-7 m before the line, yellow 1-4 s | pilot_dilemma: 8/61 valid runs risky, all at onset ~3.4 m and >= 3.5 m/s; onset >= 8 m always stopped | `9ad9c021…5e885` |

Risk rule, fixed before the runs: collision, or ego-pedestrian centre distance
below 2.5 m, or (dilemma) a red-light violation. Evaluation grid: 5 cells per
variable. Budget: 50 runs per method per seed, seeds 11, 23 and 37, giving
600 runs. `scripts/run_main_experiments.sh` runs them, interleaving families
by seed; results go to `data/experiments/main_*`. Status: started
2026-11-18 04:02, in progress; no comparison result is reported yet.

### Main comparison result (2026-11-18)

The 600 runs finished at 09:19. Details, figures and per-seed counts are in
`docs/validation/main_experiment_20261118/README.md`.

| Family | Random | Adaptive |
| --- | --- | --- |
| yellow_dilemma | 23.0 ± 2.0 | 17.7 ± 0.6 |
| occluded_crossing | 11.0 ± 1.7 | 10.3 ± 1.5 |

Values are unique risky cells after 50 runs, mean ± sd over seeds 11/23/37,
on the 5×5×5 evaluation grid.

- **Outcome:** Adaptive did not find more risky cells than Random under the pre-declared metric.
  - Yellow dilemma: Random found more for every seed.
  - Occluded crossing: the two methods overlap.
- **Descriptive measure:** Adaptive put more of its runs in risky conditions.
  - Yellow: 134/150 vs 76/150. Occluded: 74/150 vs 34/150.
  - However, it visited fewer evaluation cells: 20 vs about 43 (yellow) and about 26 vs about 43 (occluded).
- **Invalid runs:** 14 runs ended in a `gzserver` segfault and count against the budget.

### Collision type in the main comparison (post-hoc, 2026-11-19)

Every stored collision was replayed to measure ego speed at first contact
(`docs/validation/collision_scene_20261118/`). `scripts/summarize_contact_audit.py`
joins those replays with `runs.csv`. An `impact` is a contact at 1.0 m/s or
more; a `stopped_contact` is a slower contact.

| Family | Method | Stored collisions | Impact | Stopped contact | Not reproduced |
| --- | --- | --- | --- | --- | --- |
| yellow_dilemma | Random | 33 | 33 | 0 | 0 |
| yellow_dilemma | Adaptive | 111 | 111 | 0 | 0 |
| occluded_crossing | Random | 32 | 0 | 32 | 0 |
| occluded_crossing | Adaptive | 73 | 0 | 72 | 1 |

Source: `docs/validation/collision_scene_20261118/contact_types.json`.

- **Occluded collisions are all stopped-car contacts.** The ego had braked to rest and the
  non-reactive pedestrian walked into it.
- **The risk metric is unaffected.** Every such run also has a centre distance below the
  2.5 m risk threshold, so its `risky` label and the risk-cell counts would be the same
  without the collision term.
- **This is a descriptive breakdown**, defined after the runs. The pre-declared risk
  criterion is unchanged.

### Runner changes after the main comparison (2026-11-22)

These apply to new runs only. The stored main comparison was produced without them.

- **Crash retry.** `run_risk_search.py --crash-retries N` (default 1) reruns a point
  with the same run seed when Gazebo produced no result, for example after a
  `gzserver` segfault.
  - The failed attempt is kept as `run_XXX_failed_attemptK/`, and the row records `attempts`.
  - A retry does not consume budget, and a scene outcome such as `NO_YELLOW` is never retried.
  - `--crash-retries 0` restores the old behaviour.
- **Contact speed in rows.** Rows now carry `ego_speed_at_first_contact_mps` and the
  descriptive `contact_type`. `summary.json` counts `retried_runs` and
  `collision_contact_types`. Classification is unchanged.
