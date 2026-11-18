# Sensor-based risk exploration and local dashboard plan

**Status: proposed implementation design, not an implemented dashboard or
new search result.** This plan supersedes the earlier idea of adding a web
display to the existing pedestrian-unaware search loop. The existing ROS 2 /
Gazebo validation runs and historical search results remain evidence of their
recorded configurations only.

## Research question

**Under the same simulation budget, does adaptive scenario selection find more
distinct risky conditions than random selection when the ego vehicle responds
to camera and LiDAR observations?**

Proposed presentation title: *Sensor-Based Autonomous Driving Risk-Boundary
Exploration with Random and Adaptive Scenario Selection*.

Keep one east-side unsignalized crossing, one route, one vehicle model, and one
sensor-based controller fixed within each comparison. The three initial
continuous variables are measured/requested ego speed, pedestrian entry
trigger distance, and pedestrian walking speed. The crossing position, camera
and LiDAR settings, route, and risk thresholds are held fixed. The same
selection seeds, run budget, and validation rules apply to both methods.
Signal-camera recognition is an integrated demonstration and separate
validation case; mixing signal and unsignalized scenes in one search result
would make the comparison hard to interpret.

The current `scripts/run_risk_exploration.py` uses `scenario.launch.py` with a
pedestrian-unaware controller. Its sensor-equipped runs do not test
sensor-based avoidance. The new experiment runner must use the verified
`unsignalized_right_turn.launch.py sensor_decision:=true` path or a small shared
launch that preserves exactly that controller and scene. Do not relabel old
results as the new study.

## Experiment protocol

1. Run a separate pilot to locate a range containing both safe and risky
   outcomes. The previous eight-run budget per method found risk in most
   selected conditions, which leaves little room to compare discovery.
2. Before final comparison, freeze parameter bounds, risk thresholds,
   controller version, scenario model, fixed route, and unique-cell grid.
3. Run Random and Adaptive with equal budgets for each selection seed. Count
   invalid or timed-out attempts against the budget and report them. Give
   Adaptive a documented seeded tie-break rule; its current fixed tie order
   otherwise repeats the same samples for every seed. Count the shared
   initial center evaluation in both budgets.
4. Classify risk independently from Gazebo contact and measured body-surface
   clearance. The proposed primary binary criterion is contact or a body
   clearance below a preregistered threshold. Keep actor-center distance and
   line-of-sight TTC as raw secondary metrics. Do not tune the threshold after
   looking at final comparison outcomes.
5. Report cumulative **unique risky parameter cells** by run index, first
   risky run, total contact cases, and uncertainty across seeds. Define cell
   edges before testing. Counting distinct floating-point samples as distinct
   discoveries is not meaningful when every draw is numerically unique.
6. Record detection delay (first sensor warning minus actual pedestrian entry
   time), brake onset, measured speed, minimum body clearance, contact,
   route outcome, and real-time factor. Ground truth is for validation and
   scoring, never for sensor-mode driving decisions.

Start with this one scenario family. An occluder or sensor-delay condition can
be added only after the baseline comparison is repeatable, then treated as a
new predefined experiment rather than silently mixed into its results.
Radar is not currently implemented. It is optional and must be identified as
a physical simulated sensor or a labeled approximation before being included
in a study or title.

## Local web application

The web application runs on the same computer as Gazebo and listens on
`127.0.0.1`. A hosted static website cannot directly control the local ROS 2
graph. The backend owns one simulation process group at a time, validates
forms against a versioned YAML schema, invokes the shared runner, and stops
children cleanly on cancel or timeout. It does not accept arbitrary commands,
launch files, or output paths from the browser. The browser never computes
safety or risk values; it displays ROS measurements and backend results.

```mermaid
flowchart LR
    UI[Local web UI] -->|validated conditions| API[Local experiment API]
    API --> RUN[Shared experiment runner]
    RUN --> SIM[Gazebo + ROS sensor controller]
    SIM --> REC[Timestamped recorder]
    SIM --> MON[Independent safety monitors]
    REC --> BUNDLE[Opt-in replay bundle]
    MON --> BUNDLE
    BUNDLE --> UI
```

| Screen | User action and evidence |
| --- | --- |
| **Configure** | Select pedestrian behavior and bounded speeds/trigger, seed, budget, search method, and opt-in **Save results**. Show the fixed route and preregistered risk rule before launch. |
| **Live run** | Show actual camera frames beside a top-down road view derived from measured poses. Display requested and measured speed separately, sensor observation, vehicle command, signal state when relevant, contact, and simulation progress. |
| **Compare** | Show Random and Adaptive with identical budget/seed groups, visited parameter cells, cumulative unique risky cells, invalid attempts, and raw per-run outcomes. Untested cells stay visibly untested. |
| **Replay** | Scrub a recorded timeline with synchronized camera frame, ego/pedestrian poses, speed, line-of-sight TTC, sensor warning, brake onset, and contact marker. Offer 0.25× speed and synchronized safe/risky case comparison. |
| **Evidence** | Open the exact YAML, seed, world/controller hashes, event log, measured JSON, and media. Export one evidence bundle for a presentation or review. |

The Configure screen may offer several behaviors for individual demonstrations,
but a Random/Adaptive comparison locks one behavior, route, controller, and
sensor configuration for the whole batch. Changing any of them starts a
separate comparison group.

The header must label **LIVE**, **RECORDED REPLAY**, or **SUMMARY ONLY**.
Show TTC as `—` when undefined or unavailable; do not turn NaN into zero.
Label current TTC as *line-of-sight TTC*, and show speed in m/s with a
calculated km/h display. Show measured values with units and simulation time.

Default runs are temporary, matching the existing CLI preference. A run
remains replayable in the current server session; clicking **Save** persists
its metadata and replay bundle. **Delete run** removes one saved bundle;
**Clear saved runs** removes saved dashboard records and their media, not
repository validation evidence. List and delete operations work without
starting Gazebo. A saved record contains a schema version so later UI changes
cannot silently reinterpret old measurements.

### Replay data contract

Existing summary JSON and 1 Hz route traces cannot reconstruct a full
accident scene or camera view. Add a per-run recorder before implementing the
Replay screen. It should write:

- `manifest.json`: run ID, exact conditions, seed, selector/index, risk rule,
  ROS/Gazebo versions, world/controller hashes, timestamps, outcome, and media
  availability.
- `trace.jsonl`: simulation-stamped samples at a fixed documented rate (target
  10 Hz) for ego and pedestrian poses, measured/commanded speed, camera/LiDAR
  observation, actual signal/scenario state for evaluation, raw TTC or null,
  body clearance, and contact events. Mark missing data explicitly.
- Time-stamped camera frames at a bounded rate, plus a compact LiDAR view or
  scan samples around the conflict window. Retain raw ROS topics via rosbag
  only if storage and replay performance are acceptable.
- Event markers for pedestrian entry, first sensor detection, first brake,
  full stop, minimum clearance, contact, and outcome finalization.

Browser replay uses **recorded observations**, not a fabricated collision
animation. A separate **Rerun in Gazebo** action may launch the saved YAML,
but it must be labeled as a new execution because simulator timing can differ.
Older runs without frames are labeled **SUMMARY ONLY**.

## Visual quality and presentation

Use three replay cards from the same road and route: safe stop, close pass,
and contact. For the contact case, freeze at the first measured contact and
highlight the actual overlapping collision geometry, measured gap, and event
time. The existing pose-driven pedestrian has no impact-force response. It
now has a walking actor appearance (2026-11-17), but the visible gap at first
contact still needs GUI review before the replay is suitable as an accident
demonstration. Do not simulate injury or vehicle deformation
that the physics model did not produce.

For a presentation, add a full-screen view with a legible event timeline,
one-line explanation of why the case was marked risky, and a link from each
heatmap cell to its exact replay and input YAML. A short synchronized safe /
risky comparison communicates the research result more clearly than a long
drive through a decorative map.

## Implementation order and acceptance

1. **Measured sensor-loop runner:** use the sensor controller on the fixed
   crossing, preserve all old launch paths, and verify at least safe and
   conflict conditions. Record detection and brake timing; add body-surface
   clearance as an independent metric.
2. **Predeclared comparison:** pilot, freeze bounds and risk rule, then run
   equal budgets and multiple seeds. Save every valid, invalid, and interrupted
   attempt. Do not claim an adaptive advantage unless the measured comparison
   supports it.
3. **Recorder and replay contract:** capture actual camera/telemetry at the
   same simulation timestamps; verify pause, scrub, contact frame, and
   missing-TTC behavior from a saved run.
4. **Local web control:** connect bounded forms to the same runner; show
   live state, results, saved-run list, delete, comparison, and replay. Test
   cancellation and simulator cleanup before GUI demonstration.
5. **Presentation finish:** pedestrian animation/collision alignment,
   full-screen layout, evidence export, and one rehearsed safe/risky/contact
   sequence. Assess optional radar only after these gates pass.

At each milestone, `README.md` and the development log must distinguish
implemented, headless-verified, GUI-reviewed, and planned features.
