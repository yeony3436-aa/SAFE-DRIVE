# SAFE-Drive

ROS 2 Humble and Gazebo Classic 11 project for autonomous-driving risk-scenario
exploration. The first implementation phase builds and validates a repeatable
traffic simulation. The current scenes include a Prius visual model, road and
crossing, timed vehicle and pedestrian signals, mapped routes, and a separate
distance-triggered pedestrian scenario. A small measured Random/Adaptive
scenario-selection loop and forward camera and planar LiDAR are implemented.

## Build

```bash
cd /home/suyeon/workspace/SAFE_DRIVE/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Run one launch at a time from a shell with the workspace sourced:

The simulator now stops at startup with a clear error if an earlier Gazebo
server still owns `GAZEBO_MASTER_URI` (port 11345 by default). A stale server
can show an old world or vehicle even when a new `ros2 launch` command is run.
Close the previous Gazebo run before retrying; `ss -ltnp '( sport = :11345 )'`
identifies the server using the default port.
The GUI opens after the ego model has spawned so its camera can acquire the
vehicle. Closing the Gazebo window also stops the launched server.

| Check | Command |
| --- | --- |
| Straight route and destination stop | `ros2 launch safe_drive_bringup vehicle.launch.py` |
| Pedestrian crossing and live safety result | `ros2 launch safe_drive_bringup scenario.launch.py` |
| Timed signal and right-turn return route | `ros2 launch safe_drive_bringup signal_intersection.launch.py` |
| Connected road, left-turn return route | `ros2 launch safe_drive_bringup signal_intersection.launch.py spawn_x:=-30 route_config:=connected_left_loop.yaml` |
| Connected road, straight-through return route | `ros2 launch safe_drive_bringup signal_intersection.launch.py spawn_x:=-30 route_config:=connected_straight_loop.yaml` |
| Unsignalized right turn with mandatory stop and pedestrian check | `ros2 launch safe_drive_bringup unsignalized_right_turn.launch.py` |
| Fixed red stop with JSON result | `ros2 launch safe_drive_bringup signal_intersection.launch.py fixed_state:=RED spawn_x:=-30 route_config:=fast_straight.yaml monitor_red_stop:=true red_result_file:=/tmp/red_stop.json` |
| Fixed green right-turn return route | `ros2 launch safe_drive_bringup signal_intersection.launch.py fixed_state:=GREEN result_file:=/tmp/right_loop.json` |
| Fixed green left-turn return route | `ros2 launch safe_drive_bringup signal_intersection.launch.py fixed_state:=GREEN spawn_x:=-30 route_config:=connected_left_loop.yaml result_file:=/tmp/left_loop.json` |
| High-speed run on the separate straight road | `ros2 launch safe_drive_bringup signal_intersection.launch.py fixed_state:=GREEN route_config:=straight_track.yaml spawn_x:=-230 spawn_y:=-101.75 result_file:=/tmp/straight_track.json` |
| Signal-coordinated pedestrian and red stop | `ros2 launch safe_drive_bringup signal_intersection.launch.py fixed_state:=RED spawn_x:=-30 pedestrian:=true route_config:=fast_straight.yaml` |
| Pedestrian crossing, then green-signal departure | `ros2 launch safe_drive_bringup signal_intersection.launch.py spawn_x:=-30 pedestrian:=true route_config:=fast_straight.yaml` |
| Integrated course: straight, turns, signal, crossing, curve | `ros2 launch safe_drive_bringup full_course.launch.py` |
| Pedestrian hidden by a stopped van | `ros2 launch safe_drive_bringup unsignalized_right_turn.launch.py sensor_decision:=true pedestrian_direction:=southbound scenario_config:=$(ros2 pkg prefix safe_drive_scenario)/share/safe_drive_scenario/config/unsignalized_crossing_occluded.yaml` |
| Yellow-light dilemma (yellow 6 m before the line) | `ros2 launch safe_drive_bringup signal_intersection.launch.py spawn_x:=-38 route_config:=fast_straight.yaml yellow_policy:=dilemma yellow_trigger_distance:=6` |
| Gentle bend | `ros2 launch safe_drive_bringup curve_course.launch.py result_file:=/tmp/curve.json` |

Since 2026-11-17 every signal and unsignalized scene opens the same dressed
map, `connected_road.world`. It has two areas: a road grid with the signal at
its centre, and a separate 390 m straight road at `y=-100 m` joined to the
grid by the central road. The signal launch now starts at `x=-27 m` on the
grid's right-turn return route (`connected_right_loop.yaml`); `spawn_x`,
`spawn_y` and `route_config` override this. `fast_straight.yaml` crosses the
signal and ends at `x=30 m`, and high-speed runs use `straight_track.yaml` on
the straight road. `right_turn.yaml` and `left_turn.yaml` were tuned for the
old 390 m approach and are used only with that world. The previous 390 m single-road world, `signal_intersection.world`,
remains the generator source and can be opened with
`world_file:=signal_intersection.world`. Results recorded before this date
used that world and are not directly comparable.

Risk search and results dashboard: the main Random vs Adaptive comparison
(600 runs, 2026-11-18) is complete. Results are in
`docs/validation/main_experiment_20261118/README.md`. Run a configured
comparison from the sourced `ros2_ws` shell, then browse stored results
locally. The dashboard opens on the main experiment and shows only stored
monitor results.

```bash
python3 ../scripts/run_risk_search.py --config ../config/risk_search_occluded.yaml \
  --output-dir ../data/experiments/occluded_01
python3 ../dashboard/server.py   # http://127.0.0.1:8765
```

Presentation scenes launch with one command from the sourced `ros2_ws` shell.
Scene parameters are frozen in `config/demo/scenes.yaml`, and results go to
`data/demo/<scene>/`:

```bash
python3 ../scripts/run_demo.py --list
python3 ../scripts/run_demo.py dilemma_collision
```

The collision scenes use the demo-only `stop_on_contact:=true`, so the ego
holds after contact. Measurements before contact match the stored pilot run.

To rerun a connected-scene check from the sourced `ros2_ws` shell, use a new
output directory for each invocation:

```bash
python3 ../scripts/run_connected_validation.py --case red_crossing \
  --output-dir /tmp/safe_drive_connected_check_01
```

Cases are defined in `config/connected_validation.yaml`. Omit `--case` to run
all six cases sequentially, each in a fresh Gazebo process. The runner saves
raw results, a launch log,
settings, input-file hashes, Git revision, and `summary.json`. It exits
nonzero for a failed case. The right loop now starts and returns near
`(-27,-1.75) m`; its 1.2 m/s configured run passed twice after a curve
tracking correction. This runner validates
the scene and does not implement risk-scenario search.

The `continuous_right` case is one uninterrupted drive with a cycling signal:
the ego stops on red while a pedestrian crosses, proceeds on green, turns
right, and completes the connected return route. Run it alone with
`--case continuous_right`, or watch it in Gazebo with:

```bash
ros2 launch safe_drive_bringup signal_intersection.launch.py \
  spawn_x:=-16 \
  route_config:=connected_right_loop.yaml pedestrian:=true \
  monitor_red_stop:=true
```

This is a safe baseline; the pedestrian clears the crossing before the car
continues. The continuous mission currently has one controlled intersection
and the `continuous_late_crossing` case separately triggers a pedestrian
against DONT_WALK after the vehicle begins moving on green. That case ends
after the crossing outcome is measured; a recorded collision is a valid risk
outcome, not a safe-driving pass or a completed return route.

To repeat that late-crossing event across requested speeds and pedestrian
entry distances, run this from a sourced `ros2_ws` shell:

```bash
python3 ../scripts/run_late_crossing_sweep.py \
  --output-dir /tmp/safe_drive_late_crossing_matrix_01
```

The matrix command runs headless by default. To watch **one** condition in
the Gazebo window, use a new output directory and add `--gui`:

```bash
python3 ../scripts/run_late_crossing_sweep.py --gui \
  --speed 1.2 --distance 2.0 \
  --output-dir /tmp/safe_drive_late_preview_01
```

The window opens after the ego spawns and closes when that case is measured.
`Ctrl+C` stops the current case and the entire matrix, while retaining a
partial summary. The output directory must be new for each invocation.
Close any earlier Gazebo run using the same master port before starting this
preview; a port conflict is reported directly in the terminal.

`config/late_crossing_sweep.yaml` defines the small 2×3 matrix. Each fresh
Gazebo run saves its route and crossing variants, actual ego speed at entry,
stop gap, contact, minimum actor-center distance, painted-line overlap, and
a separate event-valid/risk label in JSON and CSV. This deterministic matrix
has one run per condition and does not establish a real-world risk rate.
The late-entry 2 m case deliberately creates a close pedestrian conflict;
the current follower does not avoid the pedestrian. Gazebo contact is recorded
as a risk event. The pose-driven pedestrian now has contact force disabled so
it cannot push the ego sideways, but the scene does not model realistic impact
physics or injury. Earlier late-crossing matrix measurements used the old
contact response and should be treated as a separate simulator configuration.

For the focused visual demonstration, use the configured braking and contact
cutoff cases from a sourced `ros2_ws` shell. Use a fresh output directory each
time, and set a free `GAZEBO_MASTER_URI` if the default port is occupied:

```bash
python3 ../scripts/run_connected_validation.py --gui \
  --config ../config/quality_demo.yaml --case brake_before_crossing \
  --output-dir /tmp/safe_drive_brake_demo_01
python3 ../scripts/run_connected_validation.py --gui \
  --config ../config/quality_demo.yaml --case contact_cut \
  --output-dir /tmp/safe_drive_contact_demo_01
```

The first case applies a scenario-state-based crossing stop and checks measured
front gap and speed. The second ends when contact is detected so the actor does
not continue walking through the ego. This demonstration controller uses the
scenario state and configured crossing position, not camera or LiDAR perception.
The contact demo uses a narrower collision proxy than the experiment matrix.
User GUI review found the visible contact gap and the pedestrian-stop scene
unsuitable for presentation. The pedestrian is now a skinned walking actor
(2026-11-17), but the contact gap and external-view staging still need GUI
review. Keep both
as measurement/debug cases until that review passes.

To vary requested route speed and retain independent route or red-stop
measurements, run a selected case and speed from a sourced workspace:

```bash
python3 ../scripts/run_speed_validation.py --case green_right \
  --speed 1.2 --speed 1.6 --output-dir /tmp/safe_drive_speed_check_01
```

The full low-speed case list is in `config/speed_validation.yaml`. Each run
uses a fresh Gazebo process and saves its generated route YAML, actual maximum
speed, raw result, and JSON/CSV summary. The 1.75 m route-corridor check and
the connected road's painted-centerline/lane-edge check are separate results.
The latter checks chassis corners on painted straight arms; unpainted junctions
are outside its scope. A speed request is not proof of the speed reached.
For a faster connected-map check, select `green_straight`, `red_crossing`, or
`continuous_right` with `--speed 4.0` or `--speed 6.0` and a new output path.
The straight-loop controller now brakes using the remaining route distance
and limits bend speed. In the stored single-run 6.0 m/s requests, the straight
loop reached 4.921 m/s and the continuous right mission reached 4.674 m/s;
both passed their route and painted-line checks. The fixed-red approach reached
only 2.535 m/s before stopping, so it does not validate a 6 m/s red approach.
`continuous_right` records both whole-route maximum speed and red-approach
maximum speed. See [measured speed results](docs/validation/results.md).

To repeat two configured sudden-pedestrian conditions twice each and save
the measured outcomes and predefined risk labels:

```bash
python3 ../scripts/run_pedestrian_sweep.py --repeats 2 \
  --output-dir /tmp/safe_drive_pedestrian_sweep_01
```

The conditions and 3.0 m actor-center threshold are in
`config/pedestrian_sweep.yaml`. The current seed is recorded, but the scenario
has no random draw. This fixed sweep does not compare search methods.

To run the measured search-method comparison with equal budgets, use a fresh
output directory:

```bash
python3 ../scripts/run_risk_exploration.py \
  --output-dir /tmp/safe_drive_risk_exploration_01
```

`config/risk_exploration.yaml` fixes the parameter ranges, risk rule, seeds,
and four runs per method and seed. Each run saves its generated scenario,
launch log, raw safety result, and record; `summary.json` and `runs.csv`
compare the measured outcomes. The first center point is shared. Random uses
a seeded uniform draw for later points; Adaptive subdivides measured regions
into octants and prioritizes collision or smaller clearance. The scenario
itself makes no random draw, and Adaptive currently uses deterministic tie
order. This small default budget is a functional demonstration, not a
performance claim.
The proposed next study connects this comparison to the sensor-based
crossing controller and adds a local condition-setting and recorded-replay
dashboard. See the [research and dashboard plan](docs/research-dashboard-plan.md).
The current search results are for the original pedestrian-unaware controller.

To validate actual camera and LiDAR messages against the roadside bollard:

```bash
python3 ../scripts/validate_sensors.py \
  --output-dir /tmp/safe_drive_sensors_01
```

See [sensor topics, frames, rates, and sample](docs/sensors.md).

Add `gui:=false` to a launch for a headless run. The intersection route monitor
writes JSON after the vehicle settles at the goal; its default path is
`/tmp/safe_drive_route_result.json`. The bend uses
`/tmp/safe_drive_curve_result.json` by default. A fixed red run writes a
separate stop-line result to `red_result_file` after the vehicle holds still
near the line for five simulated seconds. It does not produce a completed
route result.
The connected road joins the central signalized intersection to an outer grid;
all four approaches reconnect. Its return routes are initial map-validation
routes. The westbound lane has a stop line and a matching signal face, but
only the original eastbound central approach has stop/go controller logic.
Use `fixed_state:=GREEN` to isolate steering during a route check. Geometry and
verification status are in [road layout](docs/road-layout.md). All three
configured loops returned to their starts in headless Gazebo runs. The first
right loop exceeded the strict lane-corridor criterion; its revised route
passed at configured 1.2 and 1.6 m/s with curve-aware speed limiting. A later
painted-line check found a right-turn edge overlap; the first-turn radius was
adjusted to 4.0 m and separate 1.2 and 1.6 m/s runs then passed both checks.
The painted-line result covers marked straight arms, not unmarked junctions.
For a shorter single-movement check, pass `--case green_left`,
`--case green_straight`, or `--case green_right` to the same runner. The
`red_crossing` case checks fixed-red stopping and the configured crossing
separately.
The `grand_tour` case joins the left, straight, and right central movements
with a southeast loop in one continuous waypoint mission. It starts at
`(-30,-1.75) m`, visits the vicinity of all nine grid junctions, and returns
to that same point. One fixed-GREEN headless run passed with a 0.148 m final
goal distance and no measured painted-line overlap. Run it from a sourced
`ros2_ws` shell with
`python3 ../scripts/run_connected_validation.py --gui --case grand_tour
--timeout-wall 1800 --output-dir /tmp/safe_drive_grand_tour_gui`. The vehicle uses a fixed GREEN
central light in this steering check. Check the saved `summary.json`,
`route.json`, and `lane_lines.json` before using footage as validation; the
full-route and painted-line acceptance results are documented in
[validation results](docs/validation/results.md).
The separate unsignalized right-turn launch starts at `x=10 m` and uses the
east-side crossing at `x=27 m`, with a painted yield line at `x=22.75 m`.
The ego makes a measured stop before the line in all three configured
conditions. The validation runner now selects camera and LiDAR crossing
judgment. A waiting pedestrian remains at the curb until the rear of the
vehicle clears the painted crossing, then walks across. Independent monitors
still use Gazebo truth to check entry, completion, and contact.
The launch saves independent route and yield-stop JSON; the pedestrian case
also saves ground-truth safety JSON.

From a sourced `ros2_ws` shell, run a case without keeping its records:

```bash
python3 ../scripts/run_unsignalized_validation.py --gui \
  --case pedestrian_crossing
python3 ../scripts/run_unsignalized_validation.py --gui \
  --case empty_crossing
python3 ../scripts/run_unsignalized_validation.py --gui \
  --case pedestrian_waiting
```

Three release modes decide when the ego enters after its stop: wait for a
pedestrian walking away to cross the whole road (`pedestrian_crossing`),
enter once that pedestrian has left the ego lane (`lane_clear_crossing`), or
wait for a pedestrian walking toward the ego lane until it has passed through
(`approaching_crossing`). Run them with `--case` as above, or launch directly:

```bash
ros2 launch safe_drive_bringup unsignalized_right_turn.launch.py
ros2 launch safe_drive_bringup unsignalized_right_turn.launch.py \
  yield_release:=lane_clear
ros2 launch safe_drive_bringup unsignalized_right_turn.launch.py \
  yield_release:=lane_clear pedestrian_direction:=southbound
```

Add `sensor_decision:=true` to any of these to make the vehicle decide from
camera and LiDAR instead of Gazebo model states. The pedestrian walks along the
sidewalk and turns into the crossing without waiting for the vehicle.

See [crossing release modes](docs/scenarios.md#crossing-release-modes-implemented-2026-11-17)
and the [stored results](docs/validation/crossing_release_modes_20261117/summary_modes.json).

The runner prints the stop, entry, contact, and route result. It removes its
temporary result files after the run. To keep a run in the local SQLite
database, add `--save` to either command. The database is
`data/unsignalized_runs.sqlite3` and is ignored by Git. Manage saved records
without launching Gazebo:

```bash
python3 ../scripts/run_unsignalized_validation.py --list-saved
python3 ../scripts/run_unsignalized_validation.py --clear-db
```

`--clear-db` removes saved database rows only. An explicit `--output-dir`
keeps detailed files separately; reusing that directory creates an automatic
run subdirectory, so no numbered names are needed. The delete command does
not remove those separately exported files or earlier `/tmp` folders.

`config/unsignalized_validation.yaml` defines `pedestrian_crossing`,
`pedestrian_waiting`, and `empty_crossing`, requested speed, pedestrian
trigger and walking speed,
the clearance threshold, and acceptance limits. The pedestrian trigger must
start before the mandatory stop (at least 8 m in this scene). Use `--case empty_crossing`
or `--case pedestrian_crossing` to run one case; add `--gui` to watch it.
`--save` stores the exact route YAML, optional pedestrian YAML, launch log,
raw measured JSON, configuration, and seed in SQLite. Headless safety
measurements do not certify visual quality.
See the [three sensor-decision results](docs/validation/sensor_decisions_20261107/summary.json).
The original model-state version remains available by launching
`unsignalized_right_turn.launch.py sensor_decision:=false`.
At the central signal, add `signal_source:=camera` to
`signal_intersection.launch.py`; the vehicle then uses image color rather
than the ROS ground-truth signal state. The
[camera red and green results](docs/sensors.md) and scene-specific limits are
documented separately.
With `pedestrian:=true`, the fixed-red integration also saves crossing and
ground-truth safety JSON to `/tmp/safe_drive_signal_crossing.json` and
`/tmp/safe_drive_signal_safety.json`. The pedestrian starts on the pedestrian
`WALK` topic, while the car stops on the vehicle `RED` topic.
With `fixed_state:=RED`, the light never turns green, so the car stays stopped
after the pedestrian finishes. Omit `fixed_state` for a timed RED-to-GREEN
transition. The default intersection launch follows `right_turn.yaml` and
does not spawn a pedestrian unless `pedestrian:=true` is set.
With `spawn_x:=-30`, the tracked car starts about 25 m before the crossing,
so the intersection enters the camera view only as the car approaches.
The configured pedestrian crossing speed is now 1.0 m/s. Since 2026-11-17
the visible pedestrian is a collision-free skinned actor that walks while the
scenario moves the body and stands when it stops; the body contact cylinder is
unchanged. At the signalized crossing it walks onto the north sidewalk before
the pedestrian WALK phase ends. The actor passed the unsignalized cases and
the connected `red_crossing` case headless; see the
[actor validation](docs/validation/pedestrian_actor_20261117/summary.json).
The signalized scene's external GUI view still needs review.

In another sourced shell, inspect the vehicle signal during the intersection
run or the safety result after the pedestrian scenario:

```bash
ros2 topic echo --once /safe_drive/vehicle_signal/state
ros2 topic echo --once --full-length --qos-reliability reliable \
  --qos-durability transient_local /safe_drive/safety/result
```

## Status

- **Implemented and verified headless:** waypoint driving and stop, Ackermann
  steering, fixed red stop, a green right turn and a short-start left turn,
  signal-coordinated pedestrian crossing with a red-stop vehicle response,
  a separate bend, and JSON measurements. Stored runs and criteria are in
  [validation results](docs/validation/results.md).
- **Verified in two headless runs:** the current fast straight route reached
  about 14.0 m/s (50 km/h), stopped at its goal, and kept every measured
  chassis corner within the 1.75 m route corridor. The earlier 61 km/h
  setting exceeded that corridor and remains a historical failed result.
- **Implemented and verified separately:** distance-triggered pedestrian
  crossing with live ground-truth distance, TTC, and contact reporting. The
  current vehicle controller does not react to the pedestrian.
- **Implemented and verified for the connected scene:** a configuration-driven
  validation runner; the fixed-red signal and pedestrian case passed in two
  fresh headless runs with recorded raw results.
- **Implemented and verified headless:** an unsignalized right turn that stops
  before the painted line with a crossing pedestrian, a waiting pedestrian,
  or no pedestrian, then completes without measured contact. The sensor mode
  uses camera and LiDAR observations for its yield decision.
- **Implemented small measured search loop:** a fixed two-condition sweep and
  an equal-budget Random/Adaptive selector record configurations, selection
  seeds, ground-truth outcomes, and predefined risk labels. The 16-run check
  validates execution and accounting; it does not establish a method
  advantage. See [risk-scenario exploration](docs/experiments.md).
- **Implemented and headless-verified sensors:** the front camera reads the
  fixed traffic lamps and corroborates the orange pedestrian model; planar
  LiDAR detects crossing occupancy. [Sensor validation](docs/sensors.md)
  records frames, rates, samples, and limits.
- **Main experiment complete (2026-11-18):** Random vs Adaptive with equal
  budgets, 600 runs, seeds 11/23/37, yellow-light dilemma and occluded
  pedestrian. On the predefined metric (risk cells found on the 5×5×5 grid):
  - dilemma: Random 23.0 ± 2.0, Adaptive 17.7 ± 0.6;
  - occluded: Random 11.0 ± 1.7, Adaptive 10.3 ± 1.5.

  Adaptive did not find more risk cells. It did produce a higher share of
  risky runs, concentrated in fewer cells. 14 runs were invalid because of
  gzserver crashes. See
  [main experiment](docs/validation/main_experiment_20261118/README.md).
- **Collision audit (2026-11-19):** all 249 stored collisions were replayed to
  measure ego speed at first contact.
  - All 104 reproduced occluded collisions were contacts with an ego that had
    already stopped (below 0.1 m/s).
  - All 144 dilemma collisions were moving impacts (1.92–3.98 m/s).

  The pedestrian does not react to the car. See
  [collision scene audit](docs/validation/collision_scene_20261118/README.md).
- **Implemented dashboard** (`dashboard/server.py`): 5-tab Korean workbench
  for the main experiments (`main_dilemma`, `main_occluded`), showing unified
  4-tier severity grouping, 3-axis Random vs Adaptive comparison, split
  interactive heatmaps with cell drilldown, 2D scenario schematics, recorded
  safe-vs-risky video comparison theater, and one-click Gazebo replay/demo
  launch with stop control. It displays saved monitor results only and does not
  recalculate risk. Live ROS telemetry display remains planned.
- **Planned environment extensions:** broader integrated validation and
  perception checks across varied objects, lighting, and geometry.
  Radar is optional.

The controller uses configured map waypoints and odometry. Its signal and
crossing inputs can be selected from sensor observations or the original ROS
state path. The corridor result is a geometric check against the configured
route, not lane detection.

See [architecture](docs/architecture.md), [scenarios](docs/scenarios.md),
[road layout](docs/road-layout.md), [asset licenses](docs/asset-inventory.md),
and the [development log](docs/development-log.md) for implementation details
and limitations.
