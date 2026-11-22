# Scenarios

The first supported scenario is `sudden_pedestrian`.

Scenario definitions must be configuration data, not hardcoded ROS node behavior.

Example:

```yaml
scenario:
  id: SCENARIO-0001
  type: sudden_pedestrian
  seed: 42

  parameters:
    ego_speed: 2.0
    pedestrian_speed: 1.0
    pedestrian_spawn_distance: 10.0
    trigger_distance: 8.0

  environment:
    pedestrian_start_y: -4.25
    pedestrian_end_y: 4.25
    update_rate_hz: 20.0

  termination:
    timeout: 30.0
```

`pedestrian_spawn_distance` is measured forward from the first observed ego
position. The resulting x coordinate is the fixed pedestrian crossing line.
The pedestrian starts moving when the remaining longitudinal distance from ego
to that line is at most `trigger_distance`.

The default `trigger_distance: 8.0` starts the crossing before the full-size
car arrives in the current 2 m/s demo. The pedestrian now moves at 1.0 m/s;
recheck the saved outcome when changing either speed or trigger distance.
The waypoint follower does not detect or avoid pedestrians; a non-collision
result at this setting is due to timing. Smaller trigger distances
can still produce collision cases for safety evaluation. This value is not a
universal safety threshold. The scenario manager commands the pedestrian through
`/safe_drive/gazebo/set_entity_state` and pauses if the service is unavailable.
Other trigger distances can be supplied through a separate scenario YAML file.

The road model has a zebra crossing centered at `x=-5 m`, aligned with the
default spawn position `x=-15 m` and default
`pedestrian_spawn_distance: 10 m`. Changing the spawn distance moves the
pedestrian crossing point but does not yet move the road paint. Align those
before using a different spawn distance for visual demonstrations.
The pedestrian faces its travel direction. Since 2026-11-17 the visible person
is a skinned Gazebo actor with an orange top and jeans, derived from Gazebo's
`walk.dae` (see the asset inventory). A plugin on the collision body inserts
the actor, keeps it on the body pose, advances the walking clip by distance
moved so the feet do not slide, and switches to Gazebo's standing clip when
the body stops. Actors have no collision shapes, so contact, LiDAR, and
scenario measurements still use the unchanged 0.28 m cylinder. The earlier
procedural limb plugin is no longer referenced by the model. That limb gait
was verified through Gazebo link states
and forward-camera frames in the unsignalized crossing on 2026-11-16. A
GUI-enabled run passed; external frames from after and during crossing were
captured. The new three-quarter follow view shows the car, line, and person
together. Full-motion presentation quality remains to be reviewed.
Its surface reports Gazebo contact without applying contact force. This avoids
the pose-driven pedestrian pushing the vehicle sideways. After contact the
models can overlap, so `collision: true` is a risk-event measurement, not a
validated injury or crash-dynamics outcome.
Since 2026-11-18 the visible person stops following the body at its first
overlap with the ego chassis footprint. If the ego moves at 1.0 m/s or more,
the person is knocked down along the ego's travel direction; below that, the
person stands against the car. This is a visual kinematic reaction only. The
safety monitor also records `ego_speed_at_first_contact_mps`. The occluded
collisions replayed so far all had the ego already at rest on the crosswalk
(0.001–0.01 m/s), so they are contacts by a non-reactive pedestrian, not
impacts. The launch option `stop_on_contact:=true` (demo only, default off)
makes the ego brake and hold after contact. See
`docs/validation/collision_scene_20261118/`.

**Optional reactive pedestrian (2026-11-22, default off).** Set
`scenario.parameters.reaction` in a sudden-pedestrian YAML:

```yaml
reaction:
  enabled: true
  margin: 0.5           # m, kept between the pedestrian cylinder and the ego chassis
  detour_after_s: 1.5   # wait this long, then walk around the stopped ego
```

- **Waiting.** While crossing, the pedestrian does not take a step that would bring its
  0.28 m cylinder within `margin` of the 4.20 × 1.80 m ego footprint. It uses the ego pose
  from odometry, which the Ackermann plugin derives from the world pose.
- **Walking around.** After `detour_after_s` of waiting, it walks along the road to clear
  the ego's rear bumper, then continues across. If it is already ahead of the front
  bumper, it passes in front instead.
- **Limits.** It does not dodge a car that drives into it. A moving ego can still hit a
  pedestrian already in its path.
- **Default off.** Stored experiments replay unchanged with the default (off).
- **Demo scene.** `scripts/run_demo.py occluded_reactive` runs the occluded demo scene
  with the reaction on.

Scenario states are published on `/safe_drive/scenario/state`:

```text
WAITING_FOR_EGO -> ARMED -> ACTIVE -> COMPLETED
                                  -> TIMED_OUT
```

The active scenario definition is published as JSON on
`/safe_drive/scenario/current`. Both topics use transient-local durability so a
late subscriber can receive the latest state.

Run the scenario with:

```bash
ros2 launch safe_drive_bringup scenario.launch.py
```

The `signal_intersection.launch.py` scene (in `connected_road.world` by default
since 2026-11-17) has a vehicle signal with
configurable red, green, and yellow durations in
`safe_drive_scenario/config/traffic_signal.yaml`. Set `fixed_state:=RED` or
`fixed_state:=GREEN` for a repeatable phase check. The node publishes
`std_msgs/msg/String` separately on `/safe_drive/vehicle_signal/state` and
`/safe_drive/pedestrian_signal/state`. The eastbound waypoint follower reads
only the vehicle topic, stops its front bumper before the `x=-9.25 m` line on
red or yellow, then proceeds on green. The westbound lane has a visible stop
line at `x=8.4 m` and a signal face
showing the same vehicle phase; westbound driving and stop compliance are not
controlled or measured. Since 2026-11-18 the north-south approaches of
`connected_road.world` have stop lines (`y=-6.4 m` northbound, `y=6.4 m`
southbound) and signal faces. Their phase is derived from the east-west red
and published on `/safe_drive/vehicle_signal/north_south_state`. No route
drives these approaches, so north-south compliance is neither controlled nor
measured. In cyclic mode, the pedestrian signal
stays `DONT_WALK` while the ego has no odometry; the signal cycle starts with
the first ego odometry message. This prevents the crossing from starting while
Gazebo is still spawning the car. Once the ego is ready, the pedestrian signal
shows WALK during the first 10.5 seconds of vehicle RED, then DONT_WALK during
the 1.5-second clearance and all vehicle GREEN/YELLOW time. Signal decisions
use ROS state and odometry, not a simulated camera. With `pedestrian:=true`,
the intersection spawns a pedestrian at `x=-5 m`, starts crossing only after
the published pedestrian signal is `WALK`, and continues to clear the road if
the indication changes to `DONT_WALK` while crossing. This is separate from
the distance-triggered `scenario.launch.py` behavior. The pedestrian signal
face at the south curb points north across the crosswalk; its passive lenses
and active lamps share that orientation. The signal crossing uses 1.0 m/s
from `y=-4.25 m` to `y=5.2 m` on the north sidewalk, giving a
nominal 9.45 s crossing. The separate distance-triggered crossing retains its
own configured endpoints. In the measured timed intersection, the pedestrian
reached the sidewalk before WALK ended and before vehicle GREEN.

A repeatable integrated test is `signal_intersection.launch.py
fixed_state:=RED spawn_x:=-30 pedestrian:=true
route_config:=fast_straight.yaml`. It saves crossing, safety, and red-stop
results through `pedestrian_result_file`, `pedestrian_safety_file`, and
`red_result_file`. The vehicle stops because of the vehicle RED topic; it
does not detect the pedestrian. With fixed GREEN, the pedestrian remains
`ARMED` on `DONT_WALK` and does not enter the crossing.

## Mapped steering routes

For the connected grid (the default world), use one of
`connected_right_loop.yaml`, `connected_left_loop.yaml`, or
`connected_straight_loop.yaml`. Use `spawn_x:=-27` for the revised right loop
and `spawn_x:=-30` for left and straight. Each route
returns to its starting location after the named movement at the existing
signal. The other grid junctions have no traffic lights or stop decisions.
These routes check map continuity and waypoint following; they are not
independent traffic-scenario experiments.

For one mission that traverses the full grid and returns to the same start,
use `--case grand_tour` with `scripts/run_connected_validation.py`. It follows
`connected_grand_tour.yaml`, makes the central left, straight, and right
movements, and visits the southeast corner. The case checks full waypoint
progress, all nine junction regions, destination stop, route corridor, and
painted-line overlap. It holds the central light green. The separately
configured `grand_tour_signal` case cycles the light and includes a pedestrian;
its visual quality and run outcome must be evaluated independently. For a
shorter isolated turn, choose `green_left`, `green_straight`, or `green_right`.

The `red_crossing` case in `config/connected_validation.yaml` combines the
connected grid, fixed RED, and the signal-triggered pedestrian. Run it with
`python3 ../scripts/run_connected_validation.py --case red_crossing
--output-dir /tmp/connected_check_01` from a sourced `ros2_ws` shell. The
runner saves separate stop, crossing, and ground-truth safety JSON files.

`unsignalized_right_turn.launch.py` uses the outer crossing at `x=27 m`.
The controller always stops before the `x=22.75 m` painted yield line for
`yield_hold_seconds` (default 1.5 s) at no more than 0.15 m/s. It checks a
fresh `/safe_drive/ego/yield_required` decision after that stop. With
`pedestrian_present:=true`, the pedestrian either starts on vehicle approach
or waits at the curb until the vehicle rear clears the crossing, depending on
the scenario YAML `trigger_mode`. With `pedestrian_present:=false`, no actor
is spawned.

Since 2026-11-17 the unsignalized pedestrian walks along the sidewalk before
crossing, so it no longer stands at the curb and appears to start because the
vehicle stopped. `environment.sidewalk_approach_offset` (signed metres from
the crossing in `x`; 0 keeps the old curb start) sets the start point. The
northbound file starts 4 m west on the south sidewalk; the southbound file
starts 4 m east on the north sidewalk and walks toward the ego. In `approach`
mode, `trigger_distance: 14.0` starts the sidewalk walk when the ego is near
`x=13 m`; the pedestrian reaches the curb about 4 s later and turns into the
crossing without stopping. The state stays `ARMED` on the sidewalk and becomes
`ACTIVE` at the curb, so decisions and monitors are unchanged. In
`after_vehicle` mode the sidewalk walk starts at once and the pedestrian then
waits at the curb for the vehicle to pass. The pedestrian does not react to
the vehicle; its timing comes only from the configured trigger. The default
`scenario_config` follows `pedestrian_direction`. `sensor_decision:=true` selects camera/LiDAR occupancy judgment;
`false` retains the original fresh Gazebo model-state and scenario-state
judgment. A stale sensor observation blocks entry. The controller keeps its
clearance after the front bumper passes the line. The independent yield
monitor checks stop duration, front clearance, entry state, and contact from
odometry and simulator truth.

`config/unsignalized_validation.yaml` defines crossing-first, vehicle-first,
and empty cases with fixed acceptance limits. The approach-triggered actor
must start at least 8 m ahead so it moves before the ego's mandatory stop.
For the vehicle-first case, `vehicle_clearance_distance_m=4.4` means the ego
center reaches `x=31.4 m` before the pedestrian starts; its 2.1 m rear offset
is then beyond the painted crossing's `x=28.8 m` far edge with 0.5 m margin.
`scripts/run_unsignalized_validation.py` creates exact route and scenario
variants and runs one fresh Gazebo process per case. By default it prints the
outcome and removes temporary files. `--save` stores the configuration,
generated YAML, raw JSON, log, seed, and measured results in local SQLite;
`--list-saved` shows them and `--clear-db` empties that database. An explicit
`--output-dir` separately keeps the raw files. Requested speed and actual
maximum route speed are distinct. The seed is recorded, but this scenario
has no random draw. This is a scene validation, not a search method
comparison.

### Crossing release modes (implemented 2026-11-17)

The launch argument `yield_release` and the case field of the same name choose
when the ego may enter after its mandatory stop. `pedestrian_direction`
(`northbound` or `southbound`) states which way the scenario pedestrian walks;
the default scenario YAML follows it, and an explicit `scenario_config` must
match it. The eastbound ego lane is `-4.0 ≤ y ≤ 0.0 m`.

| Case | Direction | `yield_release` | Entry allowed when |
| --- | --- | --- | --- |
| `pedestrian_crossing` | northbound, away from the ego lane | `full_crossing` (default) | scenario `COMPLETED` and actor beyond `y=4.5 m` |
| `lane_clear_crossing` | northbound | `lane_clear` | actor past `y=0 + lane_clear_margin` and walking north |
| `approaching_crossing` | southbound, toward the ego lane | `lane_clear` | actor past `y=-4.0 - lane_clear_margin` on the south side |

`lane_clear_margin` defaults to 1.0 m. In model-state mode the decision uses
Gazebo actor `y` and the configured direction. In sensor mode it uses only
LiDAR returns in the crossing corridor: any return within the margin of the
ego lane blocks, and a cluster north of it blocks until about 0.5 s of
tracked returns shows it moving north at least 0.15 m/s. The sensor node is
not given the configured direction. A pedestrian standing still or walking
toward the lane keeps the ego stopped. The southbound scenario template is
`config/unsignalized_crossing_southbound.yaml`.

The independent monitor applies the same release edge from Gazebo truth. For
an entry while the pedestrian is still `ACTIVE`, it also requires actor
motion away from the lane of at least 0.2 m/s, estimated from model poses.
The front-gap criterion covers the time the actor still blocks the ego: the
whole active crossing for `full_crossing`, or until the release edge for
`lane_clear`. The `lane_clear` rule is a lane-based yield policy chosen for
this study; it is not a claim about road-traffic law.

At the central signal, `signal_source:=camera` makes the vehicle read image
pixels from the fixed lamps instead of the ROS signal-state topic. Both modes
retain the same visible signal and independent red-stop/route monitors. See
[sensor behavior and limits](sensors.md).

`signal_intersection.launch.py` accepts `route_config:=fast_straight.yaml`,
`right_turn.yaml`, or `left_turn.yaml`. The default is the right-turn route.
For a turning test, set `fixed_state:=GREEN`. `curve_course.launch.py` tests
a separate gentle road bend. These routes use configured map waypoints and
odometry. They do not detect painted lanes or pedestrians from sensors.
The right-turn route continues south to `(0.25, -30)` on the extended road.
The eastbound approach is long enough to increase speed before the compact
intersection. Right and left turns limit speed to 0.8 m/s at the corner.
`fast_straight.yaml` commands 17.0 m/s and reached about 14.0 m/s (50 km/h)
in two measured fixed-GREEN runs. Both passed the geometric lane-corridor
criterion after the steering-joint and straight-tracking changes. The earlier
20.8 m/s command reached 17.07 m/s (61 km/h) but failed that criterion.
Use saved results rather than treating the command value as achieved speed.
The eastbound light controls entry at `x=-9.25`; after crossing the line on
green, the vehicle completes the intersection even if that light turns red.

The route monitor writes a JSON result at `result_file`. It reports the
settled destination position and speed, centreline error, and the largest
distance from any of four chassis corners to the configured path. A sample
outside the 1.75 m half-width sets `corridor_clear: false`. This corridor is
a route-relative proxy. Connected-road runs also save `lane_lines.json`, which
checks chassis-corner overlap with painted centerlines and lane edges on
straight arms. Its unpainted junction gaps are excluded. Stored samples and
limitations are listed in [validation/results.md](validation/results.md).

With `fixed_state:=RED`, the separate red-stop monitor writes JSON to
`red_result_file` after five simulated seconds of standing near the line.
It uses the vehicle-signal ROS topic and odometry; a front crossing of the
line produces an immediate failure result. Acceptance requires a front gap
of at least 0.6 m and speed below 0.15 m/s. This check is intended for a
fresh fixed-red launch or the initial red phase of the continuous mission,
not a vehicle that entered on green before a phase change.

The `continuous_right` case uses the same connected grid with a cycling
signal, starts the ego at `x=-16 m`, and keeps one Gazebo process active from
the red stop and pedestrian crossing through green departure, right turn,
and destination stop. The runner requires both stop-line and route results,
their time order, completed crossing, no contact, and zero painted-line
overlap. It is a safe baseline because the pedestrian clears before green.

The `continuous_late_crossing` case keeps the initial red stop but delays the
pedestrian until the green-moving ego is within 3 m of the same crossing.
This is an explicitly unpermitted entry while pedestrian DONT_WALK is shown.
Its runner exits after the crossing, recording collision, actor-center
distance, and painted-line overlap. Here `passed` means complete valid risk
measurements; it does not mean safe driving or route completion.
The 2 m late-entry setting is intended to produce a close conflict and can
produce contact because the current waypoint follower does not brake for this
pedestrian. The prior 2/4/8 m matrix used a contact surface that pushed the
vehicle during overlap; its distance and lane-line measurements should not
be compared directly with the revised no-force runs.

The late-crossing sweep varies requested ego speed and the maximum
ego-to-crosswalk distance that permits entry. It also requires measured ego
speed above 0.3 m/s before entry, so the actual entry distance can be shorter
than the configured threshold. The recorded entry speed and x position should
be used to interpret each result. Run
`python3 ../scripts/run_late_crossing_sweep.py --output-dir /tmp/late_matrix_01`
from a sourced `ros2_ws` shell.

The sweep defaults to `gui:=false` so six separate Gazebo processes can run
without opening windows. Add `--gui --speed 1.2 --distance 2.0` to watch one
case. The GUI closes once the crossing outcome is recorded. `Ctrl+C` now
stops the entire sweep and saves a partial summary with `interrupted: true`.

For connected-road speed checks, run `scripts/run_speed_validation.py` with
`--case green_straight`, `--case red_crossing`, or `--case continuous_right`,
plus `--speed` in m/s. The straight return loop uses route-distance braking
and a bend speed cap. The fixed-red approach starts too close to the stop line
to attain a 6 m/s request; inspect `achieved_max_speed_mps` and, for the
continuous mission, `approach_max_speed_mps` in `runs.csv`. The current
painted-line monitor covers marked straight arms, not junction interiors.

The separate `config/quality_demo.yaml` has two opt-in visual cases. Both use
the existing connected road and late pedestrian entry. In
`brake_before_crossing`, the pedestrian enters within 6 m and the follower
uses the published scenario state to brake before the configured crossing.
The acceptance check requires at least 0.3 m measured front gap throughout
the active crossing, at most 0.15 m/s ego speed immediately before crossing
completion, no contact, and a valid initial red stop. A 1.5 m configured
stopping margin accounts for the current Gazebo vehicle's stopping lag. In
`contact_cut`, the pedestrian enters within 5 m and the ego does not perform
pedestrian-aware braking. The crossing node records `contact_terminated=true`,
pauses Gazebo, and ends the scene at the first contact after a short GUI hold.
Its acceptance check requires contact near the ego lane center and front
bumper, rather than an ambiguous first touch at the vehicle side.
The contact demo alone overrides the pedestrian collision radius to 0.14 m
to reduce the visible gap at contact. The regular crossing model and six-run
risk matrix retain the 0.28 m radius. The external GUI appearance still needs
direct visual approval; this adjustment does not validate impact physics.
The contact case demonstrates detection and cutoff, not impact dynamics.
Neither case uses camera or LiDAR for its decision.

## Risk-experiment scene additions (implemented 2026-11-17)

### Stopped-vehicle occluder
`environment.occluder` in a `sudden_pedestrian` YAML adds a static van
(`safe_drive_occluder`, box collision 4.8 × 2.0 × 2.3 m by default) whose
centre is `offset_x` metres from the crossing and at world `center_y`. The
scenario manager spawns it before the pedestrian; spawning both at once
crashed gzserver once. Since 2026-11-18 its visuals are a delivery van (cab,
raked windscreen, lamps, plates, blue stripe) over the unchanged collision box;
orange is avoided because the camera uses it for the pedestrian.
`unsignalized_crossing_occluded.yaml` places it in the
westbound lane (`y=0.75..2.75 m`) ending at the crosswalk edge (`x=25.2 m`)
and sends the pedestrian southbound from the north sidewalk. The van stays
outside the sensor decision's crossing corridor (`x=26.1..27.9 m`), so it
never blocks entry by itself; it only hides the pedestrian while the
pedestrian crosses the westbound lane. In the first GUI run the pedestrian
entered the road at 511.8 s and the camera/LiDAR decision first reported it at
515.7 s; the ego happened to still be in its mandatory stop. Contact checks
still count only the pedestrian.

### Sensor degradation
`lidar_noise_stddev` (simulation launch argument, default 0) adds Gazebo
Gaussian range noise to the planar LiDAR; pass the Gazebo launch argument
`seed:=N` to repeat it. `scan_drop_probability` and `degradation_seed` (sensor
decision node, exposed by `unsignalized_right_turn.launch.py`) drop whole scans
from a seeded generator. Defaults keep the noise-free baseline.

### Yellow-light dilemma zone
With `yellow_trigger_distance:=D` (signal launch, fixed state empty) the light
stays green until the ego front is `D` m before the stop line, then shows
yellow for `yellow_seconds`, red, and WALK after `all_red_seconds`.
`yellow_policy:=dilemma` makes the controller decide once at yellow onset: it
stops if the comfortable stopping distance `v²/(2·yellow_comfort_deceleration)`
fits before the line, otherwise it proceeds and keeps that decision until its
front passes the line. The default `stop` keeps the original
"yellow is red" behaviour. `dilemma_monitor` records the onset distance and
speed, the signal at the stop-line crossing, maximum deceleration and an
outcome (`STOPPED_BEFORE_LINE`, `ENTERED_ON_YELLOW`, `ENTERED_ON_RED`). Two
runs at about 5 m/s: onset 14.8 m → stopped 0.78 m before the line (max
1.96 m/s²); onset 2.9 m → entered on yellow. The rule is a textbook dilemma
model, not a statement about traffic law.

### Signal and crossing apply only on their approach lane
The signal stop, its yellow decision, the outer-crossing mandatory stop and
straight-road lane holding used to depend on x alone. Since the straight road
and side streets share those x ranges, each now applies only on its own lane
(eastbound main lane `|y+1.75| < 2 m`, heading east; lane holding within 2 m
of `straight_lane_y`). `red_stop_monitor` ignores samples outside that lane
and no longer counts a vehicle that was already past the line when red began.

### Yield-only vehicle policy (implemented 2026-11-18)
`yield_mandatory_stop: false` in a route file (default `true`) makes the outer
crossing gate yield-only: the vehicle keeps its speed while the fresh
camera/LiDAR decision says the crossing is clear and brakes toward the yield
line only while entry is blocked or the decision is stale. It is the vehicle
under test in the occlusion risk search. With the validated always-stop gate,
the first 16 pilot runs never brought the ego closer than 6 m to the
pedestrian, because the ego never moved while the pedestrian was in the road,
so occlusion could not produce risk.
