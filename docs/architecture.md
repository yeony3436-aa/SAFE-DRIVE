# Architecture

SAFE-Drive's research topic is autonomous-driving risk-scenario exploration.
The first deliverable is a working ROS 2 / Gazebo simulation environment that
can run defined traffic conditions and measure outcomes reproducibly. The scene
connects a recognizable ego vehicle, road and crossing, traffic signal, and
pedestrian, a simulated camera and LiDAR. A small measured search
loop now runs over the sudden-pedestrian scene.

## Current implementation

```text
Gazebo Classic road + crossing + visual roadside props
  ├── ego vehicle (Prius visual mesh, front-steered Ackermann model)
  │   └── odometry → waypoint follower → velocity command
  │   └── forward camera + planar LiDAR → ROS sensor topics
  ├── sudden pedestrian (configured trigger and movement)
  ├── model states + contact → safety monitor → live JSON result
  └── odometry + route geometry → route monitor → saved JSON result

Separate compact intersection launch:
  traffic-signal timer → ROS String state → eastbound waypoint speed limit
                       └→ eastbound and westbound visible bulb positions
                       └→ signal crossing pedestrian on WALK
  RED state + ego odometry → red-stop monitor → saved JSON result
```

- `safe_drive_description`: simulator-independent vehicle model.
- `safe_drive_sim`: world, Gazebo vehicle plugins, and spawning.
- `safe_drive_control`: route following and destination stop.
- `safe_drive_scenario`: structured sudden-pedestrian definition, signal
  crossing actor, and configurable traffic-signal timer.
- `safe_drive_safety`: center distance, line-of-sight TTC, contact, route
  completion, and fixed-red stop-line measurement.
- `safe_drive_bringup`: launch composition.

The vehicle's `base_footprint` is the ground projection; `base_link` is 0.75 m
above it. The four wheel links carry the visual and collision wheels, and the
front wheels have steering pivot links in the Ackermann model. The default
Prius meshes are visual; the body collision remains a simple box. The earlier
skid-steer layout is selectable with matching model and controller settings.
With the Gazebo Ackermann plugin, commanded `Twist.angular.z` is tyre steering
angle, while odometry `twist.angular.z` is measured yaw rate. The follower
converts between them using the configured 2.5 m wheelbase.
The steering pivot links have added inertia and damping, and the Gazebo
steering-joint PID gains were tuned against measured wheel angles. This
reduced lateral drift in the stored 50 km/h straight runs; it is still a
simulation-specific vehicle model, not a calibrated real-car dynamics model.

The revised connected right loop uses an optional path-heading correction
and curvature-based speed profile. The profile limits speed in bends using a
configured lateral-acceleration bound and propagates braking limits backward
along waypoints. These settings default to disabled unless a route enables
them. The
connected straight loop also uses a 0.45 m/s² lateral-acceleration bound.
For every route, the follower estimates remaining polyline distance to the
destination and applies the configured stopping-deceleration speed limit before
the final waypoint is selected. This prevents late braking when requested
speed increases. The speed-validation runner copies a route YAML per requested
speed and records
the actual maximum speed plus independent route, red-stop, and connected-road
painted-line measurements. The line monitor uses the generated marking
inventory and odometry-derived chassis corners. It reports line overlap on
painted straight arms; junction gaps have no painted line to check.
For a route that revisits its starting position, the follower publishes its
current `/safe_drive/ego/waypoint_index`. The route monitor can require the
final waypoints before accepting destination arrival. The connected grand
tour enables this gate and checks recorded odometry against all nine grid
junction regions. On repeated eastbound approaches to the central stop line,
the follower clears an earlier green-entry permission after it returns to the
approach lane behind the line. The signal remains the single source of truth
for the subsequent stop or entry decision. The outer eight junctions still
have no corresponding stop rules.

The Prius exterior and selected MCity surface textures are visual-only assets;
their source and license are recorded in [the asset inventory](asset-inventory.md).
The road contact surface and pedestrian collision cylinder are unchanged.
Since 2026-11-17 the pedestrian body has no visuals; its
`safe_drive_pedestrian_appearance` plugin inserts a collision-free skinned
actor (`walking_person_visual`) that follows the body, plays a walking clip
advanced by distance moved, and plays a standing clip when the body stops.
The body is pose-driven, so its collision surface disables contact force
while retaining contact checks. The contact flag denotes geometric contact;
this scene does not simulate a credible pedestrian-vehicle impact response.
The opt-in quality-demo follower subscribes to `/safe_drive/scenario/state`
and applies a configured crossing stop while the pedestrian is `ACTIVE`.
For its contact-cut case, the crossing node stops advancing the actor at the
first Gazebo contact, requests a physics pause, and publishes `CONTACT`. The
safety monitor finalizes its result then, and the GUI runner holds the paused
frame for five seconds before closing Gazebo. These are scenario
state and Gazebo-contact decisions, not sensor-based pedestrian perception.

The Gazebo vehicle carries a 320×240 forward camera and a 360-sample planar
LiDAR, both at 10 Hz by default. ROS topics, fixed frames, launch parameters,
and sensor-decision validation are documented in [sensors](sensors.md).
Gazebo publishes a real-time-factor sample on `/performance_metrics`; the
sensor validation captures it. Optional scene-calibrated perception now feeds
the controller at the central signal and outer crossing.

The scenario manager moves the pedestrian through
`/safe_drive/gazebo/set_entity_state` and pauses progression if that service
is unavailable. The Ackermann plugin reports Gazebo world coordinates in
odometry so vehicle and actor coordinates match. `scenario.launch.py` passes
the configured `ego_speed`
to the waypoint follower. Pedestrian safety results are published on
`/safe_drive/safety/result`; the separate sudden-pedestrian launch can save
them through `safety_result_file`, as can the integrated signal-crossing
launch. The route monitor
stores separate JSON files for map-based path and chassis-corner checks.
The top-level `scripts/run_connected_validation.py` launches one connected
scene case per fresh Gazebo process and collects result files into a per-case
record with input hashes and a summary. Its `continuous_right` case keeps one
process running through an initial cyclic-signal red stop, pedestrian
crossing, green departure, right turn, and route completion. The opt-in
red-stop monitor records the red hold without forcing the signal to stay red;
the route, safety, and painted-line monitors record independent outcomes in
that same process. Its YAML case list is
`config/connected_validation.yaml`. It does not select risk-scenario parameters
or implement either search method.

The separate `run_late_crossing_sweep.py` copies the connected right route and
late-crossing YAML per requested speed and entry-distance threshold. The
crossing node reads ego odometry and both signal states, starts the configured
unpermitted crossing only after the green-moving ego exceeds a minimum speed,
and records the actual ego pose and speed at entry. The runner separates
event validity from collision/risk classification and ends after the crossing
outcome, without requiring a completed vehicle route.

`scripts/run_risk_exploration.py` launches a fresh scenario for each selected
parameter set. It uses the same measured risk classifier and Gazebo launch path
for seeded uniform Random Sampling and a deterministic, collision/clearance
prioritized octree search. The top-level config fixes both methods' parameter
bounds, equal budgets, seeds, and risk criterion. Raw safety JSON, scenario
YAML, per-run records, and aggregate JSON/CSV are retained. The controller
does not react to pedestrian observations, so these measurements characterize
that fixed controller in this scene.

`signal_intersection.launch.py` opens `connected_road.world` by default since
2026-11-17 (previously the separate four-way `signal_intersection.world`,
still selectable with `world_file`). One phase
clock drives the two opposing east-west vehicle signal faces and the curbside
pedestrian signal. It publishes `/safe_drive/vehicle_signal/state` and
`/safe_drive/pedestrian_signal/state` separately. In `connected_road.world`
the same node also drives north-south faces (added 2026-11-18) and publishes
their indication on `/safe_drive/vehicle_signal/north_south_state`. That
phase is derived from the east-west phase (`cross_street_state`): green only
inside the east-west red after 1 s all-red, then yellow and 1 s all-red. In
the timed cycle this gives 7 s green and 3 s yellow; a held or
dilemma-triggered red keeps it green. Lamps move one at a time, and only
after ego odometry exists. The waypoint follower
subscribes only to the east-west vehicle topic, and limits speed using odometry, the
`x=-9.25 m` stop line, and the vehicle's 2.1 m front offset. Missing or stale
vehicle signal data commands a stop before the line. Straight, right-turn, and
left-turn movements in the grid use the `connected_*_loop.yaml` routes (the
default is the right loop from `x=-27 m`); `straight_track.yaml` uses the
separate straight road. `right_turn.yaml` and `left_turn.yaml` remain tuned
for the 390 m approach of `signal_intersection.world`. The independent
`curve_course.world` exercises a gentle bend. The optional intersection
pedestrian starts only from the published `WALK` indication and continues
through clearance after entry. Geometry is documented in
[road layout](road-layout.md).
The westbound face and its stop line complete the visual scene; no westbound
vehicle decision or compliance measurement is implemented.
`connected_road.world` is a connected road grid that reuses this central signal and crossing. Three configured
routes exercise a right turn, left turn, or straight movement and return to
the start. The central eastbound approach has traffic-signal stop/go logic;
the outer east-side crossing has a separate unsignalized stop check. Other
junctions remain uncontrolled. The route monitor arms loop completion
after the vehicle first leaves the goal area.
At the outer east-side junction, `unsignalized_right_turn.launch.py` runs the
pedestrian scenario without a vehicle signal node. The controller always
stops at the `x=22.75 m` painted line for at least the configured hold time.
The original `unsignalized_yield` checks fresh Gazebo model states and the configured
scenario state, then publishes `/safe_drive/ego/yield_required`
(`std_msgs/msg/Bool`) and `/safe_drive/ego/crossing_observation`
(`std_msgs/msg/String`). Missing model-state data blocks entry. The separate
yield monitor uses odometry, scenario state, and contact events to record the
stop duration, line clearance, entry state, and pedestrian contact. Its result
is saved at line entry or timeout, so its `collision` field covers only the
approach. The file says so in `collision_window`. Contact after that point is
logged once as a warning and is recorded by `safety_monitor`, which the risk
search and validation runners read. The decision is simulator-ground-truth-based in that original mode. With
`sensor_decision:=true`, `safe_drive_control/sensor_perception` publishes the
same Bool from odometry, camera images, and LiDAR scans; it does not subscribe
to Gazebo model state or scenario state. Its image topic separately reports
orange pedestrian-model confirmation. The validation runner selects this
sensor mode for its three cases. Independent monitors keep using simulator
truth to measure stop, line entry, and contact.
The unsignalized validation runner uses temporary files by default. Its
explicit `--save` option writes the configuration, generated YAML, raw
measurements, and launch log to local SQLite. Listing and clearing those
records are CLI operations; no web server is involved.
For a fixed-red run, the red-stop monitor subscribes independently to the
vehicle signal and odometry, then saves a stop-line JSON result after a stable
stop. It does not control the vehicle.
The pedestrian signal crossing node saves its start signal and completion
time; the safety monitor can save independent actor-center distance, TTC,
and contact results. Since 2026-11-22 it also saves `min_body_clearance_m`:
the smallest gap between the ego chassis footprint (2.1 m ahead and behind
the model origin, 0.9 m to each side, using the Gazebo yaw) and the 0.28 m
pedestrian cylinder. Negative values are overlap depth. The scripted
pedestrian body has no contact response, so after contact the overlap can
grow well beyond the real contact depth. `min_distance` remains the centre
distance used by the predefined risk criterion. The ego follows `/safe_drive/vehicle_signal/state` by
default. With `signal_source:=camera`, it follows the image-derived
`/safe_drive/vehicle_signal/observed_state`. The visible lamp and ground-truth
ROS state keep their common source in `traffic_signal_node`; the image-derived
observation does not read the state topic.
The bend world is generated from
`ros2_ws/src/safe_drive_sim/scripts/generate_curve_course.py` and uses simple
road collision segments. The simulator launch preserves Gazebo's built-in
model and shader paths alongside the local materials.

## Target integration

The next sensor-loop experiment and local web replay architecture are specified
in [research-dashboard-plan.md](research-dashboard-plan.md). The diagram below
includes planned flows; it is not a claim that the dashboard or replay recorder
already runs.

```text
Scenario configuration ───────────────┐
Traffic-signal state ─→ visible signal ├─→ vehicle behavior
Pedestrian state ──────→ visible actor ┘
Camera + LiDAR ─→ optional perception node ─→ signal/yield inputs
Gazebo ground truth + contact ─────────→ validation metrics
Odometry + live TTC + signal state ────→ planned web dashboard
Vehicle and scenario outcomes ─────────→ saved validation results
Configured parameter set + seed ───────→ repeat runner
Saved outcomes ─────────────────────────→ risk criterion + next search point
```

The signal must have one state source for its appearance, ROS output, and
controller decisions. A crossing scenario should explicitly define whether it
is triggered by distance, signal phase, or vehicle clearance. The controller's
use of sensors versus simulator ground truth must be stated precisely. The
intersection pedestrian is signal-aware; the separate sudden-pedestrian
scenario uses approach distance or rear-clearance triggering. The waypoint
follower uses the selected signal and yield topics.

Keep current packages stable and add packages only when implementation warrants
them. Evaluate radar separately: a ground-truth
range/velocity approximation is not a physical radar simulation.

## Validation and search boundary

Use simulator ground truth to check behavior and calculate metrics. Report
route completion, red stop-line compliance, collision, pedestrian clearance,
sensor availability, and simulator performance from actual runs. Keep raw
measurements separate from pass/fail results. The planned web dashboard will
display odometry speed, the published line-of-sight TTC, vehicle-signal state,
and saved outcomes. The safety monitor publishes NaN when TTC is undefined;
the web display should show an unavailable state rather than zero. The
dashboard does not calculate risk or provide driving commands.
The fixed-signal and crossing records validate scene components. The separate
small search loop varies a sudden-pedestrian parameter space and passes
measured results to Random Sampling or an adaptive selector. Its default
budget is a functional check; a research comparison needs larger budgets,
more independent seeds, and simulator performance measurement.

Current platform: ROS 2 Humble and Gazebo Classic 11. Gazebo migration is a
separate decision and should preserve the working baseline.
