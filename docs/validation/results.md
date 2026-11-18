# Steering route validation — 2026-10-16

These are measured Gazebo Classic 11 / ROS 2 Humble headless results from the
2026-10-16 working tree. The route YAML parameters are embedded in each JSON file;
`seed: null` means the run did not use a random seed. Simulation timestamps
come from ego odometry. The tests used the Prius exterior with the new
front-steering Ackermann model and fixed GREEN for the intersection routes.

| Route | Result | Goal distance | Settled speed | Maximum chassis-corner error |
|---|---|---:|---:|---:|
| [Straight](straight_green.json) | pass | 0.690 m | 0.014 m/s | 0.942 m |
| [Right turn](right_turn_green.json) | pass | 0.705 m | 0.0004 m/s | 1.656 m |
| [Left turn](left_turn_green.json) | pass | 0.698 m | 0.0024 m/s | 1.541 m |
| [Gentle bend](curve_green.json) | pass | 0.686 m | 0.0015 m/s | 1.274 m |

Acceptance was set before these final runs: goal position within 0.75 m,
settled speed below 0.15 m/s, and every sampled chassis corner within 1.75 m
of the configured route polyline. The result is recorded after 10 simulated
seconds in the goal region. The corner distance is a map-based corridor proxy;
it does not measure camera-detected lane markings, tire position, road contact,
or collision. It uses a 4.2 m by 1.8 m rectangular vehicle footprint.

The bend is a separate small course. The three intersection routes share one
eastbound signal approach. These runs do not establish safe motion for all
turn radii, speeds, surfaces, or signal phases. A separate fixed RED check
stopped the vehicle centre near `x=-12.04 m`; with the 2.1 m front offset,
the front remained about 0.69 m before the `x=-9.25 m` stop line. The existing
pedestrian scenario was also rechecked after the drive change: it reached
`COMPLETED` with no reported contact and a 3.65 m minimum actor-centre
distance. Those two checks are observational and do not yet have saved run
JSON in this directory.

Run a route with `ros2 launch safe_drive_bringup signal_intersection.launch.py
fixed_state:=GREEN route_config:=right_turn.yaml
result_file:=/tmp/right_turn.json`, substituting another intersection YAML as
needed. For the bend, use `ros2 launch safe_drive_bringup
curve_course.launch.py result_file:=/tmp/curve.json`. Keep each result file
from a fresh launch; route monitor output is a single JSON result per run.

Simulator real-time factor was not recorded for these four runs. Camera and
LiDAR availability are outside this milestone.

## 2026-10-20 — extended right turn and fixed red stop

The extended [right-turn run](right_turn_extended_green.json) used fixed GREEN.
It reached `(0.178, -29.356) m` on the extended south arm, settled at
`0.0013 m/s`, and had maximum chassis-corner route error `1.610 m`. It passed
the established goal and 1.75 m corridor criteria. The south-arm curbs have
visual geometry only, so this run demonstrates route completion on the road
surface but cannot measure physical curb contact.

The independent [fixed-red run](fixed_red_stop.json) used the published RED
vehicle-signal state and odometry. Its front remained at least `0.664 m`
behind the configured `x=-9.25 m` stop line, exceeding the required `0.6 m`
gap. After five simulated seconds near the line, speed was `0.0066 m/s`,
below the `0.15 m/s` threshold. It passed. The front position is an odometry
center plus configured 2.1 m offset, not a direct mesh measurement. The
monitor records the first stable stop; it does not monitor for later motion
after saving the result.

Both files came from separate fresh headless Gazebo Classic runs. The
right-turn file includes its route configuration and raw extrema; the red
file includes its thresholds, timestamps, and sampled minimum gap. These
checks do not yet measure pedestrian crossing behavior or sensor output.

## 2026-10-20 — extended approach and signal crossing

The east-west road was extended to `x=-240..150 m`, with the ego spawned at
`x=-210 m` for the long approach. The existing compact turn geometry and
crossing at `x=-5 m` remain. All runs below were fresh headless launches on
ROS 2 Humble / Gazebo Classic 11. Results include their configured route or
scenario values and simulation timestamps. The route acceptance is goal
distance at most 0.75 m, final speed below 0.15 m/s, and no chassis-corner
sample farther than 1.75 m from the configured path.

| Run | Peak ego speed | Goal error | Maximum corner error | Result |
| --- | ---: | ---: | ---: | --- |
| [Fast straight, fixed GREEN](fast_straight_60_green.json) | 17.07 m/s (61.4 km/h) | 0.238 m | 2.460 m | **Fail:** corridor exceeded |
| [Faster right turn, fixed GREEN](right_turn_faster_green.json) | 6.48 m/s (23.3 km/h) | 0.651 m | 1.739 m | Pass |
| [Faster left turn, fixed GREEN](left_turn_faster_green.json) | 6.48 m/s (23.3 km/h) | 0.700 m | 1.739 m | Pass |

The fast straight route uses a 20.8 m/s controller command to obtain the
measured 17.07 m/s peak from this Gazebo vehicle model. It reached and stopped
at its goal, but 262 samples exceeded the 1.75 m geometric corridor.
Thus 60 km/h motion is available for a driving demonstration but high-speed
lane keeping has **not** passed validation. The turn routes accelerate on
the long approach and slow to a configured 0.8 m/s at the tight corner;
their measured peak is below 60 km/h. The result files contain 1 Hz odometry
traces and raw extrema for review.
The fast straight JSON was captured immediately before the long route was
renamed from `controller.yaml` to `fast_straight.yaml`; the embedded parameters
match the separate fast route. The short `controller.yaml` used by
`vehicle.launch.py` was restored afterward.

The [long-approach fixed RED run](long_approach_red.json) used the fast straight
route. It peaked at 9.28 m/s while the red-stop speed limit applied, then
stopped with a minimum 0.857 m front gap and 0.010 m/s final speed. The
configured brake target margin was 1.3 m; acceptance required at least
0.6 m measured gap after a five-second stable stop.

The integrated fixed-RED run spawned the pedestrian on the displayed
crosswalk. The [crossing result](signal_crossing_pedestrian.json) records
`start_signal: WALK` and completion at `y=4.25 m`. The independent
[red-stop result](signal_crossing_red_stop.json) passed with a 0.801 m
minimum front gap. The [safety result](signal_crossing_safety.json) reports
no pedestrian contact and a 14.82 m minimum actor-center distance. This
vehicle response comes from the vehicle RED topic; it is not detection of
the pedestrian. A separate fixed-GREEN observation found the pedestrian
state remained `ARMED` on `DONT_WALK`, with no crossing-completion file.
Signal phase change during an active crossing and repeated-run variability
remain unverified in Gazebo. These runs did not record simulator real-time
factor or camera/LiDAR output.

## 2026-10-20 — timed pedestrian crossing followed by green departure

An additional headless run used `spawn_x:=-30 pedestrian:=true
route_config:=fast_straight.yaml` with cycling signals. The
[pedestrian result](timed_signal_pedestrian.json) records a `WALK` start and
completed crossing, and the [safety result](timed_signal_safety.json) records
no contact. In the [vehicle trace](timed_signal_straight.json), the ego center
was about `x=-12.2 m` at the RED-to-GREEN change near simulation time 12 s,
putting its configured front about 0.85 m behind the stop line. It then
departed and reached the route goal. This demonstrates phase progression in
one run; the vehicle reacted to the signal state, not the pedestrian pose.

The straight run **failed** its geometric corridor criterion: maximum
chassis-corner route error was 2.320 m, with 291 samples outside 1.75 m.
Its peak speed was 13.56 m/s (48.8 km/h), below the separate fixed-GREEN
60 km/h trial because it began 30 m from the crossing and stopped on RED.
The sampled trace is not a continuous stop-line compliance monitor. Simulator
real-time factor and camera/LiDAR output were not recorded.

## 2026-10-20 — steadier 50 km/h straight driving and slower crossing

The vehicle steering pivot inertia and damping were increased, and its Gazebo
steering PID was changed to `500 0 20`. The current straight route commands
17.0 m/s rather than the earlier 20.8 m/s. Its lane-centering gains were
tuned to lateral `0.06` and heading `0.7`. The two fresh fixed-GREEN results
below use the same 1.75 m chassis-corner corridor and destination criteria as
the earlier runs. All results below came from headless Gazebo Classic launches
on ROS 2 Humble; the measurement JSON stores the route settings and trace.

| Run | Peak speed | Maximum center error | Maximum corner error | Outside samples | Result |
| --- | ---: | ---: | ---: | ---: | --- |
| [Straight run 1](steady_straight_50_tuned_run1.json) | 13.96 m/s (50.3 km/h) | 0.381 m | 1.284 m | 0 | Pass |
| [Straight run 2](steady_straight_50_tuned_run2.json) | 13.99 m/s (50.3 km/h) | 0.443 m | 1.357 m | 0 | Pass |
| [Right turn](right_turn_steady_steering_green.json) | 6.56 m/s (23.6 km/h) | 0.200 m | 1.523 m | 0 | Pass |
| [Left turn from -30 m](left_turn_steady_steering_green.json) | 3.85 m/s (13.9 km/h) | 0.144 m | 1.595 m | 0 | Pass |

The first 50 km/h tuning step also passed twice, but with larger center errors
of 0.680 m and 0.570 m in [run 1](steady_straight_50_green_run1.json) and
[run 2](steady_straight_50_green_run2.json). These are retained as tuning
measurements, not substituted for the final settings. The new straight results
show less lane wander in this scene. A 1 Hz trace alone cannot establish tyre
slip or real-car handling. Simulator real-time factor was not recorded.
As a simple visual-motion check, the largest difference between each 1 s
displacement direction and the average body yaw while moving over 5 m was
about 0.37° and 0.44° in the tuned runs, versus 2.40° in the earlier 61 km/h
run. This sampled direction difference is not a tyre-slip measurement.
The left-turn regression started at `x=-30 m` to focus on the intersection;
its final approach was adjusted to a 0.35 m controller goal tolerance and
0.2 m/s² configured deceleration. It settled 0.338 m from the goal. This
short-start result does not measure the full westbound approach.

The final integrated timed run used a 1.0 m/s pedestrian instead of 1.5 m/s.
The [crossing record](timed_crossing_1mps_tuned_pedestrian.json) shows an
8.5 s crossing, ending before vehicle GREEN at about 12 s. The
[safety record](timed_crossing_1mps_tuned_safety.json) reports no contact and
10.39 m minimum actor-center distance. The
[vehicle result](timed_crossing_1mps_tuned_route.json) reached its goal with
maximum corner error 1.090 m and zero outside samples. Its 1 Hz trace puts
the configured vehicle front about 0.82 m before the stop
line at the RED-to-GREEN change. The vehicle still uses the signal topic for
the stop and departure, not pedestrian detection. This is one integrated run;
repeatability of the crossing and continuous stop-line compliance remain to
be measured.

The earlier 1.0 m/s integrated trial with the first steering gains is retained
as [route](timed_crossing_1mps_route.json),
[crossing](timed_crossing_1mps_pedestrian.json), and
[safety](timed_crossing_1mps_safety.json) results. It also passed the route
criterion, with a 1.218 m maximum corner error.

## 2026-10-21 — signal cycle after launch sequencing fix

A fresh headless run of `signal_intersection.launch.py gui:=false
spawn_x:=-30 pedestrian:=true route_config:=fast_straight.yaml` used the
12 s RED, 16 s GREEN, 3 s YELLOW cycle. The [crossing record](signal_cycle_after_gui_fix_pedestrian.json)
shows the pedestrian walking from simulation time 0.5 to 9.0 s. The signal
turned GREEN at about 12 s after ego odometry became available. The
[route trace](signal_cycle_after_gui_fix_route.json) samples the ego near
`x=-12.174 m` just before GREEN, placing its configured front about 0.82 m
behind the stop line. It then departed, reached the goal, and passed the
1.75 m chassis-corner corridor criterion with a maximum error of 1.301 m and
zero outside samples. The [safety record](signal_cycle_after_gui_fix_safety.json)
reports no pedestrian contact and a minimum actor-center distance of
10.30 m. This headless result does not verify the GUI camera view, and the
1 Hz route trace is not a continuous stop-line violation measurement.

## 2026-10-21 — pedestrian clears sidewalk before WALK ends

After a GUI observation showed the pedestrian standing at the crossing edge
after WALK, the configured endpoint moved from `y=4.25` to `y=5.2 m` on the
north sidewalk. WALK now lasts 10.5 s of the 12 s vehicle RED phase. At the
configured 1.0 m/s, the nominal trip to the new endpoint is 9.45 s. In a
fresh headless run, the [pedestrian record](signal_clearance_20261021_pedestrian.json)
shows completion at simulation time 9.9 s and final `y=5.2 m`; the signal
changed to DONT_WALK at about 10.6 s and vehicle GREEN at 12 s. The
[safety record](signal_clearance_20261021_safety.json) reports no contact.
In a separate live Gazebo model-state probe after crossing, the pedestrian
model pose was `(-5.0, 5.2) m`, matching the configured sidewalk endpoint.
The [route result](signal_clearance_20261021_route.json) reached its goal
with a 1.136 m maximum chassis-corner error and zero corridor violations.
The safety monitor marked `emergency_braking: true` during this run; that
metric has not been attributed to a pedestrian response. This headless run
does not verify the visual sidewalk position in Gazebo GUI.

## 2026-11-03 — connected-grid validation

The connected grid has three configured routes that return to `(-30,-1.75) m`.
All three reached the goal in separate fixed-GREEN headless runs. The
[left loop](connected_left_loop_20261103.json) passed the 1.75 m chassis-corner
corridor with maximum error 1.530 m and zero outside samples. The
[straight loop](connected_straight_loop_20261103.json) passed with maximum
error 1.410 m and zero outside samples. The
[right loop](connected_right_loop_20261103.json) reached the goal but failed
the corridor: maximum error 1.796 m, 197 outside samples. A slower
[right trial](connected_right_loop_slow_20261103.json) reached the goal but
increased maximum error to 1.821 m. A larger-radius
[turn trial](connected_right_loop_wide_20261103.json) also reached the goal
but increased the maximum to 1.871 m. The original 4 m lower-west turn is
retained. These failures are route tracking measurements, not broken road
surface connections.

The [fixed-RED stop](connected_red_stop_20261103.json) passed with a minimum
front-bumper-to-line gap of 0.918 m. A new
[case runner](connected_validation_20261103/summary.json) then ran the fixed
RED plus pedestrian crossing case in a fresh process and saved its
[record](connected_validation_20261103/red_crossing/record.json), raw
[crossing](connected_validation_20261103/red_crossing/crossing.json),
[stop](connected_validation_20261103/red_crossing/red_stop.json), and
[ground-truth safety](connected_validation_20261103/red_crossing/safety.json)
results. It passed twice in separate runs. The stored run measured a 0.918 m
minimum front gap, pedestrian completion, no contact, and an 18.036 m minimum
actor-center distance. The vehicle stopped for RED, not because it detected
the pedestrian. These runs did not measure a true Gazebo real-time factor or
verify GUI rendering.

## 2026-11-03 — connected-route recheck and unsignalized yield

The [four-case recheck](connected_recheck_20261103/summary.json) used fresh
headless launches. Fixed RED with a pedestrian, left loop, and straight loop
passed. Left and straight reached their goals with maximum chassis-corner
errors 1.496 m and 1.426 m, respectively, and zero outside samples. The
right loop again reached its goal but failed the 1.75 m corridor with a
1.817 m maximum and 568 outside samples. The fixed-RED minimum front gap was
0.918 m. The suite exits nonzero because the right corridor check failed.

At the outer junction with no vehicle signal, the
[yield result](unsignalized_right_yield_20261103.json) measured a 7.08 s stop
while the pedestrian scenario was active. The vehicle front remained at least
0.975 m before the `x=22.75 m` yield line, exceeding the required 0.6 m.
It entered after the crossing completed. The independent
[route result](unsignalized_right_route_20261103.json) reached the southbound
goal with a 1.638 m maximum corner error and zero outside samples. The
[safety result](unsignalized_right_safety_20261103.json) reported no contact
and a 7.335 m minimum actor-center distance. Yielding used the scenario state
and odometry, not camera/LiDAR sensing or cross-traffic detection.

The fixed sudden-pedestrian
[parameter sweep](pedestrian_sweep_20261103/summary.json) ran two conditions
twice each. In both baseline runs (`trigger_distance=8 m`), no contact was
reported and minimum actor-center distance was 2.157–2.174 m. In both
later-entry runs (`trigger_distance=3 m`), contact was reported and minimum
distance was about 1.180 m. The predeclared exploratory label marks a run
risky on contact or center distance below 3.0 m, so all four runs were labeled
risky. The [CSV](pedestrian_sweep_20261103/runs.csv) and per-run records retain
the actual values. These four runs validate parameter passing and measurement;
they do not compare search methods or estimate real-world accident risk.

## 2026-11-03 — measured Random/Adaptive selection check

The [search summary](risk_exploration_20261103_final/summary.json) and
[per-run CSV](risk_exploration_20261103_final/runs.csv) retain 16 fresh Gazebo
runs: two selection seeds, four runs per method and seed. Every run produced a
completed scenario, a collision flag, and a finite actor-center minimum
distance, so all 16 measurements passed the runner's validity check. The
criterion was fixed before these runs: collision or actor-center minimum
distance below 1.5 m. Both methods used the same bounds, crossing position,
controller, world, and first center point. The runner retained each generated
scenario YAML, launch log, raw safety JSON, selection index, and record.

| Selection seed | Random risky / 4 | Adaptive risky / 4 | First risky run |
| --- | ---: | ---: | --- |
| 42 | 3 | 3 | 1 for both |
| 137 | 4 | 3 | 1 for both |

These observations validate execution and accounting, not a general search
performance advantage. The scenario itself does not draw random values, the
Adaptive tie order is deterministic, and the method budget is very small.
Wall duration is stored, but a true simulator real-time factor was not
measured. The controller does not avoid the pedestrian using sensor input.

## 2026-11-03 — camera and LiDAR target check

The [sensor check](sensors_20261103/result.json) launched a stationary ego on
the minimal road. It received 12 camera images and 12 planar LiDAR scans with
simulation timestamps. The 320×240 RGB camera reported
`camera_optical_frame` at 10.40 Hz; the 360-sample scan reported `lidar_link`
at 10.00 Hz. CameraInfo used the same optical frame. The
[saved image](sensors_20261103/camera_sample.png) visibly shows the road and
orange roadside bollard. The target-sector LiDAR range was 11.99 m, consistent
with the known static target at `(-3.0, -4.65)` from the initial ego pose.
The validator recorded actual Gazebo real-time-factor samples, including
startup; those samples do not establish sustained performance. This check
passed sensor publication and one visible target, not pedestrian detection.

## 2026-11-03 — sensor-equipped regression and performance records

After adding the ego sensors, the [connected regression](sensor_regression_20261103/summary.json)
again passed the fixed-red pedestrian stop and green left-turn return route.
The [fixed pedestrian check](performance_check_20261103/summary.json) produced
a valid safety result and 55 Gazebo real-time-factor samples; its median was
0.860. The [final equal-budget comparison](risk_exploration_sensor_rtf_20261103/summary.json)
then completed 16 valid runs with per-run real-time-factor samples and medians
in the [CSV](risk_exploration_sensor_rtf_20261103/runs.csv). Across the 16
run medians, the median was 0.861. The risky counts matched the earlier run:
seed 42 gave Random 3/4 and Adaptive 3/4; seed 137 gave Random 4/4 and
Adaptive 3/4. These measurements include simulator startup and the current
camera/LiDAR load. They still do not support a general method advantage.

## 2026-11-03 — revised right loop and first speed checks

The initial connected right loop returned to its start but failed the 1.75 m
chassis-corner corridor. The revised loop starts at `x=-27 m` so its last bend
has a straight exit. A route-specific path-heading correction and a
curvature-based speed profile limit speed before tighter bends. The first
[revised 1.2 m/s run](right_loop_heading_v2_20261103/green_right/route.json)
reached its goal with maximum corner error 1.690 m and zero outside samples.
With the final curvature speed profile, a separate
[1.2 m/s run](speed_right_curve_cap_baseline_20261103/summary.json) again
passed: actual maximum speed 1.005 m/s, maximum corner error 1.710 m, zero
outside samples. A [1.6 m/s run](speed_right_curve_cap_20261103/summary.json)
passed with actual maximum speed 1.331 m/s, maximum corner error 1.641 m,
and zero outside samples. A prior 1.6 m/s run without curvature limiting
[failed](speed_right_20261103/summary.json) at 1.792 m and 83 outside samples.

The new [speed runner](../../scripts/run_speed_validation.py) generates one
route YAML per requested speed and launches fresh Gazebo instances. Its
[fixed-RED 1.6 m/s check](speed_red_1p6_20261103/summary.json) stopped with
0.884 m front-bumper clearance, no contact, and a completed pedestrian
crossing. Its actual maximum approach speed was 1.324 m/s, below the
requested 1.6 m/s because the approach is short. The route corridor metric
remains a path-relative proxy. A separate painted-centerline and lane-edge
crossing measurement has not yet been implemented.

## 2026-11-03 — independent painted-line validation

The connected-world generator now exports the actual straight-arm painted
intervals to `connected_road_markings.json`. A separate odometry monitor
checks the four chassis corners against the painted centerline and outer lane
edge. It excludes unpainted junction gaps and records overlap depth, sample
counts, and worst poses. This is independent of the route-corridor proxy.

The first [four-case run](painted_lane_all_20261103/summary.json) passed the
route tests but failed the new painted-line criterion on the right loop: 21
edge-overlap samples, maximum 0.203 m; no centerline overlap. The red, left,
and straight cases had zero painted-line overlaps. Lowering curve speed
[did not resolve it](painted_lane_right_slow_curve_20261103/green_right/lane_lines.json).
Shifting the path inward produced a
[centerline violation](painted_lane_right_offset_20261103/green_right/lane_lines.json).
Raising the allowed steering angle alone
[did not resolve it](painted_lane_right_steer_20261103/green_right/lane_lines.json).
A tighter 3.3 m turn removed the edge overlap but crossed the
[centerline](painted_lane_right_early_turn_20261103/green_right/lane_lines.json).

The 4.0 m first-turn radius with a 0.70 rad right-route steering limit
[passed at requested 1.2 m/s](painted_lane_right_radius4_20261103/summary.json):
goal reached, maximum route-corner error 1.629 m, zero route-outside samples,
zero centerline overlaps, and zero edge-line overlaps across 9,127 checked
odometry samples. Actual maximum speed was 1.007 m/s. This does not validate
the unpainted intersection interior or continuous space between time samples.
The separate [1.6 m/s speed run](painted_lane_right_speed1p6_20261103/summary.json)
also passed: actual maximum speed 1.339 m/s, maximum route-corner error
1.571 m, zero route-outside samples, and zero painted-line overlaps.

In the final integrated recheck, [fixed RED with crossing](painted_lane_final_all_20261103/red_crossing/record.json)
passed with 0.918 m minimum front-bumper stop-line gap and zero painted-line
overlaps. The [left, right, and straight return routes](painted_lane_final_routes_20261103/summary.json)
each passed destination, route-corridor, and painted-line criteria; their
maximum chassis-corner route errors were 1.530, 1.643, and 1.430 m,
respectively, with zero centerline or edge-line overlap samples. The first
all-case attempt had a Gazebo server crash at left-case startup, so the left,
right, and straight cases were rerun in a new process group. The runner now
recognizes a Gazebo server exit promptly instead of waiting for its wall
timeout. These passing records come from two commands, not one uninterrupted
four-case run.
The [1.6 m/s fixed-RED speed run](painted_lane_red_speed1p6_20261103/summary.json)
also passed: actual maximum speed 1.322 m/s, minimum front-bumper stop-line
gap 0.883 m, no collision, completed pedestrian crossing, and zero painted
centerline or edge-line overlap samples across 1,058 checked odometry samples.

## 2026-11-03 — first uninterrupted signal-to-route mission

The new `continuous_right` case uses one cycling-signal Gazebo process. The
ego spawns at `(-16, -1.75) m`, the pedestrian finishes crossing at simulation
time 10.2 s, and the ego completes a measured red stop at 11.346 s with
0.849 m minimum front-bumper gap. The signal then changes to green at 12 s.
The ego proceeds through the central junction, turns right, and reaches the
configured loop destination near `(-27, -1.75) m` at 179.326 s. The
[run record](continuous_right_second_20261103/continuous_right/record.json)
passed: maximum route-corner error 1.606 m, zero route-outside samples, zero
painted centerline and edge-line overlap samples, no pedestrian contact, and
7.888 m minimum pedestrian actor-center distance. This is a safe continuous
baseline, not a close-conflict trial. The spawn point is closer to the signal
than the loop's nominal start to ensure a stop during the first red phase, so
the destination is not the exact spawn point. The first attempt failed before
launch because ROS rejected an explicit empty `fixed_state` argument; the
runner now omits it for cycling mode.

## 2026-11-03 — event-driven late crossing in one run

The [late-crossing record](continuous_late_crossing_event_20261103/continuous_late_crossing/record.json)
used the same initial red stop, with 0.849 m minimum front gap at 11.343 s.
The pedestrian then entered at 18.1 s while the vehicle signal was GREEN and
the pedestrian indication was DONT_WALK; ego center x was -7.973 m, 2.973 m
from the crossing. The pedestrian completed at 27.6 s. The ground-truth
safety result recorded contact and a minimum actor-center distance of
1.864 m. Painted-line sampling before termination found 90 centerline
overlap samples and zero edge-line overlap samples. The configured risk rule
(contact or actor-center distance under 1.5 m) classified this as risky due
to contact. The case's `passed=true` means the event and measurements were
recorded; the ego did not finish the return route. A first trial waited for
route completion after the contact, timed out, and is retained separately.

## 2026-11-04 — speed and entry-distance matrix for the late crossing

The [six-run matrix](late_crossing_matrix_20261104/summary.json) repeated the
same connected green-approach event in a fresh Gazebo process for each
requested speed and trigger-distance threshold. All six event measurements
were valid: initial red stop, moving vehicle on GREEN, pedestrian entry on
DONT_WALK, completed crossing, and finite ground-truth distance. The minimum
ego speed needed to trigger entry was 0.3 m/s. Actual entry speed and actor
outcomes are in [runs.csv](late_crossing_matrix_20261104/runs.csv).

| Requested ego speed | Entry threshold | Actual speed at entry | Contact | Minimum actor-center distance |
| ---: | ---: | ---: | :---: | ---: |
| 1.2 m/s | 2 m | 0.986 m/s | yes | 1.269 m |
| 1.2 m/s | 4 m | 0.966 m/s | yes | 2.380 m |
| 1.2 m/s | 8 m | 0.301 m/s | no | 3.865 m |
| 1.6 m/s | 2 m | 1.301 m/s | yes | 1.180 m |
| 1.6 m/s | 4 m | 1.252 m/s | yes | 2.380 m |
| 1.6 m/s | 8 m | 0.313 m/s | no | 3.013 m |

Contact at 4 m despite more than 2 m actor-center distance reflects body
footprints; the center-distance threshold alone is not a collision detector.
The 8 m cases start soon after green at relatively low actual speed, so they
do not isolate entry distance from speed. Two preliminary 8 m runs started
while the ego was nearly stationary and were correctly marked invalid; they
are retained in `late_crossing_early_entry_20261104`. The revised
minimum-speed trigger passed at 0.08 m/s but was still too slow for the
intended comparison; those runs are retained in
`late_crossing_early_entry_moving_20261104`. This final matrix uses the
0.3 m/s trigger. One run per condition cannot establish a collision
probability or a general speed effect.

## 2026-11-04 — connected-road speed envelope and braking correction

An [initial straight-loop sweep](connected_speed_envelope_straight_20261104/summary.json)
at requested 2, 3, and 4 m/s exposed late destination braking: the measured
goal distances were 0.785, 1.717, and 3.464 m, exceeding the 0.75 m
acceptance limit. At 4 m/s the route also left its 1.75 m chassis-corner
corridor and overlapped a painted edge line. These failed records are retained.
The controller now limits speed from remaining route distance before selecting
the final waypoint, and the straight loop has a 0.45 m/s² bend limit.

| Requested | Case | Achieved maximum | Destination / red stop | Route and painted lines |
| ---: | --- | ---: | --- | --- |
| 2 m/s | [straight loop](connected_speed_final_low_20261104/summary.json) | 1.682 m/s | goal distance 0.205 m | passed; zero overlaps |
| 3 m/s | [straight loop](connected_speed_final_low_20261104/summary.json) | 2.492 m/s | goal distance 0.531 m | passed; zero overlaps |
| 4 m/s | [straight loop](connected_speed_curve_cap_4_20261104/summary.json) | 3.321 m/s | goal distance 0.082 m | passed; zero overlaps |
| 6 m/s | [straight loop](connected_speed_curve_cap_6_20261104/summary.json) | 4.921 m/s | goal distance 0.184 m | passed; zero overlaps |
| 4 m/s | [fixed red](connected_speed_red_4_20261104/summary.json) | 2.536 m/s | minimum front gap 0.683 m | passed; zero overlaps |
| 6 m/s | [fixed red](connected_speed_signal_and_mission_6_20261104/summary.json) | 2.535 m/s | minimum front gap 0.708 m | passed; zero overlaps |
| 4 m/s | [continuous right](connected_speed_continuous_4_20261104/summary.json) | 3.293 m/s | red gap 0.846 m; goal distance 0.732 m | passed; zero overlaps |
| 6 m/s | [continuous right](connected_speed_signal_and_mission_6_20261104/summary.json) | 4.674 m/s | red gap 0.846 m; goal distance 0.731 m | passed; zero overlaps |

The continuous mission reached only about 0.99 m/s during its initial red
approach; the table reports its maximum over the complete route. At the
requested 6 m/s, its maximum corner error was 1.659 m against a 1.75 m limit,
and its goal distance was 0.731 m against 0.75 m. Those small margins and one
run per condition call for repeats. The fixed-red approach is too short to
test red stopping from the requested 6 m/s. Its maximum was only 2.535 m/s.
Painted-line checks sample vehicle corners on marked straight arms; they do
not validate unpainted junction interiors or all positions between samples.

## 2026-11-04 — late crossing with non-force contact

The pedestrian is a pose-driven static model. With its old physical collision
response, the 1.2 m/s request, 2 m entry GUI run recorded contact and 175
painted-centerline overlap samples; the vehicle was visibly shoved sideways.
The same model geometry now has SDFormat `collide_without_contact=true`: Gazebo
still reports contact, but does not generate contact force from the actor.
A single-case rerun recorded contact with zero painted-line overlaps. The old
and new runs had similar entry speeds (0.987 and 0.988 m/s), though exact
timing differed.

The complete [six-condition rerun](late_crossing_no_force_matrix_20261104/summary.json)
replaced the former contact-physics matrix for current interpretation:

| Requested speed | Entry threshold | Actual speed at entry | Contact | Minimum actor-center distance | Centerline overlap samples |
| ---: | ---: | ---: | :---: | ---: | ---: |
| 1.2 m/s | 2 m | 0.986 m/s | yes | 0.325 m | 0 |
| 1.2 m/s | 4 m | 0.949 m/s | yes | 1.064 m | 0 |
| 1.2 m/s | 8 m | 0.301 m/s | no | 3.870 m | 0 |
| 1.6 m/s | 2 m | 1.297 m/s | yes | 0.759 m | 0 |
| 1.6 m/s | 4 m | 1.259 m/s | yes | 0.397 m | 0 |
| 1.6 m/s | 8 m | 0.313 m/s | no | 3.017 m | 0 |

All six event-validity checks passed; edge-line overlaps were also zero.
The [old matrix](late_crossing_matrix_20261104/summary.json) remains as a
historical record but its post-contact distances and lane deviations include
the artificial shove and must not be mixed with current results. `collision`
here is a Gazebo contact/overlap event; the actor may pass through the vehicle
after first contact. This does not measure impact force, injury, or realistic
post-impact motion. Each condition still has only one run.

## 2026-11-04 — crossing response and first-contact demo

The opt-in `config/quality_demo.yaml` connects the late pedestrian scenario
state to a configured front-of-crossing stop. The final 6 m entry
[braking case](quality_demo_brake_6m_20261104/summary.json) started at a
measured 0.826 m/s and passed its predefined checks: initial red stop, no
pedestrian contact, 1.088 m minimum front-bumper-to-crossing gap while the
pedestrian was active (required at least 0.3 m), and 0.013 m/s absolute speed
immediately before crossing completion (required at most 0.15 m/s). Zero
painted-line overlaps were
recorded. Earlier margins of 0.6 and 0.9 m produced only 0.136 and 0.160 m
measured gaps and correctly failed in the earlier 8 m entry runs. A 2.5 m
margin passed but left 2.094 m gap, so the final demonstration uses 1.5 m.

The original 2 m contact-cut attempt
[passed its sensor criterion](quality_demo_contact_final_20261104/summary.json)
but first touched the ego side when the pedestrian was still at `y=-2.85 m`.
That event was visually ambiguous. The revised 5 m entry, no-response
[contact case](quality_demo_contact_front_final_20261104/summary.json) reached
the ego lane center (`y=-1.55 m`) and reported contact with a 0.320 m front
gap at simulation time 18.2 s. The GUI rerun saved `CONTACT`, requested a
Gazebo physics pause at first contact, and held the paused frame for five
seconds before closing. The scenario did not finish the crossing. Its final
acceptance checks now require contact within 0.5 m of the lane center and a
front gap between -0.3 and 0.6 m. This demonstrates contact detection and
cutoff, not impact physics. The braking case uses scenario state and a
configured crossing x, not camera or LiDAR data. These are single deterministic
demonstrations, not search results.
Both cases were also launched with Gazebo GUI enabled and completed with saved
results. A [forward camera frame at contact](quality_demo_contact_front_final_20261104/contact_camera.png)
was captured and visually inspected: the pedestrian occupies the vehicle's
forward view at close range. The external Gazebo GUI view could not be
captured for independent visual assessment. The fixed-pose pedestrian and
cutoff still do not constitute realistic impact animation.

The user later observed that even the front-contact GUI freeze showed a visible
gap. The ego visual mesh extends about 2.042 m forward from `base_link`, while
its box collision extends 2.1 m. The pedestrian jacket extends about 0.215 m
toward the ego, while the original collision cylinder radius is 0.28 m. Thus
the old contact event could precede visible mesh contact by roughly 0.12 m
along the approach, even before sampling and camera effects. An opt-in
0.14 m collision radius for the contact demo leaves the six-condition matrix
geometry unchanged. The [rerun](quality_demo_visual_contact_radius_20261104/summary.json)
still recorded contact near the lane center, with front gap reduced from
0.318 m to 0.166 m. The [new forward frame](quality_demo_visual_contact_radius_20261104/contact_camera.png)
shows the pedestrian closer to the camera. The external GUI view remains
unverified by this agent; visible contact quality is still in progress.

## 2026-11-04 — one continuous connected-grid tour

`connected_grand_tour.yaml` joins the central left, straight, and right
movements with an additional southeast loop. The `grand_tour` case holds the
central signal GREEN, starts at `(-30,-1.75) m`, and requires all 454
waypoints before accepting its return to that starting point. It also checks
the vicinity of all nine junctions, route corridor, final stop, and chassis
overlap with paint on straight arms. This tests configured waypoint following;
it does not make the unsignalized junctions traffic-rule aware.

The [first run](grand_tour_first_20261104/summary.json) exposed an early
completion decision when the vehicle passed its start between loops. The
route monitor now gates completion on the follower's published waypoint
index. With that gate, the [second run](grand_tour_progress_fix_20261104/summary.json)
completed the route and visited every junction, but a south-road edge marking
recorded one overlap sample, maximum `0.00445 m`. Slowing the curve profile
then moved the limiting sample to the east-road right turn: the
[third run](grand_tour_curve_cap_20261104/summary.json) recorded two samples,
maximum `0.02003 m`. Increasing that turn's radius to 4.6 m worsened the
[fourth run](grand_tour_east_radius_20261104/summary.json) to 131 overlap
samples, maximum `0.35837 m`. All four runs are retained as failed candidates;
route completion alone did not satisfy the independent painted-line check.

The [fifth run](grand_tour_cap033_20261104/summary.json) restored the 4.0 m
east turn and set the route's lateral-acceleration limit to 0.33 m/s². The
fixed-GREEN grand tour **passed**: all nine junction regions were visited,
the final goal distance was `0.148 m`, and final speed was `0.028 m/s`.
Maximum chassis-corner route error was `1.618 m` against a `1.75 m` limit;
there were zero route-corridor exits, zero centerline overlap samples, and
zero lane-edge overlap samples. This one deterministic headless run validates
the configured route under fixed GREEN. It is not a visual-quality check or
proof of behavior at other speeds and signal phases.

The first [cycling-signal tour](grand_tour_signal_20261104/summary.json)
recorded an initial RED stop with `0.859 m` front clearance, a completed
pedestrian crossing, no reported contact, and arrival `0.664 m` from the
start. It failed the separate painted-line criterion at the last southwest
turn: one edge-overlap sample measured `0.000855 m`. That run is retained as
a failed integrated candidate; it does not establish repeated signal
compliance at every later approach. The final southwest turn was moved
slightly toward its lane interior for a fresh run.

That [second cycling-signal run](grand_tour_signal_v2_20261104/summary.json)
again passed route completion, initial RED stop, crossing completion, and no
contact. It stopped `0.284 m` from the start. The lane-interior adjustment
introduced 42 centerline-overlap samples, maximum `0.03427 m`, at the final
southwest turn; one separate edge sample measured `0.00425 m` earlier on the
south road. The adjustment was therefore reverted to the fixed-GREEN route
that has a stored zero-overlap pass. The cycling-signal grand tour remains
unverified as a complete lane-compliant case.

## 2026-11-07 — mandatory stop at the unsignalized crossing

The [two-case summary](unsignalized_stop_final_20261107/summary.json) and
[per-run CSV](unsignalized_stop_final_20261107/runs.csv) record fresh headless
Gazebo processes at the painted east-side line (`x=22.75 m`). Both cases
requested 1.2 m/s. The acceptance rule was set before these runs: a measured
stop of at least 1.0 s with the front at least 0.6 m behind the line, a fresh
Gazebo model-state check at entry, no pedestrian contact, and route completion.
The crossing case additionally required an active pedestrian stop, completed
crossing, and actor position beyond `y=4.5 m` when the vehicle entered.

| Case | Measured stop | State and actor at line entry | Minimum front gap while active | Contact | Route |
| --- | ---: | --- | ---: | --- | --- |
| Pedestrian crossing | 7.34 s (7.04 s while active) | `COMPLETED`, `y=5.2 m` | 0.977 m | no | passed |
| No pedestrian | 1.92 s | `NO_PEDESTRIAN`, actor absent | not applicable | no | passed |

Both entry checks had fresh model-state data. The crossing run's minimum
actor-center distance was 7.338 m; the empty run has no pedestrian distance
by definition. Both route monitors reached their goals with zero route
corridor exits; maximum chassis-corner errors were 1.692 m and 1.626 m
against a 1.75 m corridor. The median Gazebo real-time factors sampled during
these individual runs were 0.791 and 0.789. The earlier
`unsignalized_stop_check_20261107/` run tested the stop and release before the
independent monitor required an actor-position check at entry; the final
folder supersedes it for this result. After these runs, the runner was also
given a configuration guard against pedestrian triggers below 8 m, which
would start only after the mandatory stop; the tested default remains 9 m.

The controller uses simulator model states and the configured pedestrian
state, not camera or LiDAR perception. `collision` is a Gazebo contact event;
minimum distance is between actor centers. These two deterministic headless
runs validate the configured behavior, not pedestrian-detection accuracy,
real-world safety, or GUI appearance. The pedestrian still has a fixed pose
while its model moves across the road.

## 2026-11-07 — camera and LiDAR driving decisions

The [new summary](sensor_decisions_20261107/summary.json) and raw per-case
JSON record three fresh headless Gazebo runs using `sensor_decision:=true`.
The original stop, contact, route, and actor-at-entry acceptance checks were
retained. The vehicle decision uses camera and LiDAR observations; independent
monitors use Gazebo truth. Each run requested 1.2 m/s.

| Case | Stop | Actor at line entry | Contact | Route |
| --- | ---: | --- | --- | --- |
| Pedestrian already crossing | 7.14 s | `COMPLETED`, `y=5.2 m` | no | passed |
| Pedestrian waiting at curb | 1.94 s | `ARMED`, `y=-4.25 m` | no | passed |
| Empty crossing | 1.94 s | no actor | no | passed |

In the waiting case, an independent model-state monitor measured the vehicle
center at `x=31.475 m` when crossing started and its rear 0.575 m beyond the
painted crossing's far edge.
It completed crossing later with a 2.50 m minimum measured actor-center
distance. The crossing-first vehicle remained at least 0.977 m behind the
line while the pedestrian was active. Median Gazebo real-time factors were
0.812, 0.813, and 0.812 respectively. The camera node logged
`PEDESTRIAN_CONFIRMED` in a separate live diagnostic crossing, and the
[saved camera frame](sensor_decisions_20261107/pedestrian_camera_sample.png)
and scan were used to calibrate its orange threshold.

For the central signal, camera mode recognized fixed red and stopped with
1.113 m front clearance before the line; fixed green led to full right-turn
route completion. The [red stop result](sensor_decisions_20261107/signal_red_result.json),
[green route result](sensor_decisions_20261107/signal_green_route.json), and
camera node logs are stored with the summary. A first green attempt with the
old near-side fixture lost the lamp near the line and stalled; moving the
fixture beyond the crossing resolved this in the measured re-run. These
tests validate one configured camera angle, lamp placement, pedestrian model,
and LiDAR height. They do not establish general detection accuracy or GUI
visual quality.

## 2026-11-16 — pedestrian gait and unsignalized scene regression

The procedural gait moves four visual-only limb links while the scenario
manager moves the pedestrian. Gazebo link-state samples during `ACTIVE` showed
188 samples and about 0.379 rad of observed angle variation for each leg.
Three [forward-camera frames](pedestrian_gait_20261116/camera_active_2.png)
were inspected and show changing leg poses. The original 0.28 m body collision
cylinder remains the only pedestrian contact shape. This is a simple gait on
the existing block model, not a realistic human animation.

The [stored three-case summary](pedestrian_gait_20261116/summary.json) and raw
per-case results all passed the existing criteria after the model change.
Crossing-first stopped 7.14 s, kept 0.977 m minimum front gap while active,
entered after `COMPLETED`, and finished the route without reported contact.
Vehicle-first stopped 1.94 s, entered with the pedestrian `ARMED` at the curb,
and the actor began crossing with 0.572 m of measured vehicle-rear clearance.
The empty crossing stopped 1.94 s and finished the route. Median simulator
real-time factors were 0.786, 0.786, and 0.812. The comparable pre-change
crossing-first run measured 0.812; one run per condition cannot isolate the
gait's performance cost from normal variation.

The separate [contact-cut regression](pedestrian_gait_20261116/contact_cut/record.json)
also passed: Gazebo reported contact, the scenario stopped on first contact,
and the saved minimum front gap during crossing was 0.160 m. This verifies the
contact event path after changing the model's physics setting; it does not
establish visible mesh contact or impact dynamics.

A separate GUI-enabled crossing run also passed the same behavior checks.
The original [external Gazebo frame after crossing](pedestrian_gait_20261116/gui_after_crossing.png)
kept the ego large but left the pedestrian small at the side of the frame.
Changing only the connected world's GUI follow offset from `(-12, 0, 8)` to
`(-10, -5, 6) m` placed the vehicle, yield line, and crossing actor together
in a [frame during active crossing](pedestrian_gait_20261116/gui_active_three_quarter.png).
That GUI-enabled rerun passed the same behavior checks. The frame shows the
scene composition at one instant; full-motion presentation quality,
contact-gap appearance, and impact behavior remain to be reviewed.
