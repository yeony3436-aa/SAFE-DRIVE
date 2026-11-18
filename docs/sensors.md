# Ego camera and LiDAR

The ego vehicle now carries two Gazebo Classic simulated sensors. Their
parameters are passed through `safe_drive_sim/launch/simulation.launch.py`.
Two selectable driving modes now use these messages. At the central signal,
`signal_source:=camera` makes the waypoint follower subscribe to the camera
observer instead of the signal-state topic. At the outer crossing,
`sensor_decision:=true` makes it use camera and LiDAR observations instead of
Gazebo actor poses. Waypoints and odometry still provide route tracking and
the fixed scene coordinates used to project the expected signal and crossing.

| Sensor | ROS 2 topic and type | Frame | Default |
| --- | --- | --- | --- |
| Front camera | `/safe_drive/ego/camera/image_raw`, `sensor_msgs/msg/Image` | `camera_optical_frame` | 320×240 RGB, 10 Hz |
| Calibration | `/safe_drive/ego/camera/camera_info`, `sensor_msgs/msg/CameraInfo` | `camera_optical_frame` | Camera calibration message |
| Planar LiDAR | `/safe_drive/ego/lidar/scan`, `sensor_msgs/msg/LaserScan` | `lidar_link` | 360 samples, 360°, 0.2–30 m, 10 Hz |

`base_footprint` is the road-ground projection. `base_link` is 0.75 m
above it. `camera_link` is 1.3 m forward and 0.55 m above `base_link`.
`camera_optical_frame` is colocated with `camera_link`; its +z points
forward, +x right, and +y down. `lidar_link` is 0.95 m above `base_link`.
`robot_state_publisher` publishes the fixed transforms. Gazebo odometry
publishes `odom → base_footprint`; there is no separate `map → odom`
transform in the current scene, and odometry coordinates match the Gazebo
world coordinates used by scenarios.

The sensor rates, image size, and scan samples can be changed through launch
arguments: `camera_rate_hz`, `camera_width`, `camera_height`,
`lidar_rate_hz`, and `lidar_samples`. Keep rates modest until profiling a
larger scene.

The minimal road contains a static orange bollard outside the drivable
corridor at world `(-3.0, -4.65)`. The validation script launches a stationary
ego at `(-15.0, -1.75)`, waits for sensor messages, checks frames, simulated
timestamps and rates, and checks the camera's orange/red pixels and the
LiDAR range in the bollard's expected direction. It also records Gazebo's
`/performance_metrics` real-time-factor samples. Run it from a sourced
workspace with a new output directory:

```bash
python3 ../scripts/validate_sensors.py --output-dir /tmp/safe_drive_sensors_01
```

The [stored validation](validation/sensors_20261103/result.json) passed:
12 camera images and 12 scans; 320×240 `rgb8`; 360 scan samples;
approximately 10.40 Hz camera and 10.00 Hz LiDAR from simulation stamps;
22 red/orange pixels in the saved camera sample; and 11.99 m range in the
bollard sector. The [camera sample](validation/sensors_20261103/camera_sample.png)
visibly contains the road and bollard. Startup performance samples varied;
they do not establish sustained real-time performance. The sensor-target
check demonstrates publication and one visible/returned target, not
object detection or autonomous pedestrian avoidance.

## Scene-calibrated driving observations

`safe_drive_control/sensor_perception` reads RGB image bytes directly (no
OpenCV dependency). In signal mode, odometry and the fixed positions of the
three eastbound lamps define small image windows. Saturated red, yellow, or
green pixels in those windows produce
`/safe_drive/vehicle_signal/observed_state` (`std_msgs/msg/String`). An
ambiguous or stale image produces `UNKNOWN`, which the controller treats as a
stop indication. The signal node still drives the visible lamps and publishes
ground truth for independent validation; the camera-mode controller does not
subscribe to that ground-truth topic. The eastbound fixture is beyond the
painted crossing at `x=-2 m` so the lamps remain in view up to the stop line.
Camera mode uses a 1.6 m commanded stop-line margin to absorb measured
braking lag; the independent red-stop criterion remains 0.6 m.

In crossing mode, odometry transforms LiDAR returns into the known `x=27 m`
crossing corridor. A compact cluster inside the road causes
`/safe_drive/ego/yield_required` (`std_msgs/msg/Bool`) to remain true until
three clear scans. The camera checks for the pedestrian's orange top
near that cluster and publishes `PEDESTRIAN_CONFIRMED` on
`/safe_drive/ego/sensor_observation`; an unclassified LiDAR obstacle still
requires a stop. Stale odometry, image, or scan also requires a stop. The
controller always makes its configured full stop before entering even when
the crossing is empty. It never uses `/safe_drive/gazebo/model_states` or
scenario state in this mode. Independent safety monitors continue to use
simulator truth to measure clearance and contact.

Run from a sourced `ros2_ws` shell:

```bash
ros2 launch safe_drive_bringup signal_intersection.launch.py \
  gui:=true spawn_x:=-25.0 fixed_state:=RED signal_source:=camera
ros2 launch safe_drive_bringup unsignalized_right_turn.launch.py \
  gui:=true sensor_decision:=true
```

The [sensor-decision validation](validation/sensor_decisions_20261107/summary.json)
records fixed red stop, fixed green route completion, three unsignalized
crossing cases, the [camera pedestrian sample](validation/sensor_decisions_20261107/pedestrian_camera_sample.png),
and its matching LiDAR scan. Red and green were visibly classified in camera
node logs. The crossing node logged `PEDESTRIAN_CONFIRMED` during a live
crossing after calibrating the orange threshold against the saved image.
These are controlled-scene color and geometry rules, not a general pedestrian
detector or traffic-signal recognizer. Lighting, camera pose, new actor
clothing, occlusion, and new road geometry require retuning and new tests.
The planar LiDAR sees objects only near its 1.7 m world height; a person of
different height or shape may be missed. The saved runs do not quantify
precision or recall on a varied dataset.

On 2026-11-16 the scene ambient light, sun color and direction, and road
material brightness were raised. The three crossing cases, the camera red stop
and green route, and the bollard sensor target were re-run headless after
that change and passed. The green-route value in that summary was later
invalidated by leftover nodes; a clean re-run is in
[road surface regression](validation/road_surface_20261116/summary.json). See the
[lighting regression summary](validation/lighting_update_20261116/summary.json).
