# Quality pass: fixes, measurements, reactive pedestrian and visuals (2026-11-22)

Three groups of changes made on 2026-11-22, with their verification. Group 1's
regression evidence is in `../group1_fixes_20261122/`; everything else is here.

## Group 1: small fixes

| Change | Detail |
| --- | --- |
| Yield monitor log | Contact after the yield result was saved was logged as ERROR on every tick: 136 lines in one occluded run. It is now one warning. |
| `yield.json` | New field `collision_window` states that `collision` covers only the approach, up to line entry or timeout. Later contact is in `safety.json`, which the runners read. |
| README Status | Main experiment, collision audit and dashboard added. |
| Log noise, not changed | `Steering wheel joint not found` comes from the stock Gazebo Ackermann plugin when the model has no steering-wheel joint. Adding a dummy joint would change the vehicle model. `robot_state_publisher ... exit code -2` is the node ending on SIGINT at shutdown. Both are harmless. |

### Regression after group 1

| Suite | Result |
| --- | --- |
| Connected (8 cases) | 7 passed. `grand_tour` and `grand_tour_signal` passed on a rerun with `--timeout-wall 700`. They take about 600 s; the 420 s default timed out. |
| `continuous_right` | Failed the painted-lane check. One sample overlaps an edge line by 0.86 mm, identical to `scene_freeze_20261117` on the previous world. It is a pre-existing marginal case, not a regression. |
| Unsignalized (5 cases) | All passed. `pedestrian_waiting` passed on a rerun after a `gzserver` crash (−11). |

## Group 2: measurements, runner and dashboard

- **`min_body_clearance_m`** (`safety_monitor`). The gap between the ego chassis footprint and the 0.28 m pedestrian cylinder.
  - The footprint is 4.20 × 1.80 m about the model origin and uses the Gazebo yaw.
  - Negative values are overlap depth.
  - `min_distance`, the centre distance used by the risk criterion, is unchanged.
- **Crash retry** in `run_risk_search.py`, via `--crash-retries`, default 1. A run is retried only when Gazebo produced no result. The failed attempt is kept, and retries do not consume budget.
- **Descriptive `contact_type`.** A contact at 1.0 m/s or more is an `impact`; a slower one is a `stopped_contact`. It is added to runner rows; the risk label is unchanged.
- **`scripts/summarize_contact_audit.py`.** Joins the 249-run contact audit with the main experiment, giving `../collision_scene_20261118/contact_types.json`.
- **Dashboard.** The risky-scene table shows contact speed and "충돌 (주행 중)" (moving collision) or "접촉 (정지 차량)" (stopped-car contact). It was checked in the browser for both experiments, with no console errors.

## Group 3: reactive pedestrian, visuals, one-command demo

### Reactive pedestrian (optional, default off)

`scenario.parameters.reaction`: `enabled`, `margin` (0.5 m) and `detour_after_s` (1.5 s). See `docs/scenarios.md`.

The occluded demo scene was run headless, from `config/demo/`, with the stored pilot run 057 parameters:

| Run | Contact | Min centre distance | Min body clearance | End |
| --- | --- | --- | --- | --- |
| Default pedestrian (`occluded_contact/`) | yes, ego 0.007 m/s | 0.27 m (stored 0.27 m) | −1.14 m | crossing completed |
| Reactive, wait only, first version | no | 1.75 m | 0.555 m | `TIMED_OUT` at 35.5 s, because the car and the pedestrian each waited for the other |
| Reactive with walk-around (`occluded_reactive/`) | no | 1.75 m | 0.558 m | waited 1.5 s, walked behind the car to x = 24.18 m, completed at 20.7 s |
| Same, GUI recording | no | not recorded | 0.560 m | `occluded_reactive_frames.jpg` |

The −1.14 m clearance in the default run is not real contact depth. The scripted body has no contact response and keeps walking into the stopped car's footprint.

The first reactive version deadlocked, so the walk-around was added. The first run's files were overwritten by the second; its numbers come from that run's output.

The GUI recording is `data/recordings/demo_20261122/occluded_reactive/clip.mp4`, which is git-ignored.

### World visuals

These are visual only; the collision geometry and `connected_road_markings.json` are unchanged.

- **Crossing signs.**
  - Both blue plates now face along the road instead of across it.
  - Each face carries a white triangle, a walking figure and stripes, made from polyline visuals.
  - The post now stops at the plate's lower edge. The 0.045 m post is thicker than the 0.08 m plate, so a post running through it showed on both faces.
  - Evidence: `sign_*_after.jpg` and `sign_eastbound_driver_before_after.jpg`.
- **Curve outer edge.** The asphalt visuals use the outer-edge chord, which removed the notches between the 24 segments. See `curve_outer_edge_before_after.jpg`.
- **World diff.**
  - Changed: 24 curve asphalt visuals and the 2 plates and posts.
  - Added: 44 pictogram visuals.
  - Removed: none. No collision element changed.
  - `connected_road.world` SHA-256: `a1b5f7db…6ec3a0f`.

### Signal regression on the new world (`signal/`)

All 8 cases passed, including `camera_red_stop` and `camera_green_right_loop`, so the camera lamp reader is not misled by the newly visible sign. Red-stop margins are identical to `scene_freeze_20261117`:

- fixed red: 0.848 m
- pedestrian red: 0.848 m
- camera red: 1.282 m

The connected and unsignalized suites were rerun on the new world on 2026-11-23. See the next section.

### Connected and unsignalized regression on the new world (2026-11-23)

| Suite | Result |
| --- | --- |
| Connected, 8 cases (`connected_after/`, `--timeout-wall 700`) | 7 passed, including `grand_tour` and `grand_tour_signal` on the first attempt. `continuous_right` failed again on one sample overlapping an edge line by 0.86 mm, the same as before the world change. |
| Unsignalized, 5 cases (`unsignalized_after/`) | All passed on the first attempt, with no crash. |

### One-command demo

`scripts/run_demo.py <scene>` uses `config/demo/scenes.yaml`, which holds the frozen pilot parameters plus `occluded_reactive`. Headless runs were made for `occluded_contact` and `occluded_reactive` on 2026-11-22. The other four scenes were run on 2026-11-23 (`demo/`, `demo_*.log`), and all exited 0:

| Scene | Result | Stored pilot run |
| --- | --- | --- |
| `full_course` | Goal reached in 294 s of sim time; no corridor exit; max centre error 0.33 m | — |
| `dilemma_collision` | Collision; ego 2.42 m/s at first contact; min distance 0.78 m; TTC 0.99 s | Collision; 0.51 m; 0.61 s |
| `dilemma_safe` | No collision; 7.11 m; TTC 5.13 s | No collision; 7.11 m; 5.14 s |
| `occluded_safe` | No collision; 7.12 m; TTC 8.94 s | No collision; 7.12 m; 8.96 s |

The `dilemma_collision` outcome matches the stored run. The minimum distance is 0.27 m larger, which is in line with the moving-impact spread in the contact audit, at most 0.24 m. Both values are well below the 2.5 m risk threshold.

## Tests

- colcon: 149 tests, 0 failures.
- scripts: 45 pytest tests, 0 failures.
