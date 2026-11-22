# Pedestrian collision scenes: audit and fixes (2026-11-18)

This audit checked whether the pedestrian collision scenes used in the final demo are credible. It covered the two recorded scenes:

- `pilot_occluded_v2` run_057;
- `pilot_dilemma` run_017.

## What was wrong

| Issue | Evidence |
| --- | --- |
| The visible person walked straight through the car. | `before_walk_through_frames.jpg` |
| After contact the car kept driving. | Dilemma replay without the fix: the ego rolled about 7 m after contact and stopped at the route's end. |

**Why the person walked through the car.** The pedestrian collision cylinder uses `collide_without_contact`, so it only produces contact events. The skinned actor has no collision. Both keep following the scripted path after contact.

**Why the car kept driving.** A zero speed command only lets the Ackermann velocity PID drag the car to rest.

**The occluded "collision" is not an impact.** In every occluded collision (104 of 104 reproduced; see the audit below), the ego had already emergency-braked to rest on the crosswalk. The non-reactive scripted pedestrian then walked into its side.

| Run | Stored min distance | Replay min distance | Ego speed at first contact |
| --- | --- | --- | --- |
| pilot_occluded_v2 run_057 (GUI) | 0.27 m | 0.29 m | 0.01 m/s |
| main_occluded random s37 run_030 | 0.15 m | 0.10 m | 0.002 m/s |
| main_occluded adaptive s37 run_028 | 0.09 m | 0.56 m | 0.004 m/s |
| main_occluded random s11 run_016 | 0.73 m | 0.92 m | 0.001 m/s |
| main_occluded random s11 run_036 | 0.58 m | 0.86 m | 0.006 m/s |

Sources: `occluded_collision/`, `occluded_sample/contact_speed.json`.

The dilemma scene is a moving impact. The ego enters on yellow and hits the pedestrian at 2.50 m/s.

## Changes

- **Visual impact reaction** (`pedestrian_appearance_plugin.cpp`). The plugin detects overlap between the pedestrian cylinder (r 0.28 m) and the ego chassis footprint (4.20 × 1.80 m) and freezes the visible person at first overlap:
  - **Ego ≥ 1.0 m/s:** the person is knocked down along the ego's travel direction, nudged away from the side that was hit.
    - Slide: 1.15 × ego speed, slowing at 4.5 m/s².
    - Tip-over: 0.65 s, eased in.
  - **Slower ego:** the person stops and stands against the car.
  - **Scope:** visual only. The collision body, contact events, LiDAR and every measurement are unchanged.
- **Post-contact stop**, a demo option that is off by default.
  - Launch argument `stop_on_contact:=true` on `signal_intersection.launch.py` and `unsignalized_right_turn.launch.py`.
  - Sets `stop_on_pedestrian_contact` on the waypoint follower.
  - After the first pedestrian contact the follower brakes with a −3.0 m/s speed target until 0.3 m/s, then holds at rest (`contact_brake_command`).
  - `scripts/demo_recording/replay_scenes.py` turns it on; set `REC_STOP_ON_CONTACT=0` to replay the stored behaviour.
- **New raw measurement.** `safety_monitor` now saves `ego_speed_at_first_contact_mps`, the ego planar speed from Gazebo model states at the first pedestrian contact. Classification is unchanged.
- **Replay script.** `scripts/replay_contact_speed.py` re-runs stored runs headless and records that field.

## Verification

| Check | Result |
| --- | --- |
| Dilemma GUI replay (`dilemma_collision/`) | Entered on yellow, same as stored. Contact at 2.50 m/s, min distance 0.234 m. The person falls ahead and to the right of the right front corner and the car stops (`dilemma_knockdown_*.jpg`). |
| Dilemma headless (`headless_dilemma/`), 2 runs | Same contact speed (2.50 m/s) both times. The ego stopped about 0.6 m after contact (x −5.70 m), roughly 5 m/s². |
| Occluded GUI replay (`occluded_collision/`) | Contact at 0.01 m/s. The person stops beside the stopped car (`occluded_stopped_contact_frames.jpg`). |
| Unit tests | 141 colcon tests pass, including `test_contact_brake_brakes_hard_while_rolling_then_holds`. |

With the demo stop on, measurements after first contact can differ from the stored run, for example the minimum distance. The collision judgement and everything before contact are unchanged.

Videos (git-ignored, in `data/recordings/demo_20261118/`):

- `04_dilemma_collision_v2.mp4`
- `02_occluded_contact_v2.mp4`

## Contact-speed audit of all stored collisions

`scripts/replay_contact_speed.py` replayed every stored collision run of the main experiment headless. Results are in `data/experiments/contact_audit_20261118/contact_speed.json`, which is git-ignored with the rest of `data/experiments/`. The replay uses the current world and code, so it re-measures the runs; it does not copy the stored outcomes.

### Results

| Measure | Occluded (`main_occluded`) | Dilemma (`main_dilemma`) |
| --- | --- | --- |
| Stored collisions | 105 (random 32, adaptive 73) | 144 (random 33, adaptive 111) |
| Valid replays | 105 | 144 |
| Replay reproduced the collision | 104. Adaptive s37 run_037 did not collide. | 144 |
| Min distance vs stored, abs. difference | median 0.0001 m, max 1.52 m | median 0.0008 m, max 0.24 m |
| Ego speed at first contact | all below 0.1 m/s; median 0.007 m/s, max 0.092 m/s | 1.92–3.98 m/s; median 2.71 m/s. None below 1 m/s. |

**Occluded:** none of the collisions is a moving impact. In every one the ego had emergency-stopped and the non-reactive pedestrian walked into it. The stored `collision` label is a measured contact, but it should not be presented as the vehicle hitting a pedestrian.

**Dilemma:** every collision is a moving impact at about 2–4 m/s, after the ego entered on yellow.

The risk criterion was defined before the runs and is not changed here.

### Replay problems found and fixed

- **Relative output path.** The first dilemma pass passed a relative output directory, and `signal_intersection.launch.py` resolves a relative `route_config` against the package share directory. The follower ran the default route at about 1.6 m/s, and 0 of 140 runs collided. The occluded launch was unaffected, as its near-identical min distances show. The script now makes the output path absolute, and all 144 dilemma runs were replayed again.
- **gzserver crashes.** Seven replays hit the known intermittent gzserver segfault (exit −11): 1 occluded, 6 dilemma. The script retries any entry without a valid result, and all seven succeeded on the retry.

## Limitations

- **The pedestrian does not react.** It never stops for a car in its path; only the visible actor stops after contact.
- **The fall is a kinematic animation**, not a physical simulation of the impact.
