# Map visual audit and fixes (2026-11-18)

This audit inspected `connected_road.world` in the Gazebo GUI:

- top-down views of all 10 grid junctions, the outer crossing, the link road and the curve;
- driver-eye views of every signal approach and of the curve.

Every change listed here is visual only: paint, pavement, a sign pose and facade
material. No collision geometry, route, signal timing or controller input changed.

The main Random vs Adaptive experiment (`docs/validation/main_experiment_20261118/`)
ran on the previous world. Its hash `346d0a0b…ddbe8a` is recorded in
`docs/validation/scene_freeze_20261117/summary.json`.

## Fixed

| Issue | Cause | Fix | Evidence |
| --- | --- | --- | --- |
| Building windows cut in half at the top/bottom or side edges | OGRE scales a texture about its centre, so an even floor or bay count left half a tile at both edges. 25 of 28 facade materials had an even count. | `city_dressing.py` adds `scroll 0.5` on each axis whose repeat count is even. | `windows_before/after.jpg` |
| Centre line and lane edge lines ran through the central crosswalk (x=-6.8…-3.2) | The main road had no marking gap at that crosswalk. The outer crosswalk already had one. | Gap `(-7, -3)` in the main road markings. | `n_center_before/after.jpg` |
| North crossing sign stood 0.3 m inside the north road arm (x=-1.7, kerb at x=-2) | Inherited from the source world, which had no north arm. | First moved to x=-2.6 on the corner pavement, later to x=-8.3 (see "North-south signals"). This applies to the connected world only. | `n_center_*` |
| Solid south-road edge line drawn across the curve entrance | The outer edge gap list held only the link road. | Edge gap from the curve's outer edge (x=32.25) to the east road's edge. | `curve_start_*`, `drv_curve_in_*` |
| Stair-stepped pavement where the curve merges into the straight road | Pavement was cut by axis-aligned boxes around each curve segment. | The straight road's north pavement is left as grass over x=47…77. | `curve_merge_*` |
| No north edge line over x≈71.3…77 at the merge | The curve's edge paint stops before the straight road's edge resumes. | A short edge segment bridges the gap. | `curve_merge_*` |
| Four zero-area pavement boxes | Coincident cut edges in `sidewalk_rectangles`. | Skipped. | world diff |

The lane monitor's marking file changed in one place: the main road's centre-line intervals
now include the crosswalk gap. Its new SHA-256 is `80765c00…d94c9`.

## Verification after the change

`full_course/` holds a headless full-course run on the fixed world:

| Check | Result |
| --- | --- |
| Route | passed, goal reached |
| Max speed | 8.13 m/s |
| Corridor | 0 samples outside |
| Painted lanes | centre-line overlaps 0, edge-line overlaps 0 |
| Red stop | 0.879 m before the line |

Every value is identical to the frozen baseline. The signal and unsignalized regression cases
were not rerun. The blue sign colour cannot satisfy any camera lamp rule, and no paint moved
near a lamp.

| File | SHA-256 |
| --- | --- |
| `connected_road.world` | `573c09e5…884584d7` (superseded; see the final hash below) |
| `connected_road_markings.json` | `80765c00…ed94c9` |
| `safe_drive_city.material` | `abc7977f…98700` |

## North-south signals (added after the audit, same day)

### What was added

- **Signal faces:** `connected_road.world` now has northbound and southbound signal faces with visors, plus stop lines at y=±6.4 m.
  - Each face is the existing east-west face rotated 90° about the junction, so size and placement match.
  - The lit lamps are flat discs inside visors, so the eastbound camera's lamp windows never see a north-south lamp.
- **Phase logic:** `cross_street_state()` in `traffic_signal.py` gives green only inside the east-west red, with a 1 s all-red at each end.
  - Timed cycle: 7 s green, then 3 s yellow.
  - Held or dilemma-triggered red: north-south stays green.
- **ROS topic:** the phase is published on `/safe_drive/vehicle_signal/north_south_state`. The launch file enables the faces only for `connected_road.world`.
- **Crossing sign:** the north crossing sign moved to x=-8.3 m, mirroring the south sign. Its corner now holds the southbound pole.
- **Routes:** every route enters the junction from the west, so no route uses the north-south approaches.

### Lamp-update fix found during testing

The signal node used to send every lamp move as a simultaneous service call.

- That included a burst before ego odometry existed, while the ego was spawning.
- With 14 lamps this produced one gzserver segfault at spawn and one run where the eastbound red stayed lit under a held green. `ego_camera_before_lamp_fix.png` is that run's camera frame, with the lamp windows drawn.
- Concurrent entity operations had already crashed gzserver earlier in this project.

The node now leaves the world's startup lamps alone until ego odometry exists. After that it moves only the lamps that change, one call at a time, switching lamps off before on.

These two failures came from a handful of runs, so the link to the old update pattern is an inference. It was not measured over many runs.

### Verification

| Check | Result |
| --- | --- |
| Signal regression, `signal/` (`scripts/run_signal_cases.py`, 8 cases) | All 8 passed and no gzserver crashed. |
| Red-stop margins | Fixed red 0.848 m, pedestrian red 0.848 m, camera red 1.282 m. All are identical to `scene_freeze_20261117`. |
| `camera_red_stop` | East-west held red, north-south green. Passed. |
| `camera_green_right_loop` | East-west held green, north-south red. Passed; it had failed before the lamp fix. |
| Full course, `full_course/` | Route passed, 8.13 m/s, 0 lane overlaps, red stop 0.879 m, unchanged. 93 north-south transitions. |
| Dilemma replay, `dilemma_replay/` | Main-experiment random seed 11 runs 001 and 002. Run 001: entered on yellow, collision, 1.494 m (stored 1.493 m). Run 002: stopped before the line, 6.595 m, same as stored. |
| GUI views `ns_signal_*.jpg` | Northbound green, yellow and red in sequence; southbound green. |
| Unit tests | 34 scenario-package tests pass, including the cross-street phase tests. |

The connected-map and unsignalized regression cases were not rerun.

| File | Final SHA-256 |
| --- | --- |
| `connected_road.world` | `e24d797e…2b6249` |
| `connected_road_markings.json` | `80765c00…ed94c9` |

## Found but not changed

- **The two blue crossing signs are blank plates** with no pedestrian symbol.
- **Small notches at the curve's outer edge**, where the 24 straight segments meet.
