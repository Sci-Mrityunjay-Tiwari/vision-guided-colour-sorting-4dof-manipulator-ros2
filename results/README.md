# Published results

Every number in the main README comes from the files in this folder. Each sub-folder holds the raw per-object
CSV, the output of `analyze_results.py` for each run, and the compressed console logs of the runs.

| Folder | Code version | Runs (run_id) | Targets | Trials × objects | Sorted correctly |
|---|---|---|---|---|---|
| `final_slot_drop/` | v1.0.0 (this repository) | `20261216_233536` | camera | 10 × 6 | **59 / 60 (98.3 %)** |
| | | `20261216_235442` | ground truth | 10 × 6 | **59 / 60 (98.3 %)** |
| `baseline_centre_drop/` | pre-release baseline | `20261216_223334` | camera | 10 × 6 | 41 / 60 (68.3 %) |
| | | `20261216_230406` | ground truth | 10 × 6 | 45 / 60 (75.0 %) |

All four runs used the same randomised layouts: `trials:=10 randomize_xy:=0.06 randomize_yaw:=0.5 seed:=1 gui:=false`
on Ubuntu 22.04 / ROS 2 Humble / Ignition Gazebo Fortress 6.18 in a virtual machine (about 105 s per trial).

## What differs between the two folders

The **baseline** is the same system before the placement stage was finalised: every object was released above
the centre of its bin, and the placement check required the object to be below the bin rim. Objects piled up,
so the third object into a bin failed in 11 of 20 camera-run cases (see `docs/images/success_by_bin_order.png`).
The baseline code also recorded `planning_time_s` as 0 (a logging bug), and its CSV lacks the columns
`final_x/y/z` and `grasp_clearance_m`. The baseline is kept as a documented ablation of the placement strategy.

The **final** version releases the 1st, 2nd and 3rd object of each colour at three separate slots of the bin,
corrects the claw position so the hanging object (not the claw) is above its slot, retries higher grasp poses if
the lowest is blocked, and measures planning time separately from execution.

## The one remaining failure (final runs)

Trial 7, `blue_cuboid`, failed at `grasp` in both final runs: no collision-free grasp pose existed because the
open claw intersected the collision cylinder of the neighbouring `green_cuboid`. Objects are modelled in MoveIt
as yaw-free bounding cylinders (the cameras do not estimate orientation), which is conservative for elongated
objects. Since the failure is identical with camera and ground-truth targets, it is a planning-model limitation,
not a perception error.

## Columns of `pick_place_metrics.csv`

See the "Recorded metrics" section of the main README.
