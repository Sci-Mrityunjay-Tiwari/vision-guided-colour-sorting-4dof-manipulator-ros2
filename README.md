# Vision-Guided Colour Sorting with a 4-DOF (3+1) Manipulator in ROS 2

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E)
![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Ignition%20Fortress-F58113)
![MoveIt 2](https://img.shields.io/badge/MoveIt-2-1F6FB2)
![License](https://img.shields.io/badge/License-Apache%202.0-blue)

A reproducible simulation benchmark for **vision-guided pick-and-place**. Two fixed RGB cameras locate six
colour-coded objects on a table; a small arm with a claw picks each one and drops it into the bin of its colour.
Every attempt is scored against the simulator's ground truth and written to a CSV file, so the experiment can be
repeated 10, 100 or 1000 times with randomised object layouts and analysed statistically.

**Author:** Mrityunjay Tiwari ([mrityunjay.tiwari.sci@gmail.com](mailto:mrityunjay.tiwari.sci@gmail.com))

<!-- Optional: add a screenshot of Gazebo + camera view + RViz as docs/images/simulation_screenshot.png and
     un-comment the next line. -->
<!-- ![Simulation](docs/images/simulation_screenshot.png) -->

![System architecture](docs/images/system_architecture.png)

---

## Contents
1. [Highlights](#highlights)
2. [Results at a glance](#results-at-a-glance)
3. [The robot: why "4-DOF (3+1)"](#the-robot-why-4-dof-31)
4. [Requirements](#requirements)
5. [Install and build](#install-and-build)
6. [Run the experiment](#run-the-experiment)
7. [Run 10, 50, 100 or 1000 randomised trials](#run-10-50-100-or-1000-randomised-trials)
8. [Recorded metrics](#recorded-metrics)
9. [How it works](#how-it-works)
10. [Repository layout](#repository-layout)
11. [Troubleshooting](#troubleshooting)
12. [Publications](#publications)
13. [Credits and licence](#credits-and-licence)

---

## Highlights
- **One command** starts everything: Gazebo, ros2_control, MoveIt 2, the camera detector, RViz and the experiment.
- **Two-camera perception:** HSV colour segmentation, pinhole back-projection onto the table plane and fusion of
  both views. No depth camera or markers are needed. Mean localisation error is about 2 cm.
- **Planned, collision-aware motion:** MoveIt 2 with position-only IK (KDL) and OMPL RRTConnect, with the table,
  bins and detected objects in the planning scene.
- **Randomised, repeatable trials:** objects are reset between trials with seeded random position/yaw offsets.
- **Honest scoring:** grasp and placement are verified against Gazebo ground truth, failures are labelled by the
  pipeline stage where they happened, and an ablation mode replaces camera targets with ground-truth targets.
- **Analysis included:** `analyze_results.py` turns the CSV into summary tables and figures.

## Results at a glance

10 randomised trials × 6 objects per condition (`randomize_xy:=0.06 randomize_yaw:=0.5 seed:=1`):

| Condition | Sorted correctly | Localisation error | Planning time (median) | Commanded motion time |
|---|---|---|---|---|
| Camera targets | **59 / 60 (98.3 %)** | 2.01 ± 0.85 cm (max 3.8 cm) | 0.16 s | 9.0 ± 1.2 s per object |
| Ground-truth targets | **59 / 60 (98.3 %)** | — | 0.15 s | 9.0 ± 1.1 s per object |

A full trial (reset, detection, six pick-and-place cycles) takes about **105 s** in a virtual machine.
Camera and ground-truth targets gave identical outcomes, so the ~2 cm perception error caused no failure in these
layouts. The single failure (same object, same trial in both runs) is a conservative collision model, explained in
[results/README.md](results/README.md).

**Ablation – placement strategy.** Before the final version, every object was released over the bin centre:

![Before and after](docs/images/before_after_success.png)
![Success by order into the bin](docs/images/success_by_bin_order.png)

Raw data, per-run analyses and logs are in [`results/`](results/). Regenerate the README figures with
`python3 scripts/make_readme_figures.py .`.

## The robot: why "4-DOF (3+1)"

| # | Joint | Axis | Range | Role |
|---|---|---|---|---|
| 1 | `joint_1` | Z (base yaw) | ±90° | arm |
| 2 | `joint_2` | X (shoulder pitch) | ±90° | arm |
| 3 | `joint_3` | X (elbow pitch) | ±90° | arm |
| 4 | `joint_4` | Z (claw) | −90°…0° | gripper |
| – | `joint_5` | Z (second finger) | mimics `joint_4` × −1 | not actuated |

The robot has **four actuated degrees of freedom: three for the arm and one for the claw** (two geared fingers
driven by one actuator). The three arm joints place the tool centre point (TCP) anywhere in reachable 3-D space,
but there is no wrist, so the claw's orientation follows from the arm pose. MoveIt therefore uses
**position-only inverse kinematics**. The base CAD model is the open-source *arduinobot* (see
[Credits](#credits-and-licence)), simulated at 10× scale.

![Work cell](docs/images/workcell_top_view.png)

## Requirements

| Item | Version used |
|---|---|
| OS | Ubuntu 22.04 LTS (a virtual machine works) |
| ROS 2 | Humble Hawksbill |
| Simulator | Ignition Gazebo Fortress (tested with 6.18) |
| Packages | MoveIt 2, ros2_control / ros2_controllers, gz_ros2_control, ros_gz, rqt_image_view, OpenCV, NumPy, Matplotlib |
| Hardware | 4+ CPU cores and 8 GB RAM recommended; no GPU required |

Install ROS 2 Humble first by following the [official guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html).

## Install and build

The repository root **is** the colcon workspace.

```bash
# 1. Get the code
cd ~
git clone https://github.com/<your-github-username>/vision-guided-colour-sorting-4dof-manipulator-ros2.git
cd vision-guided-colour-sorting-4dof-manipulator-ros2

# 2. Install dependencies
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y python3-rosdep ros-humble-moveit ros-humble-ros-gz ros-humble-gz-ros2-control \
     ros-humble-ros2-controllers ros-humble-rqt-image-view ros-humble-joint-state-publisher-gui \
     ros-humble-xacro python3-opencv python3-matplotlib
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -y

# 3. Build
colcon build
source install/setup.bash
```

A successful build ends with `Summary: 2 packages finished`. Add the last line to `~/.bashrc` if you want every
new terminal to load the workspace automatically.

## Run the experiment

```bash
# Full experiment, one trial (Gazebo GUI + RViz + camera view)
ros2 launch manipulator_controller pick_place_experiment.launch.py
```

What you should see, in order (allow 1–3 minutes on a virtual machine):
1. `Configured and activated` for `joint_state_broadcaster`, `arm_controller` and `gripper_controller`.
2. `You can start planning now!` (MoveIt is ready). RViz and the camera window open.
3. `TRIAL 1/1`, then `Localised 6/6 objects`.
4. For each object: `--> blue_cube: target (…), error … cm`, the arm moves, then `<-- blue_cube: SUCCESS`.
5. `RUN <run_id>: 6/6 objects sorted correctly (100 %) … Results: ~/pick_place_results/pick_place_metrics.csv`.

Press **Ctrl+C** after the `RUN` line. Other useful variants:

```bash
# Headless Gazebo (faster); RViz and the camera view still open
ros2 launch manipulator_controller pick_place_experiment.launch.py gui:=false

# Bring up the scene only (no automatic motion) - for inspection or screenshots
ros2 launch manipulator_controller pick_place_experiment.launch.py run_experiment:=false

# Ablation: use Gazebo ground-truth positions instead of the cameras
ros2 launch manipulator_controller pick_place_experiment.launch.py use_ground_truth:=true

# Robot model only, with joint sliders (no simulator)
ros2 launch manipulator_description display.launch.py

# Jog the simulated robot by hand: terminal 1, then terminal 2
ros2 launch manipulator_description gazebo.launch.py
ros2 launch manipulator_controller slider_controller.launch.py
```

Analyse what you recorded:
```bash
ros2 run manipulator_controller analyze_results.py                       # all rows
ros2 run manipulator_controller analyze_results.py --run 20261216_233536 # one run_id only
```
This prints a per-object summary and writes `summary.csv` and four figures (success per object, failure stages,
localisation error, cycle-time breakdown) to `~/pick_place_results/analysis/`.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `trials` | `1` | number of trials; objects are reset before each trial |
| `randomize_xy` | `0.0` | uniform random offset of each object's x and y, ± metres |
| `randomize_yaw` | `0.0` | uniform random offset of each object's yaw, ± radians |
| `seed` | `0` | random seed; the same seed reproduces the same layouts |
| `reset_objects` | `true` | teleport objects to their start poses before every trial |
| `use_ground_truth` | `false` | targets from Gazebo poses instead of the cameras (ablation) |
| `planner_id` | `RRTConnectkConfigDefault` | OMPL planner (`RRTstarkConfigDefault`, `PRMstarkConfigDefault` also configured) |
| `gui` | `true` | Gazebo window (`false` = headless, faster) |
| `rviz` / `image_view` | `true` | open RViz / the annotated camera view |
| `run_experiment` | `true` | `false` = scene only |
| `output_dir` | `~/pick_place_results` | where `pick_place_metrics.csv` is written (rows are appended) |
| `shutdown_on_finish` | `false` | close everything when the experiment ends (used by batch runs) |

## Run 10, 50, 100 or 1000 randomised trials

**Up to about 20 trials: one launch.** This reproduces the published result:
```bash
ros2 launch manipulator_controller pick_place_experiment.launch.py \
    trials:=10 randomize_xy:=0.06 randomize_yaw:=0.5 seed:=1 gui:=false
```
Change `trials:=10` to the number you want. Keep the same `seed` to repeat the same layouts. Use a different seed
for new layouts.

**50, 100, 1000 or more: use the batch script.** It splits the run into batches of fresh launches (batch *i* uses
seed `BASE_SEED + i`), runs headless without viewers, keeps going if one batch fails, and analyses everything at
the end:
```bash
scripts/run_batch.sh TOTAL_TRIALS [TRIALS_PER_BATCH] [BASE_SEED] [extra launch arguments]

scripts/run_batch.sh 50                 # 5 batches of 10
scripts/run_batch.sh 100 10 1           # 10 batches of 10, seeds 1..10
scripts/run_batch.sh 1000 20 1          # 50 batches of 20, seeds 1..50
OUTPUT_DIR=~/results_gt scripts/run_batch.sh 100 10 1 use_ground_truth:=true   # ablation, same layouts
RAND_XY=0.04 RAND_YAW=0.3 scripts/run_batch.sh 100                          # gentler randomisation
```

Expected duration at ~105 s per trial (measured in a VM; a native PC is faster):

| Trials | Approximate time |
|---|---|
| 10 | 18 min |
| 50 | 1.5 h |
| 100 | 3 h |
| 1000 | 30 h |

Tips for long runs:
- Write each condition to its own `OUTPUT_DIR`, so the analysis of one condition does not mix with another.
- Every finished object is saved immediately. If you stop a batch run with Ctrl+C, no completed rows are lost.
- Keep `randomize_xy` at or below 0.06 m. Offsets were checked offline for reachability and collision clearance
  up to ±6 cm; larger values can create layouts the arm cannot reach or objects that overlap.
- Stop the VM or PC from sleeping during long runs.

## Recorded metrics

One row per object attempt in `pick_place_metrics.csv`:

| Column | Meaning |
|---|---|
| `run_id`, `trial` | launch time stamp of the run; trial number within the run |
| `object`, `colour`, `shape` | catalogue entry (`config/objects.yaml`) |
| `detected` | object was found by the cameras (or ground truth in the ablation) |
| `det_x`, `det_y` | target position used by the robot (m, world frame) |
| `true_x`, `true_y` | ground-truth position before the pick (m) |
| `det_error_m` | localisation error = distance between the two (m) |
| `success` | `True` only if every stage succeeded **and** the object was verified in the correct bin |
| `failed_stage` | first stage that failed: `detection`, `pregrasp`, `grasp`, `lift`, `grasp_verify`, `transport`, `place_verify`; a suffix `_exec` means the plan was found but its execution failed |
| `placed_in_bin` | ground-truth check: centre inside the inner walls of the correct bin and ≤ 12 cm above its rim |
| `final_x/y/z` | ground-truth object position after the attempt (m) |
| `planning_time_s` | wall-clock time spent in MoveIt planning for this object (s) |
| `motion_time_s` | sum of the commanded trajectory durations (s) |
| `path_length_rad` | joint-space path length of all planned motions (rad) |
| `grasp_clearance_m` | TCP height above the object top at grasp (0.12 m, or a fallback 0.16 / 0.20 m) |
| `cycle_time_sim_s`, `cycle_time_wall_s` | duration of the whole cycle in simulated and real time (s) |
| `targets_source` | `camera` or `ground_truth` |

Ground truth comes from Gazebo's pose stream and is used **only for scoring**, unless `use_ground_truth:=true`.

## How it works

**Perception** (`object_detector.py`). Each camera image is converted to HSV, thresholded for blue and green,
and cleaned with morphological opening and closing. For every blob, the bottom-centre pixel (the object's contact
edge nearest the camera) is back-projected through the pinhole model and intersected with the table plane. The
point is then shifted 8.5 cm along the viewing direction to the object centre. Detections outside the pick zone
are ignored, and detections of the same colour from both cameras within 12 cm are averaged. The experiment
collects detections for 3 s and keeps clusters seen in at least half of the messages.

**Data association.** Each detection is matched to the catalogue object of the same colour whose expected
position is nearest (gate 0.35 m). The match supplies identity, shape and height; the position always comes from
the cameras.

**Motion** (`pick_place_experiment.py`, MoveIt 2). Each motion is planned first, then executed separately, so
planning time and execution failures are measured on their own. The table, bins and objects are in the planning
scene; objects are yaw-free bounding cylinders because orientation is not estimated. Cycle:
open claw → pre-grasp 20 cm above → grasp pose 12 cm above the object top (16 / 20 cm if blocked) → close and
attach → lift → transport to the object's slot in its bin → release.

**Grasping (simulated).** Without a wrist, the claw cannot close around an object lying on the table in a
physically stable way. The grasp is therefore realised with Gazebo's *DetachableJoint* system: closing the claw
creates a fixed joint between the claw and the object (like a suction or magnetic gripper), and releasing removes
it. Pick-and-place logic, motion planning and the effect of the hanging object on placement are all simulated.
Finger-contact grasp physics is not.

**Placement.** Objects of each colour are released over three slots of their bin, not the bin centre. Before
release, forward kinematics predicts where the hanging object is, and the claw is shifted once so that the object
itself is above its slot (landing error below 2 cm in offline checks).

**Tool centre point.** `tool_link` sits at the centre of the region enclosed by the claw, so "TCP at the target"
means "object between the fingers".

## Repository layout

```
├── src/
│   ├── manipulator_description/        robot model, world, MoveIt config, Gazebo launch
│   │   ├── urdf/                       manipulator.urdf.xacro, *_ros2_control.xacro, *_gazebo.xacro
│   │   ├── meshes/                     arduinobot STL meshes (third-party, see NOTICE)
│   │   ├── config/                     objects.yaml, cameras.yaml, SRDF, kinematics, limits, OMPL, controllers
│   │   ├── worlds/pick_place_world.sdf work cell: table, platform, objects, bins, two cameras
│   │   ├── launch/                     display.launch.py, gazebo.launch.py
│   │   ├── rviz/                       display.rviz, experiment.rviz
│   │   └── scripts/release_objects.py  frees all objects from the claw at start-up
│   └── manipulator_controller/         controllers, MoveIt bring-up, perception, experiment, analysis
│       ├── config/manipulator_controllers.yaml
│       ├── launch/                     pick_place_experiment, moveit, controller, slider_controller
│       └── manipulator_controller/     object_detector.py, pick_place_experiment.py,
│                                       analyze_results.py, slider_control.py
├── scripts/                            run_batch.sh, make_readme_figures.py
├── results/                            published CSVs, analyses and logs (see results/README.md)
├── docs/images/                        figures used in this README
├── LICENSE, NOTICE, CITATION.cff
```

Every source file has comments explaining what each section does and why.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Failed to load system plugin [gz_ros2_control-system]` and spawners report `Could not contact service /controller_manager/list_controllers` | `sudo apt install ros-humble-gz-ros2-control`, then `ls /opt/ros/humble/lib \| grep ros2_control-system` must list the library. The launch file adds `/opt/ros/humble/lib` to Gazebo's plugin path. |
| `Gazebo is already running with this world` | `pkill -f "ign gazebo"; pkill -f ruby` and launch again. |
| Nothing moves for minutes on a VM | Use `gui:=false`. Give the VM more CPU cores. Wait for `You can start planning now!`. |
| `Localised 0/6 objects` | Check the camera view (`rqt_image_view /object_detection/image`); the objects must be inside the pick zone. |
| Changes to files have no effect | Rebuild: `colcon build && source install/setup.bash`. |

## Publications

*This section will list peer-reviewed publications based on this work.*

<!-- Add each paper here (title, venue, year, DOI) and a matching `preferred-citation` in CITATION.cff. -->

## Credits and licence

**Robot CAD model.** The CAD model and STL mesh files of the manipulator are from the *arduinobot* of
[**Robotics and ROS 2 – Learn by Doing! Manipulators**](https://github.com/AntoBrandi/Robotics-and-ROS-2-Learn-by-Doing-Manipulators)
by **Antonio Brandi** ([source file](https://github.com/AntoBrandi/Robotics-and-ROS-2-Learn-by-Doing-Manipulators/blob/main/Section5_Control/arduinobot_ws/src/arduinobot_description/urdf/arduinobot_gazebo.xacro)),
used under the Apache License 2.0. Many thanks for making it openly available.

**Everything else** — the work cell and two-camera set-up, perception, motion, experiment and analysis code, launch
and configuration files, results and documentation — was developed for this project by Mrityunjay Tiwari.
[NOTICE](NOTICE) lists exactly which files are third-party.

**Licence.** Copyright © 2026 Mrityunjay Tiwari. Licensed under the [Apache License, Version 2.0](LICENSE). You
may use, modify and redistribute this work, provided you keep the copyright and attribution notices (including
[NOTICE](NOTICE)) and state your changes.

**Citing.** If this repository helps your work, please cite it. GitHub's "Cite this repository" button uses
[CITATION.cff](CITATION.cff).
