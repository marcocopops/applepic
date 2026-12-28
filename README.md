# ApplePic

**A simulated robot that finds apples fallen in an orchard, picks them up and brings them back to a depot.**

[![CI](https://github.com/marcocopops/applepic/actions/workflows/ci.yml/badge.svg)](https://github.com/marcocopops/applepic/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic/)

![The robot searching around a tree and picking apples, sped up](docs/media/demo.gif)

## What it does

Apples that fall on the ground are lost if nobody picks them up in time. ApplePic is a proof of concept, in
simulation, of a small autonomous robot (a 60 x 45 cm mower-style base with a camera, an arm and a basket) that
does this job:

1. **Go to the next tree**: one waypoint per tree, with a path around trunks and known obstacles.
2. **Search the ground around it**: the robot circles the tree and keeps a grid of the ground its camera has seen.
3. **Detect** apples in the camera image and locate them on the ground.
4. **Pick** each apple with an SO-101 arm running a skill learned by reinforcement (limits: see [status](#project-status-and-roadmap)).
5. **Next tree**, once the whole ring under the tree has been seen.
6. **Unload** at the depot when the basket is full or the loop is done, then **repeat**.

## Key features

| | |
|---|---|
| ![Overview of the orchard with the robot at work](docs/media/overview.jpg) | ![What the robot camera sees: apples detected and located on the ground](docs/media/camera_detections.png) |
| ![The robot next to apples under a tree](docs/media/closeup.jpg) | ![The robot back at the depot to unload](docs/media/depot.jpg) |

- **Perception**: HSV color segmentation, pixels projected on the flat ground (error at most 1.5 cm), and detection fusion into tracks.
- **Coverage-driven search**: the camera footprint is projected on a 10 cm grid around each tree; the robot leaves once 99.5 % of the ground where apples fall has been seen.
- **Pure-Python mission state machine**, unit tested without ROS.
- **GPS localization**: a home-made EKF on GPS, wheel odometry and gyro, corrected on tree trunks seen by the camera. It still works with a coarse GPS (0.5 m noise + 1 m bias).
- **Bumper**: contacts with unknown obstacles are remembered, and the next path goes around them (A* on a grid).
- **Configurable orchards** generated from YAML: default, hard (tall grass, orange, dark and bruised apples), and with unknown obstacles.
- **Headless end-to-end test** scored against Gazebo: picked apples must really be gone from the world.

## Architecture

```mermaid
flowchart LR
  gz["Gazebo Harmonic<br/>orchard + robot"] -- camera --> det[apple_detector]
  gz -- "odometry, IMU, GPS" --> loc[localizer]
  det -- "apples, trunks" --> mis[mission]
  det -- trunks --> loc
  loc -- "pose (map frame)" --> mis
  gz -- bumper --> mis
  mis -- "/cmd_vel" --> gz
  mis -- "/pick" --> pick["pick_server<br/>(learned policy)"]
  pick -- "joint targets" --> gz
  gz -- "apples in the basket" --> bas[basket]
  bas -- "count, full" --> mis
  mis -- stats --> viz[mission_viz] --> rviz[(RViz)]
```

```mermaid
stateDiagram-v2
  direction LR
  [*] --> GOTO_TREE
  GOTO_TREE --> SEARCH
  SEARCH --> PICK: apple confirmed
  PICK --> SEARCH
  SEARCH --> GOTO_TREE: tree done
  SEARCH --> GOTO_BASE: basket full / loop done
  GOTO_BASE --> UNLOAD
  UNLOAD --> GOTO_TREE
  UNLOAD --> DONE
```

| Package | Role |
|---|---|
| `applepic_description` | Robot URDF: differential base, camera, IMU, GPS, bumper, basket, SO-101 arm |
| `applepic_gazebo` | Orchard world generator (YAML → SDF + ground-truth apple manifest), ros_gz bridge |
| `applepic_perception` | Apple and trunk detection, projection on the ground |
| `applepic_navigation` | Point controller, A* path planning, GPS model, EKF localization |
| `applepic_mission` | Mission state machine, apple tracker, coverage grid, basket sensor, RViz markers |
| `applepic_skills` | Learned grasping skill (ONNX) behind the ROS 2 action `/pick` |
| `applepic_interfaces` | The `Pick` action |
| `applepic_bringup` | Launch files |

More in [`docs/architecture.md`](docs/architecture.md) and the design decisions in [`docs/decisions.md`](docs/decisions.md).

## Quick start

Prerequisites: Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and Gazebo Harmonic
through `ros-jazzy-ros-gz`. A GPU is recommended for camera rendering (tested on NVIDIA only).

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-cv-bridge python3-opencv
git clone https://github.com/marcocopops/applepic.git && cd applepic

make python-deps   # onnxruntime in .python-deps/, needed by the arm (uses uv)
make test   # build + unit tests (~20 s)
make e2e    # full mission headless at 3x real time (~10 min), prints PASS or FAIL
make demo   # full mission with the Gazebo and RViz windows (needs a screen)
```

`make e2e` writes `artifacts/e2e_metrics.json` and a trajectory plot `artifacts/e2e_trajectory.png`. Variants:

```bash
make e2e E2E_SEED=7                                  # other apple positions
make e2e LOCALIZATION=gps GPS_NOISE=0.5 GPS_BIAS=1.0 # coarse GPS
make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_hard.yaml       # tall grass, damaged apples
make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_obstacles.yaml  # unknown obstacles
make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_moved.yaml      # other tree positions
```

An optional `docker/Dockerfile` (`make docker-image`, then `make test USE_DOCKER=1`) builds and passes the unit tests; the
simulation has only been run natively. The container runs as root, so use a separate clone for it. CI runs the build and unit tests in the official `ros:jazzy-ros-base` image.

## Results

Headless runs of `make e2e` (one loop from the depot, 6 trees, capacity 10 apples) on an NVIDIA laptop GPU. Time is
simulated time; runs are not deterministic.

**With the arm** (2026-12-28), default orchard, series of 3 runs: **29 / 29** each time in 987 to 992 s, 185 m, no pick missed.

**Before the arm** (2026-11-12, apples removed from the simulation when the robot reached them; not measured again with the arm):

| Scenario | Apples deposited | Time | Distance | Wall time |
|---|---|---|---|---|
| Default orchard, run 1 | **29 / 29** | 719 s | 184 m | 4 min 18 s |
| Default orchard, run 2 | **29 / 29** | 725 s | 184 m | 4 min 18 s |
| Hard orchard (tall grass, orange, dark and bruised apples) | **29 / 29** | 739 s | 187 m | 4 min 34 s |
| Coarse GPS (0.5 m noise + 1 m bias), default orchard | **28 / 29** | 889 s | 263 m | 5 min 16 s |

With the coarse GPS the localization error against ground truth was 0.65 m on average (95th percentile 1.66 m),
and 3 pick attempts were given up.

| Default orchard: 29/29 | Coarse GPS: estimated (blue) vs true (orange) path |
|---|---|
| ![Trajectory of the robot around the six trees, 29 apples picked](docs/media/e2e_trajectory.png) | ![Trajectory with a coarse GPS: estimated and true paths, one apple left](docs/media/e2e_trajectory_gps.png) |

## Project status and roadmap

**What is simulated or simplified today**
- **The grip is helped.** The arm picks from the camera estimate, but the simulator attaches the apple to the gripper while both
  fingers touch it and squeeze: the strength of the grip on a real apple is not proven.
- The basket is counted from the simulator's poses, and the unloaded apples disappear at the depot.
- The wheels do not collide with apples, so the robot never pushes or crushes them.
- The world is easy: flat ground, plain colors, fixed lighting, tree positions known in advance.
- Navigation uses a home-made controller, EKF and A* rather than Nav2.

**Done with the arm**: a grasping skill learned in Isaac Lab 3.1 (Newton physics), exported to ONNX, run in Gazebo through a ROS 2 action.

**Next** (each step has a criterion checked headless, see [`docs/roadmap.md`](docs/roadmap.md))
1. Perception measured on scenes with traps (red objects, leaves, three lightings), HSV compared with a small learned detector.
2. Validation of the simulated proof of concept: 3 orchards x 3 runs, at least 90 % of apples deposited.
3. A **physical prototype**, targeted for summer 2027.

## How it was built

Most of this code was written by [Claude Code](https://claude.com/claude-code) running unattended, in a loop:
each session starts with an empty context, reads the brief and the progress notes in the repository, implements
the next milestone, checks it headless, commits and hands over. A human sets the goals and reviews between
runs. The brief, the runner script, an audit of what worked and what did not, and the lessons learned are in
[`docs/ai-workflow/`](docs/ai-workflow/).

## License

[Apache-2.0](LICENSE) © Marc-Antoine Meunier
