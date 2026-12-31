# ApplePic

**A simulated robot that finds the apples fallen in an orchard, picks them up with an arm that taught itself how, brings them back, and empties its own crate.**

[![CI](https://github.com/marcocopops/applepic/actions/workflows/ci.yml/badge.svg)](https://github.com/marcocopops/applepic/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic/)
[![Isaac Lab 3.1](https://img.shields.io/badge/Isaac_Lab-3.1-76B900)](https://github.com/isaac-sim/IsaacLab)

![One trip: the robot drives to a tree, picks an apple with its arm, goes on until its crate holds ten apples, drives to the depot, and the arm lays the apples on the ground one by one](docs/media/demo.webp)

<sub>One trip of a full mission, in simulation, sped up (the speed is written at the bottom right). In the corner: what the robot sees, with its head camera or its wrist camera.</sub>

- **58 apples out of 60** brought to the depot in two full missions around six trees (one run in each of two orchards), with nobody helping.
- **Only friction holds an apple**, in the gripper and in the crate. The mission uses the robot's own sensors, never the true positions of the simulator.
- The arm learned to pick in **95 minutes on a laptop** (one training).

Everything here is a simulation. It is the robot planned for summer 2027: [how it was tested, with images](docs/prototype-tests.md), and
[what is not proven yet](#what-is-not-proven-yet).

## How it works

| 1. See | 2. Search |
|---|---|
| ![Image of the head camera: three apples in the grass, circled, with their distance](docs/media/see.jpg) | ![Path of the robot around the six trees, back to the depot three times](docs/media/search.png) |
| Apples are found by their color. The height and the angle of the camera are known, so a pixel gives a place on the ground. | The robot goes around each tree, only as far as needed: it remembers which ground it has already seen. Here, 28 apples of 29: it missed the one on the far right, behind a tuft of grass. |

| 3. Pick | 4. Empty the crate |
|---|---|
| ![The robot stops in front of an apple, the arm picks it and puts it in the crate](docs/media/pick.webp) | ![The arm takes an apple out of the crate and lays it on the ground](docs/media/empty.webp) |
| The arm looks at the apple with the camera on its wrist, then picks it with the skill it learned. If the fingers hold nothing, it looks again. | At the depot, the arm takes the apples out one by one and lays them in rows. The robot backs off when the rows in front of it are full. |

<img src="docs/media/crate_view.jpg" width="330" align="right" alt="The crate seen by the wrist camera: each apple is outlined, even those that touch or are half out of the picture">

**Emptying was the hardest part.** In the crate the apples touch, so their colors run together. The arm looks from up to four places, and the robot searches for the spheres that explain all
these pictures at once (blue circles). It then plans a way for the gripper between the walls and the other apples, moves one apple, and looks again.

On test pictures, 95 % of the visible apples were found within 1 cm (184 of 193).

The picking is learned. The emptying is planned: no training was needed for it.

<br clear="right">

## How the arm learned

Nobody programmed the movement. The arm found it by trial and error: this is **reinforcement learning**.

![The same apple, four stages of training: untrained, the arm waves around; at 8 minutes it reaches but does not grasp; at 10 minutes it picks slowly; at 95 minutes it picks fast](docs/media/learning.webp)

1. **Practise.** 4096 copies of the robot try at the same time in [Isaac Lab](https://github.com/isaac-sim/IsaacLab), each with its own apple.
2. **Score.** Getting closer, grasping, lifting and letting go in the crate earn points. Losing the apple or hitting the robot costs points.
3. **Adjust.** After each round, an algorithm (PPO) changes a small neural network so that what earned points happens more often. Then back to 1.

![Hundreds of simulated robots practising side by side](docs/media/crowd.jpg)

The network reads 55 numbers (joint angles, place of the apple, progress of the pick) and moves the 6 motors 30 times per second.

### Learning with perfect sensors is not enough

![Share of picks that succeed during training. With exact sensors: 0 % at 8 minutes, 97 % at 15 minutes. With errors: about 50 % until minute 38, then about 90 % once trained with errors](docs/media/learning_curve.png)

- **Blue:** when the arm knows exactly where everything is, it goes from never to almost always in a few minutes.
- **Orange:** the same arm with realistic errors (apple seen up to a few centimetres off, imprecise joints, stronger or weaker motors) fails about half the time.
- **Grey areas:** so it trains again *with* these errors, different at each attempt. Last step: it gets a single look at the apple, as on the robot, and
  points for letting go where there is room in the crate. In the end: **92 %** success on 1024 picks.

<details>
<summary>How the curve was measured, and a shortcut worth knowing</summary>

- Each dot is a saved version of the network, replayed on 128 picks from the folded position, on grounds and with crates it never trained on. All are tested on the final version of the task. A dot can be
  off by about 5 points. One training run only.
- Learning is fast because most practice attempts start in the middle of a pick, from positions recorded with a scripted movement. The arm
  practises the end of the task from the first minute, instead of having to discover it.
- Details: [steps 1 and 2](learning/reports/r2_pick_crate.md), [step 3 and tests in Gazebo](learning/reports/r3_pick_gazebo.md),
  [commands](learning/README.md).

</details>

## One skill, several simulators

```mermaid
flowchart LR
  A["<b>Isaac Lab</b><br/>learn the skill<br/>4096 robots at once"] -- "small neural network<br/>(ONNX, 0.5 MB)" --> B["<b>ROS 2</b><br/>the robot's software<br/>see, drive, pick, empty"]
  B <--> C["<b>Gazebo</b><br/>quick tests"]
  B <--> D["<b>Newton + OVRTX</b><br/>realistic world"]
  B -.-> E["<b>Real robot</b><br/>planned"]
```

A skill can work only because it exploits a flaw of its simulator. So the same software and the same network run in two other worlds, without training again.

![The same robot in front of the same apple, in Gazebo on the left and in the realistic world on the right](docs/media/twin.jpg)

- **Gazebo** is light, so tests are quick. But it helps the robot: the apple is attached to the gripper while both fingers squeeze it.
- **The realistic world** has uneven ground, sunlight and shadows, thousands of blades of grass, and no such help. It showed faults that Gazebo had hidden: soil taken for apples, a camera
  that leans with the robot, a wheel caught on a trunk. All the results at the top come from it.

## What is not proven yet

- **Nothing has been tried on a real robot.** The friction of the rubber fingers on an apple is assumed, not measured. In the realistic world, 60 picks of 60 worked; with very slippery fingers (friction 0.45), 19 of 30.
- **Red apples only.** The orchards of these missions have red, dark red and striped apples. Half-green ones are often missed: 21 of 46 were left in six earlier missions in Gazebo.
- **The grass is only drawn.** It hides apples, but it does not slow the wheels nor the fingers.
- **Few runs.** Two full missions, one per orchard. Results change from one run to the next: before two faults were corrected, the same mission gave 28 apples of 29 once, and 10 the next time.
- **The world is known in advance:** positions of the trees, a precise GPS (2 cm), the colors of the crate. With a wrong exposure of the camera, the robot can see apples in an empty crate.
- **It is slow.** Emptying the crate takes almost half of a mission of 34 to 38 minutes (simulated time).
- **An apple that falls on the way is not looked for.** None fell in these two missions, one of 60 did in the tests of the emptying.
- **The skill depends on simulation settings.** With contacts computed twice as often, which should be more accurate, success in training falls from 92 % to 88 %.

**Next:** half-green apples, a faster emptying, more runs, then the real robot. See the [roadmap](docs/roadmap.md).

## Try it

Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html), [uv](https://docs.astral.sh/uv/), and a GPU for the cameras (tested on NVIDIA only).

**Start with Gazebo**, the light one:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-cv-bridge ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers python3-opencv
git clone https://github.com/marcocopops/applepic.git && cd applepic
make python-deps   # onnxruntime, to run the learned skill
make test          # build + unit tests
make demo          # full mission with the Gazebo and RViz windows
make e2e           # full mission without a window, prints PASS or FAIL
```

In Gazebo the simulator takes the apples out of the crate, not the arm.

<details>
<summary>Then the realistic world, with the arm that empties the crate</summary>

- An NVIDIA RTX card is required (tested on a laptop RTX 5070 with 8 GB of memory, and 16 GB of RAM).
- Disk: 3.4 GB for this world, and about 25 GB for the learning project, which holds the planner of the emptying.
- It uses NVIDIA OVRTX, downloaded by `uv` under the NVIDIA Software License. This repository is Apache-2.0 and does not contain it.
- There is no window: the mission is recorded, then filmed with any camera.

```bash
(cd learning && ./scripts/setup_third_party.sh && uv sync --locked)
(cd sim_newton && uv sync --locked && scripts/fetch_assets.sh)
SIMULATOR=newton UNLOAD=arm LOCALIZATION=gps ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_red.yaml \
  OUT=artifacts/mission WORLD_ARGS="--joint-error 0.01" scripts/e2e_mission.sh 0.85 3600 1 10 4500 42
```

The first start compiles the shaders: it is long, and it is not stuck. Only the first tree: add `TREES=1`. How to film it: [`sim_newton/`](sim_newton/README.md).

</details>

<details>
<summary>Other orchards and coarse GPS, in Gazebo</summary>

```bash
make e2e E2E_SEED=7                                  # other apple positions
make e2e LOCALIZATION=gps                            # precise GPS instead of the exact position
make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_real.yaml       # apples all different, grass everywhere
make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_hard.yaml       # tall grass, damaged apples
make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_obstacles.yaml  # unknown obstacles
make e2e LOCALIZATION=gps GPS_NOISE=0.5 GPS_BIAS=1.0 # coarse GPS
```

The last three were made for an earlier robot and have not been tried again with this one.

</details>

## Under the hood

<details>
<summary>Results in detail</summary>

One loop from the depot, 6 trees, 10 apples per trip. Time is simulated. Runs are not deterministic.

| World and orchard | Apples brought back | Time | Runs |
|---|---|---|---|
| **Realistic world**, red apples, precise GPS, the arm empties the crate | **28 / 29 and 30 / 31** | 2048 and 2252 s | 1 per orchard |
| Gazebo, default orchard, exact position | 24, 28 and 28 / 29 | 1000 to 1075 s | 3 |
| Gazebo, apples all different (a quarter half green), precise GPS | 163 / 184, worst run 25 / 32 | | 2 in each of 3 orchards |

| Parts, realistic world | Result |
|---|---|
| Ten apples given to the arm, six times | 60 of 60 picked |
| Three full crates emptied at the depot, twice | 60 of 60 on the marked area |
| Uneven apples taken out of twelve full crates, places known within 1 cm | 119 of 120 |

In Gazebo, the simulator empties the crate. In the two missions of the realistic world, no pick was missed and nothing was lost at the depot; both apples left on the ground were never approached.

</details>

<details>
<summary>Techniques and packages</summary>

| Package | What it does |
|---|---|
| `applepic_perception` | Apples and trunks found by color (HSV), pixels projected on the ground |
| `applepic_navigation` | Driving, A* path around trunks and remembered bumps, position from GPS + wheels + gyro (EKF) |
| `applepic_mission` | State machine of the mission, map of the ground already seen, apple tracking, rows of apples at the depot |
| `applepic_skills`, `applepic_interfaces` | The arm: ROS 2 actions `/pick` (learned) and `/unload` (planned) |
| `applepic_description` | Robot model: 62 x 63 cm base, two cameras, bumper, crate, [SO-101](https://github.com/TheRobotStudio/SO-ARM100) arm |
| `applepic_gazebo`, `applepic_gz_plugins` | Orchards generated from a YAML file, rolling resistance of the apples |
| `applepic_bringup` | Launch files |
| [`learning/`](learning/) | Training of the skill in Isaac Lab, separate from ROS |
| [`sim_newton/`](sim_newton/) | Realistic world: Newton physics, OVRTX images, same ROS 2 topics as Gazebo |

The logic is plain Python, tested without a simulator. An apple counts only when it really lies at the depot, whatever the robot believes.
More: [architecture](docs/architecture.md), [design decisions](docs/decisions.md).

</details>

## Built with an AI agent

Most of the code was written by [Claude Code](https://claude.com/claude-code), partly alone in a loop: read the notes in the repository, do the next
milestone, check it without a window, commit. A human sets the goals and reviews. [How it works and what went wrong](docs/ai-workflow/).

## License

[Apache-2.0](LICENSE) © Marc-Antoine Meunier. The arm model comes from [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), the training task is adapted from
NVIDIA's [IsaacLabTutorial](https://github.com/isaac-sim/IsaacLabTutorial) (both Apache-2.0). Bark, soil and sky: [Poly Haven](https://polyhaven.com) (CC0).
This is a personal project, not affiliated with NVIDIA.
