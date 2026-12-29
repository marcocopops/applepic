# ApplePic

**A simulated robot that finds the apples fallen in an orchard, picks them up with an arm that taught itself how, and brings them back.**

[![CI](https://github.com/marcocopops/applepic/actions/workflows/ci.yml/badge.svg)](https://github.com/marcocopops/applepic/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic/)
[![Isaac Lab 3.1](https://img.shields.io/badge/Isaac_Lab-3.1-76B900?logo=nvidia)](https://github.com/isaac-sim/IsaacLab)

![One trip: the robot drives around a tree, picks four apples with its arm and unloads them at the depot](docs/media/demo.gif)

<sub>Sped up. Top right: what the robot's camera sees. The basket holds 10 apples; it was limited to 4 for this clip.</sub>

- **29 apples out of 29** brought back, three runs out of three, with no human help.
- The arm learned to pick in **83 minutes on a laptop**.
- Simulation only for now: a real robot is planned for summer 2027. [What is not proven yet](#what-is-not-proven-yet)

## How it works

| 1. See | 2. Search | 3. Pick |
|---|---|---|
| ![The robot's camera image, each apple circled with its position](docs/media/see.gif) | ![Path of the robot around the six trees](docs/media/search.png) | ![The arm picks an apple and drops it in the basket](docs/media/pick.gif) |
| Apples are found by their color. The camera height and angle are known, so a pixel gives a place on the ground, within 1.5 cm. | The robot circles each tree and remembers which ground it has already seen. It leaves once 99.5 % of it is covered. | It stops in front of the apple, looks again, and hands over to the arm. Then it counts the apples in the basket: if there is no new one, it tries again. |

When the basket is full, the robot goes to the depot, unloads, and comes back to the same tree.

## How the arm learned

Nobody programmed the movement. The arm found it by trial and error: this is **reinforcement learning**.

![The same apple, four stages of training: untrained, the arm waves around; at 5 minutes it reaches but does not grasp; at 7 minutes it picks slowly; at 83 minutes it picks fast](docs/media/learning.gif)

1. **Practise.** 4096 copies of the robot try at the same time in [Isaac Lab](https://github.com/isaac-sim/IsaacLab), each with its own apple.
2. **Score.** Getting closer, grasping, lifting and dropping in the basket earn points. Losing the apple or hitting the robot costs points.
3. **Adjust.** After each round, an algorithm (PPO) changes a small neural network so that what earned points happens more often. Then back to 1.

![Hundreds of simulated robots practising side by side](docs/media/crowd.jpg)

The network reads 55 numbers (joint angles, place of the apple, progress of the pick) and moves the 6 motors 30 times per second.

### Learning with perfect sensors is not enough

![Share of picks that succeed during training. With exact sensors: 0 % at 5 minutes, 99 % at 10 minutes. With errors: about 40 % until minute 52, then above 90 % once trained with errors](docs/media/learning_curve.png)

- **Blue:** when the arm knows exactly where everything is, it goes from never to almost always in ten minutes.
- **Orange:** the same arm with realistic errors (apple seen up to a few centimetres off, imprecise joints, stronger or weaker motors) fails more than half the time.
- **Grey area:** so it trains again *with* these errors, different at each attempt. It learns to cope with them: **92 %** success on 1024 picks.

<details>
<summary>How the curve was measured, and a shortcut worth knowing</summary>

- Each dot is a saved version of the network, replayed on 128 picks from the folded position, on grounds it never trained on. A dot can be
  off by about 5 points. One training run only.
- Learning is fast because most practice attempts start in the middle of a pick, from positions recorded with a scripted movement. The arm
  practises the end of the task from the first minute, instead of having to discover it.
- Details: [first training](learning/reports/m17_pick_apple.md), [training with errors](learning/reports/m18_robust_pick.md),
  [commands](learning/README.md).

</details>

## From one simulator to another

```mermaid
flowchart LR
  A["<b>Isaac Lab</b><br/>learn the skill<br/>4096 robots on the GPU"] -- "ONNX file<br/>0.5 MB" --> B["<b>ROS 2</b><br/>action /pick<br/>0.01 ms per decision, CPU"]
  B --> C["<b>Gazebo</b><br/>whole mission<br/>orchard, camera, driving"]
  B -.-> D["<b>Real SO-101 arm</b><br/>planned"]
```

A skill can work only because it exploits a flaw of its simulator. So the mission runs in a second one, Gazebo, with other physics.
At first the arm picked nothing there: motor speeds and finger contacts differed. Once these gaps were
[measured and closed](docs/decisions.md#d32--the-learned-pick-in-gazebo-as-the-action-pick-m21-2026-12-28), it picked 20 apples out of 20, and 28 out of 30 when told a position up to 2 cm wrong.

## What is not proven yet

- **The grip is helped.** In Gazebo, the apple is attached to the gripper while both fingers squeeze it. Holding a real apple is not proven.
- **The skill depends on simulation settings.** The simulator computes contacts 480 times per second. At 960, which should be more accurate,
  success with errors falls from 92 % to 78 %. We do not know why yet, and a real arm could show a similar drop.
- **The basket count comes from the simulator.** It reads the positions of the apples in Gazebo. A real robot would need a sensor, such as a scale.
- **The world is easy.** Flat ground, plain colors, constant light, known tree positions. The wheels pass through the apples.

**Next:** scenes with traps (red objects, leaves, changing light), then nine full missions in three orchards, then the real robot. See the [roadmap](docs/roadmap.md).

## Try it

Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html), [uv](https://docs.astral.sh/uv/), and a GPU for the camera (tested on NVIDIA only).

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-cv-bridge ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers python3-opencv
git clone https://github.com/marcocopops/applepic.git && cd applepic
make python-deps   # onnxruntime, to run the learned skill
make test          # build + unit tests
make demo          # full mission with the Gazebo and RViz windows
make e2e           # full mission without a window, prints PASS or FAIL
```

<details>
<summary>Other orchards and coarse GPS</summary>

```bash
make e2e E2E_SEED=7                                  # other apple positions
make e2e LOCALIZATION=gps GPS_NOISE=0.5 GPS_BIAS=1.0 # coarse GPS
make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_hard.yaml       # tall grass, damaged apples
make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_obstacles.yaml  # unknown obstacles
make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_moved.yaml      # other tree positions
```

</details>

## Under the hood

<details>
<summary>Results in detail</summary>

![The orchard: six trees, apples on the ground and the robot](docs/media/overview.jpg)

One loop from the depot, 6 trees, 10 apples per trip. Time is simulated. Runs are not deterministic.

| Scenario | Apples brought back | Time | Distance |
|---|---|---|---|
| **With the arm**, default orchard, 3 runs | **29 / 29** each time | 987 to 992 s | 185 m |
| Before the arm\*, default orchard, 2 runs | 29 / 29 each time | 719 and 725 s | 184 m |
| Before the arm\*, tall grass, orange, dark and bruised apples | 29 / 29 | 739 s | 187 m |
| Before the arm\*, coarse GPS (0.5 m noise + 1 m bias) | 28 / 29 | 889 s | 263 m |

\* Apples were removed from the simulation when the robot reached them. These scenarios have not been run again with the arm.

With the coarse GPS, the robot corrects its position on the tree trunks it sees (estimated path in blue, true path in orange).

| With the arm, exact position | Before the arm, coarse GPS |
|---|---|
| ![Path around the six trees, 29 apples picked](docs/media/e2e_trajectory.png) | ![Estimated and true paths with a coarse GPS, one apple left](docs/media/e2e_trajectory_gps.png) |

</details>

<details>
<summary>Techniques and packages</summary>

| Package | What it does |
|---|---|
| `applepic_perception` | Apples and trunks found by color (HSV), pixels projected on the flat ground |
| `applepic_navigation` | Driving, A* path around trunks and remembered bumps, position from GPS + wheels + gyro (EKF) |
| `applepic_mission` | State machine of the mission, map of the ground already seen, apple tracking, basket |
| `applepic_skills`, `applepic_interfaces` | The learned skill behind the ROS 2 action `/pick` |
| `applepic_description` | Robot model: 60 x 45 cm base, camera, bumper, basket, [SO-101](https://github.com/TheRobotStudio/SO-ARM100) arm |
| `applepic_gazebo` | Orchards generated from a YAML file |
| `applepic_bringup` | Launch files |
| [`learning/`](learning/) | Training of the skill in Isaac Lab, separate from ROS |

The logic is plain Python, tested without a simulator. `make e2e` checks the score against Gazebo: a picked apple must really be gone from the ground.
More: [architecture](docs/architecture.md), [design decisions](docs/decisions.md).

</details>

## Built with an AI agent

Most of the code was written by [Claude Code](https://claude.com/claude-code), partly alone in a loop: read the notes in the repository, do the next
milestone, check it without a window, commit. A human sets the goals and reviews. [How it works and what went wrong](docs/ai-workflow/).

## License

[Apache-2.0](LICENSE) © Marc-Antoine Meunier. The arm model comes from [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), the training task is adapted from
NVIDIA's [IsaacLabTutorial](https://github.com/isaac-sim/IsaacLabTutorial) (both Apache-2.0).
