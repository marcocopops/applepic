# Roadmap

What is done and what comes next. Each milestone has a criterion checked headless; the full criteria are in
[`ai-workflow/KICKOFF.md`](ai-workflow/KICKOFF.md). Design decisions D1 to D22 are in [`decisions.md`](decisions.md).

## Done

### M0 to M8: a working mission loop (2026-10-26)
- **M0 Infrastructure:** ROS 2 workspace with 6 `ament_python` packages, Makefile, optional Dockerfile. Headless camera rendering works.
- **M1 Orchard:** YAML-driven SDF generator, 6 trees, 29 apples, apple manifest as ground truth.
- **M2 Robot:** differential base, camera, visual basket, gripper frame, gz plugins, ros_gz bridge.
- **M3 Navigation:** home-made point controller and tree loop, 40.5 m, never within 2 m of a trunk.
- **M4 Perception:** HSV segmentation and flat-ground projection, error at most 1.5 cm, no false positive on this world.
- **M5 Picking:** magic gripper (apple removed within 7 cm, using ground truth), basket capacity, apple tracker.
- **M6 Mission:** pure state machine GOTO_TREE, SEARCH, PICK, GOTO_BASE, UNLOAD, DONE.
- **M7 End to end:** `make e2e` at RTF 3, scored against gz: 29/29, 888 s at first.
- **M8 Demo:** `make demo` with Gazebo GUI, RViz markers and HUD; `scripts/check_demo.sh`.

### M9: robustness (2026-10-26 to 2026-10-30)
- **Session 10, coverage-driven search (D11):** 888 s down to 656 s, 29/29.
- **Session 11, other orchards (D12):** seeds 42, 7, 123, 2024: 128/128 apples after four fixes (blind zones, chassis height, caster over apples, gripper freezing on the GIL). Mission back up to 725 s on the default orchard.
- **Session 12, GPS (D13, D14):** home-made EKF on GPS, wheels and gyro. RTK 29/29; 0.5 m + 1 m bias: 23/29 FAIL.
- **Session 13, trunks (D15):** pose correction on trunks seen by the camera, `ANCHOR` state. Coarse GPS: 84/87.
- **Session 14, hard orchard and bumper (D16, D17):** grass and apple variants 29/29 after fixes; bumper against stuck robots. Coarse GPS: 82/87.
- **Session 15, obstacles (D18, D19):** remembered bump points; wheels go through apples. Obstacles + coarse GPS: 71/87.
- **Session 16, grid search (D20):** A* around bump points, unreachable trees put off. Obstacles + coarse GPS: 83/87, one run per seed.

### Re-scoping (2026-11-01)
Audit in [`ai-workflow/audit.md`](ai-workflow/audit.md). Roadmap rewritten around a real arm and gripper (M10 to M23), decision D21.

### Second re-scoping (2026-12-26)
SO-101 arm and a grasping skill learned in Isaac Lab 3.0 instead of MoveIt and a custom arm (M10 to M25), decision D22.

### Foundations (from 2026-12-27)
- **M10 Validation series:** `scripts/e2e_series.sh`, median and minimum over several runs (D23); default orchard 29/29 three times, 722 s. `check_demo.sh` waits for the first unload.
- **M11 Orchard config:** launch argument `orchard_config` reaches `mission`, `localizer` and `mission_viz` (D24); `orchard_moved.yaml`: 14/29 without the fix, 29/29 with it.
- **M12 Clean-up:** superseded picker, waypoint follower and their tooling removed; Docker kept, build and unit tests verified in the image (D25); default orchard 29/29, 721 s.
- **M13 Split of `mission.py`:** 667 to 399 lines, parts in pure modules (D26); same commands as the old code on 276,702 simulated steps; default orchard 29/29 three times, 725 s.

### Learned grasping skill (from 2026-12-27)
- **M14 Learning environment:** `learning/` on Isaac Lab 3.1.0 (D27); NVIDIA's SO-101 vial task trained in 32 min within 1.8 GB of VRAM, 1020/1024 successes.
- **M15 ONNX export:** same actions as torch within 2.1e-6, 0.010 ms per step on the laptop CPU.
- **M16 Payload and reach:** GO. Arm on a shelf at the front left corner (D28), 24 x 24 cm pick zone, most loaded joint at 49 % with 250 g; needs 12 V servos and rubber pads.
- **M17 Apple pick task:** reach, grasp, drop in the basket, fold; 0.996 success over 1024 starts (D29), 6.4 s per apple, trained in 52 min.
- **M18 Robust pick:** 0.924 success with camera, encoder and motor errors, 0.995 without; ONNX policy committed (D30). 0.775 at 960 Hz physics, unexplained.
- **M20 Arm in Gazebo:** official SO-101 URDF on the robot, same poses as Isaac Lab, joints driven by gz_ros2_control (D31); default orchard 29/29, 730 s.
- **M21 Policy as an action:** `/pick` runs the learned policy in Gazebo; 20/20 apples in the basket, 28/30 with positions up to 2 cm wrong (D32).
- **M22 Arm in the mission:** the mission calls `/pick` with the position seen by the camera; magic gripper removed (D33); default orchard 29/29 three times, no pick missed, 990 s.

## Next

### Foundations
- [x] **M10** Validation series: several e2e runs per scenario, median score; `check_demo.sh` waits for a first unload.
- [x] **M11** Orchard config passed to every node (latent bug: some nodes always read the default orchard).
- [x] **M12** Remove superseded code (`apple_picker`, `waypoint_follower` and their scripts).
- [x] **M13** Split `mission.py` (667 lines) before the arm goes in.

### Learned grasping skill (Isaac Lab 3.1, Newton, in `learning/`)
- [x] **M14** Learning environment: `uv` project, GPU check, NVIDIA's SO-101 tutorial task trained within 8 GB of VRAM.
- [x] **M15** Policy exported to ONNX, same actions as torch, CPU inference under 5 ms.
- [x] **M16** Payload and reach study of the SO-101 on the chassis with a 250 g apple: GO or NO-GO.
- [x] **M17** Apple pick task, state-based: at least 90 % success in Isaac Lab.
- [x] **M18** Policy robust to perception and hardware error: at least 85 % success with all perturbations.
- [ ] **M19** Wrist-camera student (optional): at least 75 % success.

### Sim-to-sim in Gazebo
- [x] **M20** SO-101 on the Gazebo robot, joints driven through gz_ros2_control.
- [x] **M21** Policy as a ROS 2 action `/pick`, apple attached only when both fingers touch it: at least 8 of 10 in the basket.
- [x] **M22** Arm in the mission; the magic gripper and its use of ground truth are removed.

### Perception
- [ ] **M23** Auto-labelled dataset (at least 3000 images) and trap scenes (red non-apple objects, leaves, three lightings).
- [ ] **M24** Learned detector with a permissive license compared with HSV; used only if it is better on the trap scenes.

### End of the simulated POC
- [ ] **M25** Validation: 3 orchards x 3 runs with the learned arm skill, median at least 90 % of apples deposited.

## After the POC
Physical prototype targeted for summer 2027, driven by the human:
- **H1** Print and assemble an SO-101 follower arm; check it lifts a 250 g apple.
- **H2** Run the ONNX policy on the real arm on a bench, with real apples and a simple wrist camera.
- **H3** Fine-tune on the real arm with LeRobot HIL-SERL, driven with a gamepad.
- **H4** Mount the arm on the physical base, with a Raspberry Pi 5 class computer.
