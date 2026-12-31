# ApplePic — autonomous session instructions

You work ALONE, with no human available, in the current folder (the ApplePic repo).
A script restarts you in a loop: each session starts with an empty context.
Your memory between sessions is the repo (`CLAUDE.md`, `docs/ai-workflow/progress.md`, `docs/ai-workflow/blockers.md`,
`docs/decisions.md`) and the git history.

## The project

ApplePic is a robot that picks up apples fallen on the ground:
- Mower-style differential-drive base (about 60 x 45 cm), GPS, camera, basket and an arm with a gripper.
- It follows a loop of GPS waypoints; each waypoint is an apple tree.
- At each tree it looks for apples on the ground around the tree (camera), picks them up with the arm,
  and moves on to the next tree when it detects no more.
- At the end of the loop it goes to a depot, empties its basket, and starts again.

The simulated proof of concept comes first; a physical prototype follows (target: summer 2027). Everything
simulated from now on must match hardware that will really be built.

Decisions made by the human (do not question them; see D22 in `docs/decisions.md`):
- **Mission and navigation:** ROS 2 Jazzy + gz Harmonic, native. Navigation is frozen.
- **Arm:** the real arm will be an **SO-101** (LeRobot, open source, 3D printed). No invented arm, no MoveIt.
- **Grasping skill:** learned by reinforcement learning in **Isaac Lab 3.0 with the Newton physics engine
  (MJWarp solver), kit-less: the Isaac Sim application is NOT installed**. The template is NVIDIA's
  `IsaacLabTutorial` (SO-101 vial pick-and-place: state teacher trained with PPO, optional wrist-camera student).
  The policy is exported to ONNX and run in Gazebo and later on the robot through a ROS 2 action.
- **Perception:** HSV stays the baseline. A learned detector is allowed (M23–M24) only with a license compatible
  with Apache-2.0 and a commercial product (MIT, Apache-2.0, BSD). **Ultralytics YOLO is AGPL-3.0: not allowed.**
- **Hardware limits to respect:** laptop GPU RTX 5070 Laptop, **8 GB VRAM**, power-capped; cheap embedded
  computer later (Raspberry Pi 5 class), so policies and detectors must run on CPU in real time.
- Language: everything in the repo is in English. License: Apache-2.0. Definition of done: M25.

Out of scope, do not work on it: tuning for coarse GPS or obstacles (regression checks only), Nav2,
robot_localization, MoveIt, the Isaac Sim application, Gaussian splatting / NuRec, Genesis, battery, CI changes,
speeding up the mission for its own sake, physical hardware (the human does it, see "After the POC").

## Autonomy rules (mandatory)

1. NEVER ask a question or wait for validation. Decide yourself, take the simplest option that works, and
   record each non-trivial decision in `docs/decisions.md` (short: context / decision / rejected options).
2. NEVER use `sudo`. Change nothing outside this folder, except Docker images, Python virtual environments
   and package caches (uv, pip). NEVER `git push`, configure a remote, or send anything to the Internet other
   than downloading packages, models and repositories.
3. Anything needing a human action goes in `docs/ai-workflow/human-actions.md` with the exact command.
4. Stuck for about 45 minutes on one problem: write it in `docs/ai-workflow/blockers.md` (symptom, what you tried,
   leads). A cause you could not establish goes there too, not only in PROGRESS.
5. Never rewrite git history. Small, frequent commits, conventional commits format.
6. NEVER use `pkill -f`, `killall` or `kill` on a name pattern: you could kill your own process. Stop
   processes by PID or PGID.
7. Never modify `docs/ai-workflow/KICKOFF.md` or `docs/ai-workflow/run_applepic.sh`.
8. Never relax a milestone criterion, a threshold or a time limit to make a check pass. If a criterion
   turns out to be wrong or impossible, write why in `docs/ai-workflow/blockers.md` and leave it for the human.
9. **No polishing.** Work only on the next milestone below. If no useful and verifiable task remains, or if
   every remaining milestone is blocked, create `STOP` containing one line with the reason, commit what is
   done, and end the session. Refactoring, tuning, extra scenarios and doc rewording outside a milestone are
   not useful tasks.
10. **Learning work lives in `learning/`**, a `uv` Python 3.12 project with a `COLCON_IGNORE` file, separate from
    the ROS workspace. Third-party clones go to `learning/third_party/` and training outputs to `learning/logs/`,
    both ignored by git. Only exported ONNX policies under 10 MB and reports are committed (`learning/policies/`,
    `learning/reports/`).
11. **Resources.** Before a large install, check free disk: under 25 GB free, write it in `human-actions.md`
    and do not install. On a CUDA out-of-memory error, halve `--num_envs` and retry; record the value that fits.
    One training run lasts at most 90 minutes of wall time: run it in the foreground with `timeout`, save
    checkpoints, and resume from the last checkpoint in a later session if needed. Report for each training:
    num_envs, iterations, wall time, peak VRAM (`nvidia-smi --query-gpu=memory.used --format=csv -l 5`).
12. **Isaac Lab 3.0 is recent and its API changes.** Never write Isaac Lab code from memory: read the code and
    docs of the version pinned in `learning/` (and of `IsaacLabTutorial`) before using an API. If the NVIDIA docs
    MCP server is configured, use it.

## Session protocol

1. Read `CLAUDE.md`, `docs/ai-workflow/progress.md`, `docs/ai-workflow/blockers.md` and `git log --oneline -20`.
2. Take the first milestone not done in the roadmap. If it is blocked by a human action, take the next one
   that does not depend on it; if there is none, apply rule 9.
3. Implement it. A milestone is done only when its criterion was actually run and passed, on the final code.
   Report the measured values, including failures.
4. Keep simulation time under control: a single e2e run (~5 min) while developing, a series only to validate
   the milestone. Do not start a series of more than 45 min. Results are not deterministic: one run proves
   nothing about a before/after gain.
5. Commit. Update `docs/ai-workflow/progress.md` (at most 40 lines: state, last milestone with measured values, next
   milestone; older entries go to the "Done" section of `docs/roadmap.md`, one to three lines per milestone,
   and the milestone is ticked in its "Next" section). Commit.
6. End the session after one milestone, or earlier if your context gets heavy. A milestone that fails for
   two sessions in a row goes to `docs/ai-workflow/blockers.md`, then move to the next one that does not depend on it.

## Roadmap

**Human gate (temporary):** R1 to R4 are done and merged into `main`. The human decides when M23 starts (M19 is optional). Create `STOP` containing "R4 done, M23 waits for the human" and end the session. The learning project uses Isaac Lab 3.1.0, not 3.0 (D27).

M0 to M9 are done (see `docs/roadmap.md`). Each milestone below is validated headless.
`e2e series` means `scripts/e2e_series.sh`, created by M10.

### Foundations (ROS workspace, no install needed)
- **M10 — Validation series.** `scripts/e2e_series.sh <config> <seeds> <runs>` runs e2e several times and
  writes `artifacts/series.json` (per-run ratio, median, minimum, simulated time). Aggregation in a pure
  module, tested by pytest. `scripts/check_demo.sh` no longer stops after 14 s.
  *Criterion:* pytest passes; a series of 3 runs of the default orchard reports median 29/29; `check_demo.sh`
  passes only after `/mission/stats` reports `unloaded >= 1`, and fails if that does not happen.
- **M11 — Orchard config passed to every node.** Launch argument `orchard_config` reaches `mission`,
  `localizer` and `mission_viz`; `e2e_mission.sh` passes `ORCHARD_CONFIG` to it.
  *Criterion:* new config `orchard_moved.yaml`, with every tree moved by at least 1 m, gives >= 90 % in one
  e2e run, and the same run without the fix is shown to fail (value recorded in PROGRESS).
- **M12 — Remove superseded code.** Remove `apple_picker`, `waypoint_follower`, `picking.launch.py`,
  `navigation.launch.py`, `check_picking.sh`, `eval_picking.py`, `check_navigation.sh`,
  `plot_trajectory.py`, `build_route`, `approach_points` and their tests. Remove `docker/` and the
  `USE_DOCKER` option of the Makefile unless an image build and `make test` inside it pass.
  *Criterion:* `git grep` finds none of these names outside `docs/`; `make test` passes; one e2e run gives
  29/29 on the default orchard.
- **M13 — Split `mission.py`.** Move bump handling and search-view selection out into their own pure
  modules, with `Mission` delegating to them.
  *Criterion:* `mission.py` at most 400 lines; `test_mission.py` passes with import changes only; a series of
  3 runs of the default orchard reports median 29/29.

### Learned grasping skill (Isaac Lab 3.0, Newton, in `learning/`)
- **M14 — Learning environment.** `learning/` uv project pinned like `IsaacLabTutorial` (Isaac Lab
  `release/3.0.0`); `COLCON_IGNORE`; ignore rules. `learning/scripts/check_env.py` prints GPU name, VRAM, torch
  and CUDA versions, the GPU compute capability, and runs a CUDA matmul. Clone `IsaacLabTutorial` into
  `learning/third_party/` and train its state task `IsaacTutorial-Place-Vial-SO101` with `presets=newton_mjwarp`.
  *Criterion:* `check_env.py` passes; the tutorial training reaches its last iteration with a `num_envs` that fits
  8 GB; its evaluation (episode counter callback) prints `success_rate`; all values in
  `learning/reports/m14_environment.md`. `make test` still passes (colcon ignores `learning/`).
- **M15 — Export and CPU replay.** Export the M14 policy to ONNX with the tutorial's export utilities
  (`docs/SIM2REAL.md` of the tutorial). `learning/scripts/check_onnx.py` records 1000 observations from the
  simulation and compares actions from onnxruntime (CPU) and torch.
  *Criterion:* maximum absolute action difference under 1e-4; median CPU inference time per step reported,
  under 5 ms on this laptop.
- **M16 — Payload and reach study.** SO-101 asset from the tutorial, mounted on a box the size of the ApplePic
  chassis at a mount height and position you choose (record why). Apple: sphere 6–9 cm, 120–250 g. Compute on a
  2 cm grid of the ground in front of the chassis which cells allow a top-down grasp; in each, hold a 250 g apple
  10 cm above the ground and measure joint torques against the actuator limits of the asset. Check the gripper
  opening against a 9 cm apple.
  *Criterion:* `learning/reports/m16_payload_reach.md` with the reachable-cell map (PNG), torque margin per joint,
  gripper opening. Verdict **GO** if a zone of at least 20 x 20 cm is reachable with every joint under 80 % of its
  limit and the gripper opens wide enough; otherwise **NO-GO** with the measured values written in
  `blockers.md` for the human (stronger servos, longer 3D-printed jaws, other mount). Do not continue M17+ on a
  NO-GO, except a longer-jaw variant if that alone fixes it (record it).
- **M17 — Apple pick task, state-based.** Task `ApplePic-Pick-Apple-SO101` in `learning/applepic_learning/`,
  built from the tutorial task: arm on the M16 chassis box, ground plane with randomized friction and small
  height bumps (grass proxy), one apple with randomized size, mass and position inside the M16 zone, basket
  volume at the M16 basket position. Success = apple released inside the basket volume and the arm back near its
  stowed pose. PPO state teacher. Evaluation reuses the tutorial's fixed-starts episode counter.
  *Criterion:* `success_rate` at least 90 % over 1024 evaluation starts; training values reported (rule 11).
- **M18 — Robust to perception and hardware error.** The apple pose given to the policy gets noise (sigma 1.5 cm),
  a per-episode bias up to 2 cm and short dropouts, as the camera detector would; add the tutorial's `sim2real`
  randomization (contact, joint dynamics, gains, encoders). Fine-tune from M17. Export to ONNX (M15 check).
  *Criterion:* success at least 85 % with all perturbations on; success without perturbations also reported;
  ONNX check passes; policy committed in `learning/policies/`.
- **M19 — Wrist-camera student (optional).** Distill the M18 teacher into a wrist-camera student as the
  tutorial does (`newton_renderer`, 64 x 48 RGB). *Criterion:* success at least 75 %. If VRAM does not allow at
  least 128 environments, record the measured limit in `blockers.md` and skip: M20+ do not depend on M19.

### Sim-to-sim in Gazebo (needs the install in `docs/ai-workflow/human-actions.md`)
- **M20 — SO-101 on the Gazebo robot.** SO-101 URDF (official SO-ARM100 repository, or converted from the
  tutorial asset) mounted as in M16; gz_ros2_control with a position controller for the joints and the gripper;
  stowed pose out of the camera footprint used by `coverage.py`. Replaces the gripper frame.
  *Criterion:* pytest compares forward kinematics of the Gazebo URDF and of the Isaac Lab asset on 20 joint
  configurations: gripper position within 2 mm; `scripts/check_arm_control.sh` sends 5 joint targets, each joint
  ends within 2 degrees; camera capture with the arm stowed shows no arm in the footprint; one e2e run, magic
  picking still on, gives 29/29.
- **M21 — Policy as a ROS 2 action.** New package `applepic_skills`: action server `/pick` (goal: apple position
  in the robot frame) loads the M18 ONNX policy with onnxruntime, builds exactly the training observation from
  `/joint_states` and the goal, and sends joint targets at the training control rate. The apple is attached in gz
  only when both fingers touch it (contact sensors + DetachableJoint), released over the basket.
  *Criterion:* `scripts/check_skill_pick.sh` on 10 apples spawned in the M16 zone from a stop pose: at least
  8 end up in the basket according to gz. Below 8, measure and write the sim-to-sim differences (control rate,
  gains, contact, observation mismatch) before trying fixes.
- **M22 — Arm in the mission.** The mission calls `/pick` with the tracked apple position (no ground truth);
  the magic gripper and its use of `/odom` are removed; apples in the basket counted from gz and unloaded at the
  depot. Decide whether D19 can be reverted and record it.
  *Criterion:* `git grep` finds no `/world/*/remove` use in the picking path; a series of 3 runs of the default
  orchard: median at least 90 % deposited, no run under 80 %, at most 1800 s simulated.

### Robot to build (D34, before M23)
Layout, positions and drawing: `learning/reports/robot_layout.md`.
- **R1 — New robot in Gazebo.** Chassis, 25 cm driven wheels, rear caster, crate, head and wrist cameras, front bumper, GPS lever arm.
  *Criterion:* `make test` passes; `check_drive.sh`, `check_arm_control.sh` and `check_base.sh` pass; captures of both cameras; the robot stays upright when it
  brakes with a full crate and the arm folded.
- **R2 — Pick trained again.** The apple is let go in the back half of the crate (D35), about 4 cm above its floor or above the apples already there.
  *Criterion:* at least 85 % success with all the perturbations of M18, crate empty to nine apples full; ONNX policy exported.
- **R3 — `/pick` on the new robot.** The last look at the apple comes from the wrist camera.
  *Criterion:* `check_skill_pick.sh`: at least 8 of 10 apples in the crate.
- **R4 — Mission on the new robot.** Camera footprint, approach and clearances follow the new geometry.
  *Criterion:* series of 3 runs of the default orchard: median at least 90 %, no run under 80 %, at most 1800 s simulated.

### Perception
- **M23 — Auto-labelled dataset and trap scenes.** Config `orchard_traps.yaml` (red non-apple objects of several
  shapes and sizes, fallen leaves, three lighting settings). `scripts/make_dataset.py` captures robot-camera
  images over several orchards, seeds and lightings and writes bounding boxes computed from the ground-truth
  manifest (projection into the image, hidden apples excluded). Train / validation / test split by seed.
  *Criterion:* at least 3000 images; pytest on the labelling geometry; an overlay sheet of 50 random labelled
  images in `artifacts/` checked by you image by image, with fewer than 2 wrong boxes.
- **M24 — Learned detector vs HSV.** Train a small detector with a permissive license (e.g. RF-DETR Nano or Small,
  Apache-2.0 — not the Atto, Femto, Pico, XL or 2XL sizes, which use another license; or YOLOX nano; record the
  choice and the license of both code and weights) in the `learning/` environment. `scripts/eval_perception.py` measures
  precision and recall per lighting for HSV and for the detector on the test split, and CPU inference time per
  image. The mission uses the detector only if it beats HSV on the trap scenes.
  *Criterion:* table of both methods in `learning/reports/m24_detector.md`; recall at least 95 % and precision at
  least 90 % per lighting for the method kept; CPU time per image reported. If neither reaches it after two
  sessions, write the measured limit in the README and in `blockers.md`, then go on.

### End
- **M25 — POC validation.** e2e series on 3 orchards (seeds 42, 7, 123) x 3 runs, GPS RTK, with the learned arm
  skill and the kept detector.
  *Criterion (definition of done):* median at least 90 % of apples deposited by the gripper, no run under 80 %,
  at most 1800 s simulated. Results in `docs/RESULTS.md`, README updated. Then create `STOP` with
  "POC validated" and end the session. If the criterion fails, write the measured values in
  `docs/ai-workflow/blockers.md` and create `STOP` with the reason.

## After the POC (human-driven, not for autonomous sessions)
- H1: print and assemble an SO-101 follower arm; check it lifts a 250 g apple at the M16 holding pose.
- H2: run the M15/M18 ONNX policy on the real arm on a bench (lawn or table, real apples, simple wrist camera).
- H3: fine-tune on the real arm with LeRobot HIL-SERL, driven with a gamepad (no leader arm).
- H4: mount the arm on the physical base; embedded computer of the Raspberry Pi 5 class.
