# ApplePic — context for Claude sessions

Simulated proof of concept of an apple-picking robot (differential base ~62x63 cm, two cameras, crate,
SO-101 arm running a grasping skill learned in Isaac Lab, see D22, D33, D34 and D35).
The simulated robot is the one to build (D34, R1), `/pick` works on it (R3, D37: wrist camera look, policy `pick_crate.onnx`), and so do the mission
and the demo (R4, D38), and the whole mission in the realistic world with the crate emptied by the arm (D50, the results of the README). The README shows this robot. Not tried with the new robot: coarse GPS, hard orchard, obstacles, moved trees.
Roadmap and full instructions: `docs/ai-workflow/KICKOFF.md`. Memory between sessions: `docs/ai-workflow/progress.md`
(state + next milestone), `docs/ai-workflow/blockers.md`, `docs/decisions.md`, `docs/roadmap.md` (done / next), git log.
Audit: `docs/ai-workflow/audit.md`. Architecture overview: `docs/architecture.md`.

## Environment
- Ubuntu 24.04, ROS 2 **Jazzy** + **gz Harmonic (gz sim 8)** installed natively in `/opt/ros/jazzy`.
- Native workflow by default (optional Docker, only build + `make test` verified, D25: `make docker-image`, then
  `make test USE_DOCKER=1` in a separate clone: the container runs as root and leaves root-owned `build/`, `install/`, `log/`).
- NVIDIA GPU available (RTX 5070 Laptop, 8 GB VRAM, power-capped): headless camera rendering (`gz sim -s --headless-rendering`) works.
- Robot topics: `/cmd_vel`, `/odom` (ground truth, world frame), `/wheel_odom`, `/tf`, `/joint_states`,
  `/camera/image_raw`, `/camera/camera_info` (head), `/wrist_camera/...` (same names), `/clock`, `/imu`, `/gps/raw` (perfect fix), `/gps/fix` (noisy, gps mode).
- Bumper: `/bumper` (gz contacts of bumper, cabin and arm base, the first collisions of `base_link`; `<topic>` goes INSIDE `<contact>`, the Contact plugin in the world).
- Collisions: `collide_bitmask` 0x01 wheels/caster, 0x02 apples (the robot drives over them without moving them).
- `/imu`: yaw rate for `localizer`, pitch and roll for `apple_detector` (D46: on uneven ground the camera leans with the robot; the realistic world adds errors, `--tilt-bias`).
- Trunks: `/trees/trunks` (robot frame, `apple_detector`), `/localization/trunk_fix` (`localizer`).
- Pose for all nodes: `/localization/odom` (`map` frame) + TF `map → odom → base_footprint`, published by
  `localizer` (`localization:=truth`: truth + identity; `gps`: EKF on GPS + wheels + gyro).
  Nothing in the mission reads `/odom` (ground truth); `localizer` does in `truth` mode, and the scoring scripts.
- Arm: SO-101 at the front, turned to the right (`so101.xacro`, D31, D34), joint targets [rad] on `/arm_controller/commands` (gz_ros2_control), folded at start;
  its joints are in `/joint_states` (125 Hz: more drowns Python nodes). Middle of the pick zone: (0.32, 0.05) in the robot frame; the mission stops with the apple at (0.31, 0.05) (`ApproachParams`). Isaac Lab lives in `learning/.venv` only.
  Not installed: MoveIt, Nav2 and robot_localization (out of scope).

## Commands
- `make build`: `colcon build --symlink-install`
- `make test`: build + `colcon test` + results
- `make world`: regenerate the orchard SDF world from the YAML config
- `make sim-headless`: run the headless sim for `SIM_SECONDS` (default 20)
- `scripts/check_drive.sh [x y yaw]`: driving smoke test (cmd_vel → odom) + camera captures
- `scripts/check_arm_control.sh [x y yaw]`: the arm goes through the places of a pick, each joint within 2° + views of both cameras
- `scripts/check_base.sh [slope_deg downhill_deg]`: full crate, drive, brake, pivot: no tipping, 10 apples kept, position error (~40 s, no GPU; `BUMP=0.02` boards, `SEED`;
  several at once: one `ROS_DOMAIN_ID` and one `OUT` folder each)
- `scripts/check_crate.py [--pitch 5 --seed n --save]`: 12 full crates emptied by the arm planner (`learning/scripts/crate_arm.py`), ~50 s, no GPU; `--save` rewrites the
  settled apples `learning/applepic_learning/crate_apples.json` used by the layout study and the tipping check.
- `scripts/check_unload.sh --crates 0,1 [--error 0.01 --joints 0.01 --sag model]`: the arm really empties full crates in Gazebo from a wrong picture of them (T2, D41; planner
  `learning/scripts/unload_arm.py`), about 2 min per crate, no GPU; `FILM=folder` films it; worse since D47 (glue). `scripts/unload_series.sh` with the same options: the twelve crates, 4 at once (more overloads the computer).
- Without glue (D45, D47, the reference): `OUT=<folder> sim_newton/scripts/unload_series.sh [--orchard orchard_red.yaml --seed 1 --size-error 0.004]` (12 crates, ~4 min, no GPU; 1.5 GB per crate, `JOBS=7` at most), one crate:
  `sim_newton/scripts/check_unload.py --crate 0 [--film | --look poses.json | --trace]` (film: GPU), film made by `sim_newton/scripts/make_film.py`. `learning/scripts/unload_views.py`: which apples of a full crate the wrist camera sees, and from which poses (1 min).
- Apples of the crate seen by the wrist camera (D48): pictures `cd sim_newton && env -u PYTHONPATH .venv/bin/python scripts/crate_scenes.py --set tuning|test` (GPU, ROS sourced; tune on `tuning` only),
  score `scripts/eval_crate_view.py sim_newton/out/crates_test --joints 0.01 [--output r.json]` (< 1 min, no GPU), board `scripts/crate_view_board.py <pictures> r.json out.jpg 2_10 5_5`.
- `scripts/check_arm_tour.sh`: planned pick, store and empty in Gazebo with true positions (not the policy), ~2 min.
- `scripts/check_tipping.py [--slopes 34 39]`: slope that tips the robot forward, computed then checked in gz (10 s); run it after any mass change.
- `scripts/film_prototype_tests.sh`: runs these checks with extra cameras and remakes the images of `docs/prototype-tests.md`.
- `scripts/check_perception.sh [x y yaw name min]`: headless HSV detection compared to the manifest + `artifacts/perception_<name>.png`
- `ros2 launch applepic_bringup perception.launch.py x:=2.6 y:=4.0`: sim + `apple_detector` (`/apples/detections`, `/apples/debug_image`)
- `make e2e [E2E_SEED=n]` / `scripts/e2e_mission.sh [min_ratio sim_limit rtf capacity wall_timeout seed]`: M7 headless end-to-end
  scenario (1 loop, ~1000 s simulated, RTF 3 at most; needs `make python-deps` once; `OUT` = output folder), PASS/FAIL, metrics in `artifacts/e2e_metrics.json` (including final poses of
  apples left on the ground), plot `artifacts/e2e_trajectory.png`; with a seed, world regenerated in `artifacts/orchard_seed<n>.sdf`.
  Diagnosis: `grep -E "gave up|left tree" artifacts/e2e.log`
- `scripts/e2e_series.sh <config> <seed[,seed...]|default> <runs>`: several e2e runs (`JOBS=3`: three at once, ~17 min in all), median / minimum in
  `artifacts/series.json`, per-run files in `artifacts/series/` (cleared at each start). Env: `MIN_MEDIAN`, `MIN_RATIO`,
  `SIM_LIMIT`, `RTF`, `LOCALIZATION`...
- gz-transport Python: `GzNode.request` holds the GIL while waiting (freezes the whole node) → for a gz service,
  run `gz service` as a subprocess (see `basket_node.py`)
- `make python-deps`: onnxruntime in `.python-deps/` (once, needed by `/pick`, so by every mission)
- `scripts/check_skill_pick.sh [--seed n --camera-error 0.02 --count n]`: 10 apples given to `/pick`, at least 8 in the crate (R3, ~3 min, renders the wrist camera on the GPU);
  several at once: one `ROS_DOMAIN_ID` and one `OUT` folder each. `SKILL_ARGS="look:=false"`: without the wrist camera.
- `scripts/check_drop_order.py [--pitch 5 --seed n]`: 12 crates filled in the order of `prototype.DROP_ORDER`, no GPU. By hand: `ros2 launch applepic_skills skills.launch.py` next to a sim.
- Crate emptied for real at the depot (step 3, D49): `scripts/check_depot.py [--trips 3 --seed 0 --first 0 --film --output artifacts/x]`: arrival by RTK GPS, `/unload`, rows of apples, truth only to fill the crate and to judge;
  GPU, two at once at most; `--drive-only --rtf 4`: how well the robot stops, 1 min, no GPU. `robot/unload.jsonl` in the output: every try, what was seen, where an apple was lost.
  Film: `sim_newton/scripts/make_film.py`. Stop it with SIGINT, not a timeout: it has to stop its world.
- Realistic world (T3b, D43): `ros2 launch applepic_bringup sim_newton.launch.py orchard_config:=orchard_real.yaml [detector:=true pick:=true rtf:=2 world_args:="--trees 1"]`;
  `scripts/check_newton.py drive|pick [--seed n --rtf 2]` (starts and stops the world itself; at most two at once, one `ROS_DOMAIN_ID` and one `--output` each), `scripts/eval_newton_cameras.py` (detector on
  rendered scenes). `/world/poses` and `/world/place` replace the gz poses and spawning. No glue: `apple_holder` is not started.
- Mission in the realistic world (T3c, D44): `SIMULATOR=newton ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_real.yaml OUT=<folder> ROS_DOMAIN_ID=<n> scripts/e2e_mission.sh 0.8 1800 2`
  (`TREES=1`: first tree only; `WORLD_ARGS`: options of `ros_world.py`; `LOOKS=2`: ground seen from two directions, D46), or `mission.launch.py simulator:=newton rtf:=2`. Unloaded apples are laid on a heap 2.6 m from the depot.
- Whole mission, the arm empties the crate (step 4, D50): `SIMULATOR=newton UNLOAD=arm LOCALIZATION=gps ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_red.yaml OUT=<folder> ROS_DOMAIN_ID=<n> WORLD_ARGS="--joint-error 0.01" scripts/e2e_mission.sh 0.85 3600 1 10 4500 <seed>`
  (`TREES=1`: first tree only). An apple counts when it lies on the area of the depot, in truth; the mission itself reads no true pose. Two at once fill the memory of this computer.
  Film afterwards, from the poses logged in `<OUT>/world/poses.f32`: `sim_newton/scripts/film_mission.py <OUT> <pictures>` (GPU), then `make_film.py`.
- GPS localization: `make e2e|demo LOCALIZATION=gps [GPS_NOISE=0.02 GPS_BIAS=0.0]`, or
  `localization:=gps gps_noise:=… gps_bias:=… gps_bias_tau:=… gps_seed:=…` on all launch files;
  `artifacts/e2e_metrics.json` → key `localization` (error vs truth), truth plotted in orange.
- Hard orchard (grass, orange/dark/bruised apples): `make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_hard.yaml`.
- Most realistic Gazebo orchard (T1, D40): `make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_real.yaml`: apples all different, rolling resistance, grass over the
  whole ring. Its meshes go to `<world>_assets/` next to the generated world. `scripts/check_skill_pick.sh --config <that file>` for the picks.
- Orchard of the full mission: `orchard_red.yaml`, the same without half-green apples.
- `scripts/check_rolling.py`: rolling resistance of `applepic_gz_plugins` against the computed one (18 s, no GPU).
- Orchard with unknown obstacles: `make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_obstacles.yaml`.
- Orchard with other tree positions: `ORCHARD_CONFIG=.../orchard_moved.yaml`. When launching by hand, give both `world:=` and
  `orchard_config:=` (name in `applepic_gazebo/config` or absolute path): the nodes read the trees from the latter.
  Run a series in the background without `setsid` (it returns at once: false end notification).
- `scripts/eval_trunks.py [--output f]` next to a sim: error of `/trees/trunks` against truth (stop with SIGTERM).
  In a background e2e series, avoid an unguarded `wait` on a helper script (a loop has already hung on it).
- `scripts/log_bumps.py [--output f]` next to a sim: what the bumper touches, where around the chassis (truth, diagnosis).
- `make demo [DEMO_RTF=2]` / `ros2 launch applepic_bringup demo.launch.py [rtf:=2 rviz:=false headless:=true]`:
  M8 demo (Gazebo GUI + RViz, `mission_viz` node: `/mission_viz/markers|path`)
- `scripts/check_demo.sh [timeout rtf]`: headless demo without RViz, checks markers/HUD/trajectory and waits for the first
  unload at the depot (~330 s simulated); FAIL if nothing is unloaded before the timeout (400 s wall).
- README visuals (step 5, D51), nothing is simulated again, all from the log of the poses of a mission `<OUT>` (`artifacts/full_mission/step4/seed42`) into `R=artifacts/readme/shots`:
  from `sim_newton/`: `env -u PYTHONPATH .venv/bin/python scripts/readme_shots.py <OUT> $R`, then the same with `--stills 207 462 --view 0.9 1.0 1.9 4.1 4.0 0.1` (GPU, ROS sourced); from the root
  `scripts/make_media.py --shots $R --run <OUT> --learning <folder>` (animated WebP) and `scripts/gazebo_twin.py --shots $R` (same view in Gazebo). Views and times of the shots: `SHOTS` of `readme_shots.py`, for this mission only.
  Pictures of the training, from `learning/`: `scripts/readme_media.py film|crowd --visualizer newton_gl --out <folder>` without `DISPLAY` (needs the R2/R3 checkpoints).
  Learning curve: `readme_media.py curve [--robust]`, then `scripts/plot_learning.py`. Paths: `scripts/plot_e2e.py [--simple]`. `docs/media/` stays under 10 MB in all, its first film under 5 MB.
- `ros2 launch applepic_bringup mission.launch.py [headless:=false capacity:=10 loops:=1]`: sim + detection + mission
- `scripts/capture_camera.py out.png`: save an image from `/camera/image_raw` (sim running)
- Stop a sim running in the background: by PGID (`set -m` then `kill -INT -- -$PID`), never by pattern.
  `set -m` must run BEFORE the `... &` line (not inside the backgrounded chain), otherwise `$!` is not the PGID.
- Manual shell: `source /opt/ros/jazzy/setup.bash && source install/setup.bash`
- Autonomous loop: `docs/ai-workflow/run_applepic.sh [HH:MM]` (works from any folder; `logs/` and `STOP` stay at the
  repo root). It refuses to start while `STOP` exists; it stops on `STOP`, at the deadline, or after two sessions
  without a commit. Logs are `stream-json` in `logs/`.

## Layout
- `src/applepic_description`: robot URDF/xacro, SO-101 meshes and arm controller settings; meshes and `test/so101_reference.json` are
  made by `learning/scripts/m20_so101_model.py`
- `src/applepic_gazebo`: world generator (`orchard.py`, `apple_shape.py`, `lawn.py`), SDF worlds, ros_gz bridge
- `src/applepic_gz_plugins`: Gazebo system in C++ (`ament_cmake`), rolling resistance of the apples
- `src/applepic_navigation`: `controller.py` (point following), `route.py` (path around trunks, A* around bump points),
  `gps.py` (ENU ↔ geodetic, GPS error model), `localization.py` (map → odom EKF, dead reckoning, `map_shift`), `gps_noise` and `localizer` nodes
- `src/applepic_perception`: `detector.py` (HSV), `trunk.py` (trunk foot), `projection.py` (pixel → ground), `apple_detector` node
- `src/applepic_mission`: `basket.py`, `apple_tracker.py` (detection fusion), `approach.py` (apple → pick zone), `arm_pick.py` (second look, retries),
  `depot.py` (where each apple goes at the depot, drive of the robot there), node `basket` (basket sensor from gz poses: `/basket/count|full|picked`, srv `/basket/unload`), `coverage.py` (camera ground
  footprint + per-tree coverage grid), `mission.py` (pure state machine, delegates to
  `search_views.py` view selection, `bumps.py` escape + obstacles + put-off trees, `anchor.py`, `motion.py`; each part owns its
  parameters, inherited by `MissionParams`) and `mission` node (`/mission/state|status|stats`),
  `metrics.py` (one e2e run) and `series.py` (several runs) scoring,
  `viz.py` + `mission_viz` node (demo RViz markers)
- `src/applepic_interfaces`: actions `Pick` and `Unload` (`ament_cmake`)
- `src/applepic_skills`: learned grasping skill (D32, D37): `pick_skill.py` (observation, milestones), `look.py` + `wrist_view.py` (apple measured by the wrist camera;
  poses in `config/look.json`, made by `learning/scripts/r3_look_poses.py`), `crate_view.py` (apples of the crate from four pictures, poses in `config/crate_look.json`, D48), `kinematics.py`, `grip.py`, `unload_skill.py` (emptying of the crate, written as generators), nodes `pick_server`
  (`/pick`), `unload_server` (`/unload`) and `apple_holder` (simulation only: attaches the held apple); `policies/` links to `learning/policies/`;
  `test/isaac_pick.npz` is made by `learning/scripts/m21_reference.py`
- `src/applepic_bringup`: top-level launch files
- `learning/`: Isaac Lab 3.1.0 project (D27; Newton, kit-less: no Isaac Sim application) for the grasping skill.
  `applepic_learning/mount.py` holds the arm mount, basket and pick zone chosen in M16 (D28);
  `applepic_learning/pick_apple/` is the training task `ApplePic-Pick-Apple-SO101` (M17, D29)
  and its `-Robust` variant with sensor and motor errors (M18, D30).
  Commands in `learning/README.md`, always with `env -u PYTHONPATH` (ROS paths leak into the uv environment).
  `uv`, Python 3.12, separate from the ROS workspace (`COLCON_IGNORE`). `third_party/`, `logs/`, `.venv/` and `*.pt` are
  ignored by git; only ONNX policies under 10 MB (`policies/`) and reports (`reports/`) are committed.
  Never write Isaac Lab code from memory: read the pinned version first.
  `applepic_learning/layout.py` + `scripts/robot_layout.py`: layout of the robot to build (D34), chosen in `applepic_learning/prototype.py`; `applepic.urdf.xacro` copies its positions.
- `sim_newton/`: realistic world with Newton + OVRTX (D39, D42, D43), own `uv` environment, same ROS topics as Gazebo. Commands, numbers and traps in `sim_newton/README.md`;
  `env -u PYTHONPATH` as in `learning/`. `downloads/` and `out/` are ignored by git.
- `docs/`: `prototype-tests.md` (tests of the robot to build, for the human who builds it), `architecture.md`, `decisions.md`, `roadmap.md`, `media/` (README images); `docs/ai-workflow/`: autonomous-loop
  files (KICKOFF, runner, progress, blockers, human actions, audit)
All ROS packages are `ament_python`, except `applepic_interfaces` and `applepic_gz_plugins`. Pure logic (no rclpy) lives in separate modules testable by pytest with no ROS running.

## Conventions
- Everything in the repo is in English: code, names, comments, docs, README, commits.
- Small, frequent conventional commits; never rewrite history; never push.
- No performance figure of OVRTX (memory, time per image, simulation speed with it) in a tracked file or a commit message: its license forbids publishing them.
  They go to `docs/private/ovrtx_performance.md`, ignored by git.
- No sudo. Human actions → `docs/ai-workflow/human-actions.md`.
- Navigation and coarse-GPS tuning are frozen: no work on them outside a roadmap milestone.

## Verify
- `make test` must pass (0 failures).
- Sim: `make sim-headless`, then in another shell `gz topic -l` / `ros2 topic list`.
- Camera captures: saved as PNG in `artifacts/` (ignored by git).
- Before claiming a gain, compare several runs: results are not deterministic.
