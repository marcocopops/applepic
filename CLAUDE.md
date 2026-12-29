# ApplePic — context for Claude sessions

Simulated proof of concept of an apple-picking robot (differential base ~60x45 cm, camera, basket,
SO-101 arm running a grasping skill learned in Isaac Lab, see D22 and D33).
Roadmap and full instructions: `docs/ai-workflow/KICKOFF.md`. Memory between sessions: `docs/ai-workflow/progress.md`
(state + next milestone), `docs/ai-workflow/blockers.md`, `docs/decisions.md`, `docs/roadmap.md` (done / next), git log.
Audit: `docs/ai-workflow/audit.md`. Architecture overview: `docs/architecture.md`.

## Environment
- Ubuntu 24.04, ROS 2 **Jazzy** + **gz Harmonic (gz sim 8)** installed natively in `/opt/ros/jazzy`.
- Native workflow by default (optional Docker, only build + `make test` verified, D25: `make docker-image`, then
  `make test USE_DOCKER=1` in a separate clone: the container runs as root and leaves root-owned `build/`, `install/`, `log/`).
- NVIDIA GPU available (RTX 5070 Laptop, 8 GB VRAM, power-capped): headless camera rendering (`gz sim -s --headless-rendering`) works.
- Robot topics: `/cmd_vel`, `/odom` (ground truth, world frame), `/wheel_odom`, `/tf`, `/joint_states`,
  `/camera/image_raw`, `/camera/camera_info`, `/clock`, `/imu`, `/gps/raw` (perfect fix), `/gps/fix` (noisy, gps mode).
- Bumper: `/bumper` (gz contacts of chassis + strip; `<topic>` goes INSIDE `<contact>`, the Contact plugin in the world).
- Collisions: `collide_bitmask` 0x01 wheels/caster, 0x02 apples (the robot drives over them without moving them).
- Trunks: `/trees/trunks` (robot frame, `apple_detector`), `/localization/trunk_fix` (`localizer`).
- Pose for all nodes: `/localization/odom` (`map` frame) + TF `map → odom → base_footprint`, published by
  `localizer` (`localization:=truth`: truth + identity; `gps`: EKF on GPS + wheels + gyro).
  Nothing in the mission reads `/odom` (ground truth); `localizer` does in `truth` mode, and the scoring scripts.
- Arm: SO-101 on the front left corner (`so101.xacro`, D31), joint targets [rad] on `/arm_controller/commands` (gz_ros2_control), folded at start;
  its joints are in `/joint_states` (125 Hz: more drowns Python nodes). The robot stops with the apple at (0.66, 0.20) in its frame, the middle of the pick zone (`ApproachParams`). Isaac Lab lives in `learning/.venv` only.
  Not installed: MoveIt, Nav2 and robot_localization (out of scope).

## Commands
- `make build`: `colcon build --symlink-install`
- `make test`: build + `colcon test` + results
- `make world`: regenerate the orchard SDF world from the YAML config
- `make sim-headless`: run the headless sim for `SIM_SECONDS` (default 20)
- `scripts/check_drive.sh [x y yaw]`: driving smoke test (cmd_vel → odom) + camera captures
- `scripts/check_arm_control.sh [x y yaw]`: 5 joint targets sent to the arm, each within 2° + camera view of the folded arm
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
- `scripts/check_skill_pick.sh [--seed n --camera-error 0.02 --count n]`: 10 apples given to `/pick`, at least 8 in the basket (M21, ~2 min, no GPU);
  several at once: one `ROS_DOMAIN_ID` and one `OUT` folder each. By hand: `ros2 launch applepic_skills skills.launch.py` next to a sim.
- GPS localization: `make e2e|demo LOCALIZATION=gps [GPS_NOISE=0.02 GPS_BIAS=0.0]`, or
  `localization:=gps gps_noise:=… gps_bias:=… gps_bias_tau:=… gps_seed:=…` on all launch files;
  `artifacts/e2e_metrics.json` → key `localization` (error vs truth), truth plotted in orange.
- Hard orchard (grass, orange/dark/bruised apples): `make e2e ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_hard.yaml`.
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
- README visuals, headless (no Xvfb/ImageMagick/ffmpeg here), frames in a new folder `R` under `artifacts/`:
  `scripts/record_media.py --out $R --capacity 4` (one trip to the depot with extra gz cameras, ~2 min wall), from `learning/`
  `scripts/readme_media.py film|crowd --visualizer newton_gl --out $R/learning` without `DISPLAY` (needs the M17/M18 checkpoints), then
  `scripts/make_media.py --raw $R --learning $R/learning`. Learning curve: `readme_media.py curve [--robust]`, then `scripts/plot_learning.py`.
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
- `src/applepic_gazebo`: world generator (orchard), SDF worlds, ros_gz bridge
- `src/applepic_navigation`: `controller.py` (point following), `route.py` (path around trunks, A* around bump points),
  `gps.py` (ENU ↔ geodetic, GPS error model), `localization.py` (map → odom EKF, dead reckoning, `map_shift`), `gps_noise` and `localizer` nodes
- `src/applepic_perception`: `detector.py` (HSV), `trunk.py` (trunk foot), `projection.py` (pixel → ground), `apple_detector` node
- `src/applepic_mission`: `basket.py`, `apple_tracker.py` (detection fusion), `approach.py` (apple → pick zone), `arm_pick.py` (second look, retries),
  node `basket` (basket sensor from gz poses: `/basket/count|full|picked`, srv `/basket/unload`), `coverage.py` (camera ground
  footprint + per-tree coverage grid), `mission.py` (pure state machine, delegates to
  `search_views.py` view selection, `bumps.py` escape + obstacles + put-off trees, `anchor.py`, `motion.py`; each part owns its
  parameters, inherited by `MissionParams`) and `mission` node (`/mission/state|status|stats`),
  `metrics.py` (one e2e run) and `series.py` (several runs) scoring,
  `viz.py` + `mission_viz` node (demo RViz markers)
- `src/applepic_interfaces`: action `Pick` (`ament_cmake`)
- `src/applepic_skills`: learned grasping skill (D32): `pick_skill.py` (observation, milestones), `kinematics.py`, `grip.py`, nodes `pick_server`
  (`/pick`) and `apple_holder` (simulation only: attaches the held apple); `policies/` links to `learning/policies/`;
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
- `docs/`: `architecture.md`, `decisions.md`, `roadmap.md`, `media/` (README images); `docs/ai-workflow/`: autonomous-loop
  files (KICKOFF, runner, progress, blockers, human actions, audit)
All ROS packages are `ament_python`, except `applepic_interfaces`. Pure logic (no rclpy) lives in separate modules testable by pytest with no ROS running.

## Conventions
- Everything in the repo is in English: code, names, comments, docs, README, commits.
- Small, frequent conventional commits; never rewrite history; never push.
- No sudo. Human actions → `docs/ai-workflow/human-actions.md`.
- Navigation and coarse-GPS tuning are frozen: no work on them outside a roadmap milestone.

## Verify
- `make test` must pass (0 failures).
- Sim: `make sim-headless`, then in another shell `gz topic -l` / `ros2 topic list`.
- Camera captures: saved as PNG in `artifacts/` (ignored by git).
- Before claiming a gain, compare several runs: results are not deterministic.
