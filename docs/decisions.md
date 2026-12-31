# Decisions

Design decisions, one per entry: context, decision, rejected options and known limits.
New entries are appended by the autonomous sessions (see [`ai-workflow/`](ai-workflow/)).

| # | Topic | Decision in one line |
|---|---|---|
| D1 | Environment | Native ROS 2 Jazzy + gz Harmonic; Docker optional |
| D2 | Packages | All `ament_python`, pure logic separated from nodes |
| D3 | World | Orchard SDF generated from YAML, apple manifest as ground truth |
| D4 | Robot | Ground-truth `/odom`, wheel odometry apart, tilted camera |
| D5 | Navigation | Home-made point controller and tree loop (no Nav2) |
| D6 | Perception | HSV segmentation + projection on the flat ground |
| D7 | Picking | Magic gripper: apple removed from gz within 7 cm (ground truth) |
| D8 | Mission | Pure state machine, search circle around each tree |
| D9 | Testing | Headless end-to-end scenario at 3x real time, scored against gz |
| D10 | Demo | Dedicated launch file + RViz marker node |
| D11 | Search | Driven by a camera coverage grid (888 s → 656 s) |
| D12 | Robustness | Full coverage, raised chassis, no pivot over an apple |
| D13 | Localization | Simulated GPS + home-made EKF on `map → odom`, gyro for heading |
| D14 | Localization | Apples anchored to the odometry frame |
| D15 | Localization | Pose corrected on tree trunks seen by the camera |
| D16 | Perception | Separate hard orchard, grass only visual |
| D17 | Safety | Contact bumper and backing off |
| D18 | Obstacles | Unknown obstacles remembered on contact |
| D19 | Physics | Wheels and caster do not collide with apples |
| D20 | Obstacles | A* around bump points, unreachable tree put off |
| D21 | Scope | Real arm + gripper through MoveIt 2 (arm part superseded by D22); navigation frozen |
| D22 | Scope | SO-101 arm, grasp skill learned in Isaac Lab 3.0, run in Gazebo through a ROS 2 action; no MoveIt |

## D1 — Native environment rather than Docker (session 1)
- Context: Docker works without sudo, but ROS 2 Jazzy + gz Harmonic + ros_gz are already installed natively; only ~13 GB of disk is free; Docker has no NVIDIA runtime, so camera rendering in a container would be software (slow, fragile). Native headless GPU rendering works (verified).
- Decision: native workflow by default through the `Makefile`. A light `docker/Dockerfile` (ros-base + ros_gz) stays available (`USE_DOCKER=1`), not used for verification.
- Rejected: `osrf/ros:jazzy-desktop-full` (disk size, no GPU).

## D2 — All packages `ament_python`
- Context: nothing to compile in C++ for the POC.
- Decision: `ament_python` everywhere, pure logic separated from rclpy nodes so that pytest can test it.
- Rejected: ament_cmake for description/gazebo (useless, data_files is enough).

## D3 — Orchard world generated and versioned (session 2)
- Context: M1 asks for a configurable, reproducible world.
- Decision: `applepic_gazebo/orchard.py` (pure Python) generates `worlds/orchard.sdf` + a ground-truth manifest `worlds/orchard_apples.yaml` from `config/orchard.yaml` (fixed seed). Both generated files are committed (`make world` regenerates them). 6 trees in a loop, 4 to 7 apples per tree in a 0.45–1.6 m ring, blue depot zone (visual only, no collision) at (0,0).
- Apples are dynamic spheres (r = 4 cm, 150 g): stable at rest on flat ground (verified), the robot can push them. World plugins already included: UserCommands (entity removal for magic picking), Sensors ogre2, Imu, NavSat + `spherical_coordinates` (for the M9 GPS).
- Rejected: static apples (unrealistic if touched), Fuel models (network download, useless for HSV), textured grass (plain green is enough for segmentation).

## D4 — Robot and odometry (session 3)
- Context: M2, navigation in world coordinates first.
- Decision: `/odom` = gz OdometryPublisher (ground-truth pose, `odom` frame ≡ world, verified with an off-origin spawn); DiffDrive wheel odometry published separately on `/wheel_odom` (TF not bridged) for later localization. Camera at 0.50 m, tilt 0.85 rad (~49°), HFOV 1.3 rad: sees the ground about 0.2 to 2.5 m ahead; the gripper shows at the bottom of the image. Gripper = a plain `gripper_link` frame (M5 magic picking uses its distance to apples).
- Rejected: gz_ros2_control (useless for this POC at the time), physical basket with collisions.

## D5 — Home-made navigation controller (session 4)
- Context: M3, Nav2 not installed, flat world with trunks as only obstacles, ground-truth pose.
- Decision: `applepic_navigation/controller.py` (rotate in place if heading error > 0.6 rad, then forward speed proportional to distance, capped at 0.5 m/s; 0.15 m tolerance) + `route.py` building the loop: one approach point per tree, 2.2 m from the trunk **on the inside of the loop** (towards the centroid, outside the apple ring ≤ 1.6 m), then back to the depot; any segment passing within 2.0 m of a trunk gets a detour point (`via`). The `waypoint_follower` node reads trees from `applepic_gazebo/config/orchard.yaml`.
- Rejected: Nav2 (not installed, heavy for 6 points on flat ground), pure pursuit (useless at this scale), occupancy map.
- Consequence for M6: the mission reuses `compute_command` to reach apples and search points; `waypoint_follower` serves as the M3 demo.

## D6 — HSV perception + plane projection (session 5)
- Context: M4, plain red apples on green grass, flat ground, camera pose known through TF (ground truth).
- Decision: HSV segmentation (two hue bands around red, S/V thresholds excluding the brown trunk, hue ≈ 18) + blob centroids; centroid projected onto the plane z = apple radius (0.04 m), approximating the sphere centre (measured error ≤ 1.5 cm). Blobs touching the image border are ignored (biased centroid), 4 m max range. Output as `geometry_msgs/PoseArray` (frame `odom`), without identity or tracking: temporal fusion belongs to M5/M6.
- Rejected: circle detection (Hough, fragile with shading), distance from apparent radius (less precise than flat-ground projection), custom message (PoseArray is enough and avoids an ament_cmake interface package).

## D7 — Magic picking by entity removal, ground-truth apple poses (session 6)
- Context: M5, "magic" picking allowed; the robot must know when the gripper touches an apple.
- Decision: `gripper` node comparing the gripper position (`/odom` + 0.46 m along the axis) with **ground-truth** apple poses from the gz topic `/world/orchard/pose/info`; under 7 cm (horizontal) it removes the model through the gz service `/world/orchard/remove` (Python bindings `gz.transport13` / `gz.msgs10` shipped with Harmonic, no bridge) and increments the basket. Automatic pick whenever an apple is in reach (even in transit), refused when full; `/basket/unload` (std_srvs/Trigger) empties the basket, called by the mission. The gripper sticks out 6 cm ahead of the chassis: a centred apple is picked before being touched.
- Decision side: `apple_picker` fuses detections (`AppleTracker`) and approaches with `approach.py` (robot facing the apple at 0.46 m), finishing blind on the remembered position once the apple leaves the camera view.
- Rejected: DetachableJoint (needs one joint per apple declared in the SDF, and an attached apple would stay visible to the camera), triggering from the camera estimate (ground truth simulates a contact sensor), `ros_gz_sim remove`/`delete_entity` as a subprocess (slow, and `remove` loops if it finds no world).

## D8 — Pure mission state machine + circular search pattern (session 7)
- Context: M6, chain trees, search, picking, depot and unloading; transitions testable without ROS.
- Decision: pure class `applepic_mission.mission.Mission` (states GOTO_TREE, SEARCH, PICK, GOTO_BASE, UNLOAD, DONE) receiving events (`on_detections`, `on_picked`, `on_basket_full`, `on_unloaded`) and returning the velocity command at each `step(pose, t)`; the `mission` node is only a ROS adapter (it replaces `apple_picker`, kept for the M5 demo).
  - SEARCH: 8 points on a 2.2 m circle around the trunk (starting closest to the robot); at each one the robot faces the trunk and looks for 1.5 s; the camera view (0.4–2.3 m ahead) then covers the apple ring (0.45–1.6 m) on the robot side. Moves between points keep 1.9 m from the trunk (the chassis does not drive over the ring).
  - PICK: confirmed apple (`AppleTracker`, 2 views) within 1.9 m of the current trunk, nearest first, only if the straight approach keeps the base ≥ 0.45 m from the trunk axis (stop ≥ 0.5 m); otherwise it is picked from another circle point. After each pick the robot goes back to the current search point and looks again.
  - A pick reported on `/basket/picked` is matched to the track nearest the gripper (handles apples picked "in passing").
  - Basket full → GOTO_BASE then back to the same tree (search restarted); end of loop → GOTO_BASE → UNLOAD → new loop or DONE (`loops`, 0 = forever).
- Rejected: Nav2/BehaviorTree (not installed, oversized), spiral or spin in place from the tree (more risk of crushing apples), SMACH/YASMIN (one more dependency for 6 states).

## D9 — M7 end-to-end scenario sped up by RTF (session 8)
- Context: one mission loop lasts ~15 simulated minutes; M7 needs a timed, reproducible, quick scenario.
- Decision: `scripts/e2e_mission.sh` (`make e2e`) runs the headless mission (1 loop, starting at the depot) and sets the real-time factor to 3 through the gz service `/world/orchard/set_physics` (camera rendering caps around 4 on this machine). Timing in **simulated time** (from the first mission transition), 1200 s limit, 80 % deposited-apple threshold. Score from the pure module `applepic_mission/metrics.py` (tested): PASS if mission DONE, ratio reached, within limit, gz queried, picked apples absent from gz and counters consistent. Outputs `artifacts/e2e_metrics.json` + `e2e_trajectory.png`. Replaces `check_mission.sh` / `eval_mission.py`.
- Rejected: launch_testing (heavier to debug, no gain here); real-time timing (depends on machine load); unlimited RTF (`real_time_factor: 0`): irregular camera sensors, mission not verified in that mode.

## D10 — M8 demo: dedicated launch + visualization node (session 9)
- Context: the human must be able to watch the mission; RViz has nothing to show of the orchard (no map) and the mission only publishes text states.
- Decision: `demo.launch.py` includes `mission.launch.py` (Gazebo GUI by default) + RViz (`rviz/demo.rviz`, fixed frame `odom` ≡ world) + `mission_viz` node (`applepic_mission`) publishing `~/markers` (trunks, canopies, search circles, depot, labels from `orchard.yaml`, state text above the robot) and `~/path` (trajectory decimated to 5 cm, from `/odom`). Pure logic in `viz.py` (tested). `rtf` argument to speed up through `/world/orchard/set_physics` (default 1: the GUI keeps up). Automatic headless check: `scripts/check_demo.sh` (RViz topic contents during the mission).
- Rejected: showing real apples (ground truth) in RViz (visual cheating on perception); custom RViz HUD plugin (3D text is enough); automatic video recording (no screen capture tool, no Xvfb).

## D11 — Search driven by camera coverage (session 10)
- Context: one loop took 888 simulated seconds, 531 s of it in SEARCH (8 fixed points per tree, even when everything was already seen). The real camera ground footprint, computed from the URDF, is 0.44–1.69 m ahead of the base (not 0.4–2.3 m as assumed in session 7): 8 fixed views at 2.2 m only cover ~75 % of the ring where apples fall; the rest was seen while driving to apples.
- Decision: pure module `coverage.py`: footprint = projection of the image corners (reduced to 85 %: margin for blobs cut at the border) onto the apple plane; 10 cm grid of the 0.4–1.7 m ring around each trunk, marked at every tick in SEARCH/PICK (trunk occlusion included). The mission skips points whose view would add < 1 % of the ring, leaves the tree at 98 % seen, unless an active track (even seen once) remains near the tree; once the circle is done, up to 3 "fill-in" views (best gain among 24 positions × 3 headings on the circle, gain ≥ 2 %). Circle reduced to 2.0 m (the footprint end reaches the trunk), 1.0 s look, rotation to the trunk at 1.2 rad/s. Settings chosen by a sweep in a unicycle simulator (9 orchards, 304 apples), then verified in Gazebo: 656 s instead of 888 s, 29/29.
- Rejected: stopping after N points without a new apple (no coverage guarantee); full next-best-view planner (slower to develop, marginal measured gain); more aggressive thresholds (90–95 % coverage, 3–4 % gain): 600–620 s but 1 to 8 apples lost out of 304; driving closer to trunks (risk of pushing apples with the chassis).

## D12 — Multi-seed robustness: full coverage, raised chassis, no pivot over an apple (session 11)
- Context: `make e2e` on other orchards (seeds 7, 123, 2024; same trees, other apples) passed (≥ 80 %) but left 1 to 3 apples. Two distinct causes, established from final apple poses in gz and trajectory replay:
  1. **Apples never seen** (still in place): the tree was left at 94–98 % coverage. From the 2.0 m circle facing the trunk, the footprint (0.48–1.44 m ahead) leaves two blind zones: trunk foot (r < 0.6 m) and ring edge (r ≈ 1.5–1.7 m); fill-in views (gain ≥ 2 %) did not catch them.
  2. **Apples pushed or thrown** (found 60–160 m away): the chassis bottom was at 5 cm, an apple is 8 cm tall; above all, when pivoting towards an apple that had passed under the chassis, the front caster rolled on it and the physics engine launched it.
- Decision:
  - Coverage: 1.9 m circle, 99.5 % goal, up to 4 fill-in views with gain ≥ 0.5 %, candidates on 3 radii (1.75 / 1.9 / 2.1 m) × 24 positions × 5 headings. Chosen by a unicycle sweep on 20 generated orchards (640 apples) with a strict fake detector (exactly the planned footprint): 7 apples lost → 0, but +13 % mission time.
  - Robot: 10 cm ground clearance (the chassis passes above apples; camera and gripper, defined relative to `base_footprint`, unchanged).
  - Approach: if the apple is closer than `offset + 0.1 m` to the base and misaligned, the robot drives straight away from it before pivoting (the caster sweeps a 0.32 m circle).
  - Gripper: the gz `remove` request through the Python gz-transport binding holds the GIL while waiting: the whole node (gz pose stream, `/odom`) froze up to 3 s per pick, the reply often timed out (although gz removed the apple) and the mission gave up the next apple. Now: `gz service` as a subprocess from a thread; the apple counts as soon as it leaves the pose stream (or on a positive reply), retry possible after `remove_timeout + confirm_timeout` if still there. The gripper also publishes `/basket/picked_point` (position of the picked apple), used by the mission to retire the right track: with the current gripper position, a late confirmation retired the next targeted track (apple left on the ground, seen with seed 42).
- Rejected: removing apple/robot collisions (would hide a real design problem); longer-range magic gripper (same); keeping 98 % (faster, apples lost).

## D13 — Simulated GPS + home-made localization (EKF on map → odom), gyroscope for heading (session 12)
- Context: M9 "noisy simulated GPS + robot_localization". robot_localization is not installed (no sudo). The gz NavSat sensor noise is expressed **in degrees** (σ = 1 → ~100 km, measured), identical in latitude and longitude (hence anisotropic in metres), and not reproducible.
- Decision:
  - Noise-free gz `navsat` sensor (`/gps/raw`) + `gps_noise` node: white noise + Gauss-Markov bias (σ, τ), isotropic in metres, seeded. Default: RTK (σ = 2 cm, no bias), like commercial robot mowers.
  - `localizer` node: 3-state EKF on the map → odom transform (not on the pose), updated by each GPS fix (Mahalanobis gate), prediction = odometric drift (variance ∝ distance, angle, time). Known initial heading (robot docked at the depot, `yaw` argument). After 20 rejected fixes in a row, restart on the current fix.
  - Odometry: wheel speed + **gyroscope** (gz IMU sensor, noise + bias, seeded by `gz sim --seed`). Measured: wheels under-measure in-place pivots by **7 %** (slip); without the gyroscope, the heading drifted 0.3 rad in 100 s and the filter diverged (10 m, 24/29 apples).
  - A single contract for consumers: `/localization/odom` (`map` frame) and TF `map → odom → base_footprint`, whatever the mode (`localization:=truth` publishes the identity and republishes the ground truth). The "magic" gripper keeps the ground truth (it is the physics).
- Rejected: robot_localization (not installed; reconsider if the human installs it); gz noise in degrees (anisotropic, not reproducible); filter on the full pose (same result, but the map → odom offset directly gives the standard REP-105 TF); magnetometer (gyroscope is enough with GPS corrections).

## D14 — Apples anchored to the odometry frame (session 12)
- Context: with a biased GPS (σ 0.3 m + 0.3 m bias), the map → odom estimate moves while approaching an apple: the re-detected apple fell outside the association gate (0.15 m) → ghost tracks, 8 give-ups, 27/29.
- Decision: the mission node applies each map → odom change to all tracks (and to late pick reports), through `localization.map_shift`. Robot ↔ apple geometry is then purely odometric, insensitive to GPS; the tree, search circle and coverage stay in the map frame. The gripper publishes the picked point relative to the robot (`base_footprint`, stamped at trigger time) and the mission places it with its own estimate.
- Result: same scenario → 29/29, 0 give-ups.
- Rejected: everything in the odom frame (trees and coverage would drift); wider association gate (would merge nearby apples).
- Measured limit: with a "consumer" GPS (σ 0.5 m + 1 m bias), the search around trees is shifted by 1 to 2 m → zones marked "seen" that were not, 23/29 (FAIL). This needs RTK, or correcting the pose on trunks seen by the camera.

## D15 — Pose correction on trunks seen by the camera (session 13)
- Context: "consumer" GPS (σ 0.5 m + 1 m bias) → 23/29, search shifted by 1 to 2 m (D14). The camera looks at the ground: only the trunk foot is visible, and it is just out of view from the search circle (1.9 m).
- Decision:
  - Foot detection: fit a circle of known radius on the lower edge of the brown blob projected on the ground (unbiased from the side, unlike the centroid), silhouette points discarded.
  - EKF: same measurement model as GPS, the measured point being the trunk. Association to the nearest tree (< 2.8 m; trees are 6 m apart). Unlikely innovation → inflated covariance, no rejection: a GPS bias makes the filter overconfident, and the trunk is the reliable measurement.
  - New `ANCHOR` state on arrival at each tree: facing the trunk, slow creep (≤ 1.2 m, stop at 0.7 m estimated), look at ± 0.8 rad, then SEARCH even without a fix. Active only if σ or bias > 0.1 m (seen: with RTK, 27/29 and 806 s versus 29/29 and 723 s without).
- Rejected: smaller search circle or raised camera (coverage and perception settings to redo); GPS bias as a filter state (more complex, reconsider to reduce the error between trees).
- Result: 84/87 apples over 3 noise seeds (≥ 27/29 each), at the cost of ~20–30 % more time.

## D16 — Separate hard orchard, grass only visual (session 14)
- Context: M9 "tall grass, hidden or damaged apples". The default orchard serves as the regression reference.
- Decision: separate config `orchard_hard.yaml`, same apple positions (appearance drawn from a distinct random generator). Grass blades without collision: the robot drives through them. Red band widened to 0–14 and trunks raised to 15 (measured rendered hues: orange apple 12, trunk 18). 7 px morphological closing.
- Rejected: modifying the default orchard (would lose the comparison); colliding grass (physics cost, no use for the camera); machine learning (YOLO): colour is still enough on this world.
- Limit: 3–4 hue values between orange apple and trunk; two apples less than 7 px apart merge.

## D17 — Contact bumper and backing off (session 14)
- Context: in coarse GPS, the pose error can lead the robot into a trunk; it stayed there forever (20/29).
- Decision: gz contact sensor on the chassis and on a strip wider than the wheels, like commercial robot mowers. Any contact other than ground and apples triggers a 2 s reverse (forward if still stuck), then gives up the targeted apple or view. 40 s timeout on SEARCH views as a safety net. The Contact plugin is in the world.
- Rejected: sensors on wheels (always touching the ground: 2000 messages/s on `/bumper`); timeout alone (40 s lost at each hit, and the robot keeps pushing); slip detection (wheels slip with no reliable signal).
- Limit: a bump does not improve the pose, and the targeted apple is lost for the loop.

## D18 — Unknown obstacles remembered on contact (session 15)
- Context: the bumper (D17) backed off then left without remembering anything. The camera looks at the ground and detects no obstacle.
- Decision: no new perception. The bumper edge in the direction of travel touched, lateral position unknown: 3 points across its width are remembered, anchored to odometry like apples. 0.7 m clearance when travelling (0.5 m pivot radius), 0.55 m when approaching an apple. A bump within 0.5 m of a known trunk is that trunk: nothing remembered. Bump while pivoting: nothing either (unknown direction). Interrupted apple or view: one more try. In transit, from the 2nd bump: sidestep of 1, 2, 3 m, then on the other side; at the 8th bump the tree is given up so the mission ends.
- Rejected: contact position from gz (world frame, would need ground truth); a single point straight ahead (19 bumps in the first run); alternating sidestep at each bump (back-and-forth seen in unicycle simulation); Nav2 + costmap (not installed).
- Limit: giving up a tree costs a lot in coarse GPS (18/29 on one seed). Revised in D20 (sidestep removed, tree put off).

## D19 — Wheels and caster go through apples (session 15)
- Context: apples thrown tens of metres on wheel contact, since session 11 despite several workarounds.
- Decision: `collide_bitmask` 0x01 on wheels and caster, 0x02 on apples. The ground keeps the default mask, the chassis passes above (10 cm).
- Rejected: contact settings `max_vel`/`kp` (not tried, uncertain support with the default physics engine); forbidding reversing over a known apple (does not cover unseen apples).
- Limit: the robot neither pushes nor crushes any apple: a real robot would.

## D20 — Grid search around bump points, tree put off (session 16)
- Context: bursts of bumps at the same spot, exhausting the counter and losing trees. Cause: going around a trunk brought the path back through the obstacle just hit.
- Decision: 8-connected A* on a 20 cm grid, only if the existing detour passes within 0.7 m of a remembered point. Clearances reduced to 0.7 m (trunk) and 0.55 m (contact) if there is no path, old path as a last resort. A zone containing the start or goal is reduced to that distance. Sidestep removed: each bump adds points, so the next path changes. Tree not reached after 8 bumps: put off to the end of the loop, given up on the 2nd failure.
- Rejected: A* for all paths (would change obstacle-free orchard paths, no gain); counting bumps per obstacle (treats the symptom); Nav2 + costmap (not installed); segmented bumper (recorded contacts are already on the remembered front edge).
- Limit: putting off a tree has not yet been used in a gz run, only in a unit test.

## D21 — Re-scoping (2026-11-01, human decisions)
- Context: audit in `docs/ai-workflow/audit.md`: no arm, milestone M9+ without criteria, sessions drifting towards coarse-GPS tuning.
- Decision: real arm and two-finger gripper through MoveIt 2, apple attached on contact of both fingers (replaces D7 at M20). Priorities: arm, demo, then perception. HSV kept and measured on scenes with traps. Done means M23. Navigation frozen. Repo in English, Apache-2.0.
- Decided by the audit session: a custom arm with at least 4 joints rather than an imported model (it must fit the chassis and reach the ground, and needs no download); `KICKOFF.md` and `run_applepic.sh` stay public (no secrets, they show how the project was built).
- Rejected: friction-only grasping (long, unstable contact tuning on a sphere); YOLO (torch, 13 GB of free disk, several sessions, not needed before HSV is measured); Nav2.

## D22 — Arm and learning re-scoping (2026-12-26, human decisions)
- Context: a physical prototype is targeted for summer 2027, so what is simulated must match hardware that will really be built. Hardware limits: laptop RTX 5070 with 8 GB of VRAM, power-capped, for training; CPU inference on a Raspberry Pi 5 class board on the robot.
- Decision: the real arm is an **SO-101** (LeRobot, open source, 3D printed). The grasp skill is learned by reinforcement learning in **Isaac Lab 3.0 with Newton (MJWarp solver), kit-less** (no Isaac Sim application), starting from NVIDIA's `IsaacLabTutorial`. The policy is exported to ONNX and run in Gazebo, later on the robot, through a ROS 2 action. Supersedes the arm part of D21 (MoveIt 2, custom arm); the rest of D21 stands, except that done now means M25.
- Perception: HSV stays the baseline. A learned detector is allowed only with a permissive license (MIT, Apache-2.0, BSD) for code and weights.
- Rejected: MoveIt 2 and the invented arm (no matching hardware); Ultralytics YOLO (AGPL-3.0, not compatible with an Apache-2.0 commercial product); the Isaac Sim application.

## D23 — Validation on a series of runs (M10)
- Context: e2e runs are not deterministic, so one run proves nothing; `check_demo.sh` passed after the first pick.
- Decision: `scripts/e2e_series.sh` runs `e2e_mission.sh` in sequence and aggregates with the pure module `applepic_mission/series.py`. PASS if every run passes its own checks and the median ratio is at least 90 % (`MIN_MEDIAN`). A run without metrics counts as 0 apples. `check_demo.sh` now requires `unloaded >= 1`; its 240 s timeout is unchanged.
- Rejected: runs in parallel (they share the GPU and CPU, which changes the real-time factor and the timing being scored); dropping crashed runs (hides failures).

## D24 — One `orchard_config` launch argument (M11)
- Context: `mission`, `localizer` and `mission_viz` had an `orchard_config` parameter that no launch file set, so they always read the default orchard. Hidden until now because all configs had the same trees.
- Decision: argument `orchard_config` on the sim, perception, mission and demo launch files (file name in `applepic_gazebo/config` or absolute path, like `world`), forwarded to the three nodes; `e2e_mission.sh` passes the config the world was generated from. `demo.launch.py` also gets `world`, otherwise the two could not match. `orchard_moved.yaml` and a pytest on the launch files guard against a regression.
- Rejected: writing the config path into the SDF world and reading it back (more code for the same result); fixing `navigation.launch.py` and `picking.launch.py` (removed by M12).
- Limit: `world` and `orchard_config` remain two arguments; launching by hand with only one of them gives a mismatch.

## D25 — Superseded code removed, Docker kept (M12)
- Context: `apple_picker`, `waypoint_follower`, `build_route` and their launch files and scripts were replaced by the mission. The Dockerfile had never been verified; M12 removes it unless an image build and `make test` inside it pass.
- Decision: the superseded code is removed. The detour and closed-loop driving tests are kept, rewritten on `plan_path`, which the mission uses. Docker is kept: the image builds (4.94 GB) and `make test USE_DOCKER=1` passes.
- Rejected: removing the driving tests with `build_route` (they are the only closed-loop test of the controller).
- Limit: only build and unit tests were run in the image, not the simulation. The container runs as root: use a separate clone, otherwise `build/`, `install/` and `log/` become root-owned. A clone placed inside the repo needs a `COLCON_IGNORE` in its parent folder.

## D26 — `mission.py` split into parts that own their parameters (M13)
- Context: one class of 667 lines; the arm goes in at M22. Criterion: at most 400 lines, `test_mission.py` unchanged except imports.
- Decision: `search_views.py` (which view next), `bumps.py` (escape, obstacle memory, order of put-off trees). That left more than 400 lines, so the ANCHOR manoeuvre (`anchor.py`), rotation and path following (`motion.py`) and approach clearances (`approach.py`) moved too. Each part has its own parameter dataclass; `MissionParams` inherits them, so ROS parameter names and defaults do not change. States and transitions stay in `Mission`.
- Rejected: one class per state (a bigger rewrite, transitions spread over files); moving `MissionParams` alone to another file (meets the line count without splitting the logic).
- Limit: `Mission` keeps thin delegating properties (`k`, `order`, `obstacles`...) used by `test_mission.py`.

## D27 — Isaac Lab 3.1.0 instead of 3.0.0 (2026-12-27, human approval)
- **Context:** D22 and the brief ask for Isaac Lab `release/3.0.0` "like the tutorial", but `IsaacLabTutorial` moved to 3.1.0 on 2026-12-08.
- **Decision:** 3.1.0, with tutorial commit `6eaa89a` and the Isaac Lab commit of its own `uv.lock` (`49b8bd0`). `learning/uv.lock` starts
  from the tutorial's lock: every shared package has the same version. The SO-101 task has the same rewards, observations and PPO
  settings in both; nothing of ours was written for 3.0 yet, so switching later would cost more.
- **Rejected:** staying on 3.0.0 with tutorial commit `591efdd` (tutorial fixes and docs now target 3.1); tutorial `main` on 3.0.0 (untested mix).

## D28 — SO-101 on a shelf at the front left corner (M16, 2026-12-27, human choice of the mount)
- **Context:** on top of the chassis (25 cm) the arm is too high: 10 x 10 cm reachable for a 20 x 20 cm criterion.
- **Decision:** shelf 15 cm above the ground, pan axis at x = 0.470, y = 0.231, arm facing forward. Pick zone x 0.54 to 0.78, y 0.08 to 0.32.
  Basket moved to x 0.02 to 0.30 with its rim at 0.33 m. Real arm: 12 V servos and rubber finger pads. Data in
  `learning/reports/m16_payload_reach.md`.
- **Rejected:** front centre (same reach, but the arm base hides part of the camera image and the basket is almost out of reach); shelf at
  20 cm (18 cm square); 7.4 V servos (the lift needs 104 % of their stall torque); longer jaws (not needed, a 9 cm apple fits).
- **Limit:** the arm sticks out in front of the bumper, and the friction of a real apple on the pads has not been measured.

## D29 — How the apple pick task is built (M17, 2026-12-28)
- **Context:** the vial task of the tutorial moves too slowly for our distances, and its contact settings lose apples (M16).
- **Decision:** motor torque capped at 2.94 N m (12 V servos) in the actuator, and larger action scales for speed. Training starts 80 % of
  the time from poses recorded on a scripted pick played in the same environment. Apple size and bumps are fixed per world, position, mass
  and pad friction change at every start. A cost on the release height keeps the drop gentle.
- **Rejected:** capping the torque with the action scale, as the tutorial does (the elbow does not move); the tutorial's reset generator and
  evaluation counter (written for the vial and its rack); colliders on the whole arm (the tutorial has them on the gripper only: points of the links are tested against
  the boxes of the robot instead).
- **Limit:** one training seed; the policy knows the exact apple position.

## D30 — How the policy is made robust (M18, 2026-12-28)
- **Context:** the M17 policy knows everything exactly; with camera, encoder and motor errors its success falls from 0.996 to 0.40.
- **Decision:** continue its training with these errors, redrawn at every start. The observation keeps its size: exact values are replaced by
  the last camera measurement and a running average of 10, in the gripper frame once the apple is held. The critic keeps the exact values.
- **Rejected:** a policy with memory (cannot continue the M17 one); training from scratch (longer).
- **Limit:** one training seed; 0.775 success with physics at 960 Hz; the averaging must be reproduced on the robot (M21).

## D31 — SO-101 arm in Gazebo (M20, 2026-12-28)
- **Context:** the Gazebo arm must move like the one the policy was trained with, and must not disturb the current mission.
- **Decision:** official SO-ARM100 URDF (commit 141aea7, Apache-2.0) with two changes to match the Isaac Lab asset: base frame, and zero of the
  wrist roll (2.79° apart). The match is tested on stored poses. One position controller for the six joints. White arm, so that the red
  apple detector ignores it. The arm base is part of the bumper.
- **Camera:** folded, the moving arm is out of the image. The fixed base hides the bottom left corner, 0.4 % of the ground in view:
  `coverage.py` no longer counts that corner (2.2 % of the image area it used) as seen.
- **Rejected:** converting the Isaac Lab asset (the comparison would prove nothing); moving the mount (the policy was trained with it).
- **Limit:** the simulated servos follow a target almost perfectly, unlike the ones of the training, which bend under load: a sim-to-sim
  difference to handle in M21. Only the fingers and the base collide. On the real arm, check the zero of the wrist roll.

## D32 — The learned pick in Gazebo, as the action `/pick` (M21, 2026-12-28)
- **Context:** the policy was trained in Newton; run as is in Gazebo it picked nothing (0 of 3).
- **Decision:** `applepic_skills` rebuilds the 55 observed values and runs the ONNX policy at 30 Hz, targets at 120 Hz.
  `applepic_interfaces` holds the action (`ament_cmake`: Python packages cannot generate interfaces). `onnxruntime` goes in
  `.python-deps/` (`make python-deps`), without touching the system Python.
- **Differences found between the simulators, and what was done:**

  | Difference | Measured | Fix |
  |---|---|---|
  | Rate of the policy | `/joint_states` at 1 kHz saturates the Python node: one decision every 0.2 s instead of 0.033 | 125 Hz; one thread, paced by the message stamps |
  | Speed of the joints | 1.2 to 2.5 times the training speed for the same target | offset sent to the servos scaled per joint (`command_gain`, only in the launch file) |
  | Finger contacts | on small meshes, an apple more than 12 mm off-centre pulls the closed jaw into itself (0.89 to 0.64 rad), so it opens too late | one collider per convex part, and boxes laid on the faces that touch the apple (width within 3 mm) |
  | Friction | an apple held by friction alone escapes (0 of 6) | apple attached (DetachableJoint) while both fingers touch it and the jaw squeezes |
  | Believed apple | 2 cm off after the first touch rolls the apple | centred between the fingers once held |

- **Result:** 10/10 and 10/10 (two sets of places); 28/30 when the given position is up to 2 cm wrong.
- **Rejected:** the `bullet` contact detector (it ignores the collision masks: the robot scatters the apples, the mission picks almost nothing); the `pgs` solver (the arm presses on the apple and lifts the front of the robot by 10°); less jaw torque (not needed any more);
  a stop on the jaw once the apple is held (no gain).
- **Limit:** an apple that a finger pushes instead of gripping rolls away for metres (no rolling friction here), and the skill then waits for its 30 s timeout. The attachment proves nothing about the grip of a real apple.

## D33 — The arm picks during the mission; D19 is kept (M22, 2026-12-28)
- **Context:** the mission used a magic gripper based on ground truth (D7). It now calls `/pick` with what the camera sees.
- **Decision:**
  - The robot stops with the apple in the middle of the pick zone (0.66 m ahead, 0.20 m to the left), looks at it again standing still
    (mean of 5 detections), then calls `/pick`. No apple seen any more: the track is forgotten.
  - While the arm works the robot does not move and ignores detections and the bumper. The basket count tells whether the pick worked.
    After a pick the robot looks again before moving; three misses at the same place and the apple is given up.
  - `basket` node: a basket sensor made from the gz poses. It is the only user of `/world/*/remove`, to empty the basket at the depot,
    and it answers once the apples are really gone.
  - The `ros_gz_bridge` starts once gz advertises `/clock`. Before, the clock was lost in 8 starts out of 18 with other simulations
    running, and the robot never moved; 0 out of 21 since.
- **Result:** default orchard 29/29 three times (987 to 992 s simulated, no pick missed). Seeds 7 and 123, one run each before the last
  fixes: 31/31 and 32/32 (seed 123 was scored FAIL only because the last apple was still being removed from gz).
- **D19 is kept.** Tried without it (wheels and caster touch the apples): 29/29, 31/31 and 31/32. In the last one an apple under the robot was
  thrown about 40 m away and the bumper was hit: the simulator artefact D19 avoids, not a push a real robot would give.
- **Limits:** the missed-pick path is covered by unit tests only, no pick was missed in these missions. Coarse GPS, hard orchard, obstacles and
  moved trees were not run with the arm. If `pick_server` dies the mission waits for ever.

## D34 — Layout of the robot to build (2026-12-29, human decisions)
- **Context:** the arm of the simulated robot cannot take an apple back from its basket, and the real robot will have to unload and sort. The
  human is free to change everything (3D printing and wood) and accepts to redo part of the project.
- **Decision:** drawing, positions and measurements in `learning/reports/robot_layout.md`.
  - Arm at the front, turned towards the crate; removable crate just behind it, 10 seats (holes of 3.8 cm) for apples of 6 to 9 cm; cabin at the back.
  - Driven wheels of 25 cm near the front of the crate, motors under it, caster at the back: chosen for long grass and slopes.
  - Two cameras: one in the head, which also carries the RTK antenna and replaces the mast, and one on the wrist.
  - All apples go in the crate. At the depot the arm takes them out one by one and makes two piles, good and bad.
- **Rejected:** arm beside the crate (pick zone 29 cm to the side, hidden by the folded arm); arm between two crates (10 cm zone); motors at
  the back with a front caster (tips at 27° instead of 34°, half of the weight on a small wheel in the grass); wrist camera alone (blind while
  picking, sees 29 % of a held apple).
- **Consequences:** D28 (mount, basket) will be replaced; the pick must be trained again; perception and navigation must be validated again.
  Milestones R1 to R4 come before M23, whose images depend on the cameras. R1 (2026-12-29) changed the simulated robot, on the branch `robot-d34`:
  `/pick` and the mission do not work there before R2 to R4, `main` keeps the previous robot.
- **Later, not planned:** crates on the ground for good and bad apples, sorted again when there is nothing left to pick.
- **Limit:** masses are estimates and the study is geometric, without contact.

## D35 — Crate with a sloping floor instead of seats (2026-12-30, human decision)
- **Context:** the human did not trust the ten holes of D34 to keep the apples, and saw that the space behind the bumper, beside the arm, was empty.
- **Decision:** a plain box set 5° nose down, so that the apples roll towards the arm; it goes on to the bumper beside the arm. Walls 10 cm
  high, 7 cm on the side of the arm. Found while testing it:
  - three upright boards across the corners the gripper cannot reach (behind the arm, both front corners);
  - 1 cm of foam on the walls: a finger can go between the wall and a small apple;
  - the arm lets go of the apples in the back half, one by one, a few centimetres above the floor and where there is room: an apple on top of the
    others can roll or jump over the front wall;
  - the head goes up from 50 to 60 cm, otherwise the crate hides the whole pick zone from its camera (36 % seen, arm folded). Then, asked
    by the human, a boom moves the camera 15 cm ahead of the head, 65 cm high: 75 % seen, and the arm passes 9 cm from it at the closest;
  - a new folded pose, behind the bumper and above any pile seen in simulation.
- **Rejected:** seats (harder to build, one place per apple to learn); 10 cm walls everywhere (the arm folds higher); a front wall of 8 cm (104 apples of 120 out)
  or 6 cm (one apple lost over boards of 2 cm); the plain box without
  boards and foam (only 79 apples of 119 could be taken out).
- **Consequences:** R2 learns to put an apple in the crate, not in a chosen seat. The arm has to find the apples of the crate with its wrist camera.
- **Limit:** empty it on level ground or nose down: nose up by 5°, a quarter of the apples stay in.

## D36 — Pick policy for the robot to build (2026-12-30)
- **Context:** R2, started by the human. The policy of D30 was trained for the old mount and basket.
- **Decision:** same recipe and observations as D29 and D30, on the robot of D35. The release point is not learned: a rule (`drop_point`) picks the
  reachable place with the most room and gives it to the policy. New file `learning/policies/pick_crate.onnx`; `pick_apple_robust.onnx` stays for `/pick` until R3.
- **Correction (same day, R3):** this policy ignores the release point (26 cm away, median): the reward did not depend on it. Trained again in R3.
- **Result:** apple in the crate and arm folded in 0.970 of the picks with all perturbations, crate holding 0 to 9 apples; 0.935 with the finer physics that cost M18 most (0.775).
  Report: `learning/reports/r2_pick_crate.md`.
- **Limit:** the apples of the crate do not move in training. With nine of them success is lower (0.92, 0.84 with finer physics). One training seed.

## D37 — One look by the wrist camera, and the crate filled by counting (R3, 2026-12-30)
- **Context:** `/pick` on the robot to build. The wrist camera is now on the robot, the R2 policy ignored its release point, and the crate has no seats.
- **Decision:**
  - The arm stops above the zone (four poses, one per quarter), jaw open, and measures the place and size of the apple once. The policy does the rest without seeing it.
  - The release point comes from the number of apples already in the crate (`DROP_ORDER`, new goal field `in_crate`). No camera looks into the crate.
  - Policy trained again with that single measurement and a reward for the release point. Same file `pick_crate.onnx`.
  - Safety nets around the policy: another look when nothing is held after 5 s (three at most), jaw opened when the arm waits 1 s above the crate, jaw opened again when it touches an apple already let go.
- **Rejected:** measuring during the approach (the apple is in the picture for 0.3 s only); looser rule for holding an apple in Gazebo (it would hide real misses).
- **Result:** 164 apples of 180 in Gazebo (17 series of 18 reach 8 of 10). In training: 0.917 in the crate, 0.891 with the release point within 5 cm. Report: `learning/reports/r3_pick_gazebo.md`.
- **Consequences for R4:** the mission must fill `in_crate`, and should use `seen` or detect the apple again after a miss, because it may have rolled away.
- **Limit:** less room for the last three apples, worse nose up. One training seed.

## D38 — Mission on the robot to build (R4, 2026-12-30)
- **Context:** the mission still had the camera view, the pick place and the clearances of the old robot.
- **Decision:**
  - The robot stops with the apple 31 cm ahead of the axle and 5 cm to the left, within 8 mm along its path: the head camera still sees it, and the arm is far from the edges of its zone.
  - The head camera sees the horizon: the search counts the ground up to 2.5 m only, from 38 cm ahead of the axle. Detections seen through the crate are dropped, they are stored apples.
  - Trunks are kept at 66 cm from the stop point: the axle is at the front, so the rear corners turn at 51 cm. After a bump the robot backs off for 3 s instead of 2.
  - An apple that disappears twice at the same place may be hidden by the robot: the arm looks there with its own camera, instead of the robot trying again for ever.
- **Result:** default orchard, 3 runs: 83, 97 and 97 % unloaded, at most 1075 s simulated. Seeds 7, 123 and 2024, one run each: 94, 88 and 94 %. In all 171 apples of 186 (92 %), no bump.
- **Limit:** a missed apple is lost, because it rolls away for ever in Gazebo (up to 300 m); grass would stop it. Left as it is: rolling resistance would have to be chosen without
  a measurement. Lower than M22 (29/29 with the old robot), whose pick missed nothing in three runs. Obstacles were only tried in the unit tests; coarse GPS, hard orchard and moved trees not at all.

## D39 — Simulation first, in a second, realistic world (2026-12-30, human decision)
- **Context:** the human wants the simulation pushed as far as possible before any hardware, and faithful to the robot to build. Gazebo has no grass that touches, no light, no grip by friction.
- **Decision:** Gazebo gets the minimum of realism (D40). The realistic simulation is a second world made with Newton (physics of the training) and OVRTX (RTX rendering
  without the Isaac Sim application), with the same ROS 2 topics, so that the mission, the perception and `/pick` run in both. Gazebo stays the reference until the new
  world does as well. M23 to M25 wait: images and final validation belong in the realistic world.
- **Rejected:** more realism in Gazebo (its engine and renderer set the limit); the Isaac Sim application (D22).

## D40 — `orchard_real.yaml`: what Gazebo can give (T1, 2026-12-30)
- **Context:** apples were identical balls that rolled for ever.
- **Decision:**
  - Rolling resistance: a C++ system (`applepic_gz_plugins`) puts a torque against the rotation of an apple that touches the ground, at most 4 mm times the force of the ground (middle of
    `ROLLING_FRICTION_RANGE`, assumed). Same law as the training, and it holds an apple still on a gentle slope. Only in worlds whose config asks for it.
  - Contact shape of an apple: six spheres in a ring, uneven by 3 %. The default engine (DART with ODE contacts) treats an ellipsoid as a sphere, and meshes roll badly.
  - Picture of an apple: its own mesh and painted skin (four kinds, blemishes, stalk). Grass: one mesh per tree and shade, 3000 blades/m2, mown 2 to 5 cm with patches of 6 to 13 cm; the cameras see it, nothing touches it.
- **Rejected:** `<velocity_decay>` and damping (an apple would creep on any slope); a gz system in Python (1 kHz for every apple); the Bullet engine (it ignores the collision masks, D32).
- **Limit:** all numbers of the grass and of the shapes are assumed. No green or yellow apple: the HSV detector cannot see one. The robot drives through the grass without bending it.
- **Result:** ball pushed at 0.5 m/s stops within 2 mm of the computed distance. `/pick`: 51 of 60, 4 of 10 for the half-green apples and 47 of 50 for the others; the wrist camera measures an apple from
  its red outline. One mission: 28 of 29. The contact of the apples with the ground is computed in the system: reading it from Gazebo cost a third of the speed.

## D41 — Emptying the crate: many tries, and an arm that notices when it is blocked (T2 step 1, 2026-12-31)
- **Context:** the 120 apples of 120 of D35 came from a planner that knew the true places and did not move the arm.
- **Decision:** `scripts/check_unload.sh` plays the whole movement in Gazebo, with errors on what the robot knows. The new planner (`learning/scripts/unload_arm.py`) keeps the grasp with the most
  room around the fingers. A missed apple is looked at again. A joint 0.15 rad from its target for 0.2 s means that the arm is blocked: it takes the apple back over the crate, opens, and starts again.
  An apple that lies on others goes first. In this check the fingers go through the foam, as D35 assumes; the xacro does not change.
- **Result:** with every error (place 1 cm, joints 0.01 rad, bending): 119 apples of 120 out, 1 fallen beside the robot, 64 % of the tries succeed, 19 s simulated per apple. Report: `learning/reports/unload.md`.
- **Rejected:** more precision (at exact places a third of the tries fail too); a blind arm (a jam cost three whole crates).
- **Limit:** the arm is low for the walls: with the gripper upright it lifts an apple by 5 cm. Apples still fall, mostly after a jam near the wall. No camera, no pile, glue in the gripper.

## D42 — GO for the realistic world: OVRTX path tracing, physics on the CPU (T3a, 2026-12-31)
- **Context:** the two cameras of the robot, the physics and ROS had to run together on this laptop.
- **Decision:** go on with T3b, with OVRTX path tracing (figures in `docs/private/`, not published: license of OVRTX). The project is `sim_newton/`, with its own environment; it reuses the xacro and
  the generators of apples and grass. Physics with the MuJoCo solver of Newton on the CPU, contact settings and 480 Hz of the training: 5 times real time, against 0.4 on the GPU for one robot.
- **Rejected:** OVRTX Minimal (poor light) and Newton Warp (no sky).
- **Limit:** OVRTX is free to download but not open source (NVIDIA Software License, NVIDIA hardware only): it stays a development tool, nothing on the robot depends on it. Pictures of bark, soil and sky: Poly Haven, CC0.

## D43 — The realistic world has the topics of Gazebo, and nothing but friction holds an apple (T3b, 2026-12-31)
- **Context:** T3b: same robot and same ROS topics as Gazebo, so that perception and `/pick` run unchanged.
- **Decision:**
  - One process (`sim_newton/scripts/ros_world.py`, launch file `sim_newton.launch.py`): ROS Jazzy works with the packages of `sim_newton/.venv`. Physics and topics in one thread, images in another.
    `/gripper/holding` means that both fingers touch the same apple, the rule of the training. `apple_holder` is not started, and the commands of the servos are not corrected as they are for Gazebo.
  - Physics: MuJoCo's `noslip` pass (things at rest crept by 1 to 3 mm/s), wheel motors that hold their position, fingers that collide with the crate, one friction per material (pads 1.0, wheels 0.8, ground 0.55, apple 0.4;
    the last three assumed). Wheels touch the apples, unlike in Gazebo (D19): the robot climbs on one and turns aside, nothing is thrown.
  - Four faults of the robot that Gazebo hid, corrected for both worlds: (1) the arm waited for ever to be within 0.03 rad of its look pose, which servos under load do not reach; it now measures as soon as it stands still.
    (2) Bare reddish soil was taken for apples: lowest saturation 140 instead of 100. (3) Blades in front of an apple cut it in pieces and the largest one was measured: the pieces are joined (9 px).
    (4) An arm that jams before it is folded, the apple already in the crate, made a pick without end: the time limit and a cancel had no effect there. The pick now ends 10 s after either.
- **Results:** six series of ten apples (seeds 6 7 8 9 10 12): 60 of 60 in the crate, 58 at the first try, 12.6 s each (50 of 60 before the corrections of the views). Same series in Gazebo: 56 of 60 (51 in T1).
  Slippery pads: friction 0.6, 19 of 20; 0.45, below the training range, 19 of 30: the apple slips, rolls 6 to 17 cm and is often not seen again. The pads of the real fingers matter.
  Square of 4.9 m: `/odom` within 0.7 cm, wheels alone 7 cm, GPS mode 4.6 cm. Head camera, 55 pictures: 111 apples of 143, 7 false (238 before), 0 of the 14 half-green ones.
- **Rejected:** two processes (not needed); a convex hull around the pieces (no better on 40 pictures).
- **Limit:** the grass still touches nothing. The robot stands still during the picks, on one place per seed. Half-green apples far from the robot are still missed by the head camera.

## D44 — The mission runs in the realistic world, and an apple must have the size of an apple (T3c, 2026-12-31)
- **Context:** T3c: the whole mission in the Newton + OVRTX world. The basket sensor, the unloading and the scoring needed Gazebo.
- **Decision:**
  - `mission.launch.py simulator:=newton` starts the same detector, `/pick`, basket and mission nodes on the other world. The basket sensor counts from `/world/poses`. Newton cannot remove a body, so unloaded
    apples are laid on a heap 2.6 m from the depot (`basket.py`, `heap_place`): done by the simulator, not by the arm, as in Gazebo.
  - The detector rejects a red spot narrower than 3 cm at its distance (half of the smallest apple; `min_width` of `apple_detector`, `width_on_plane`). First missions: 10 of 29 and 10 of 31 apples when the 1800 s
    were over. Of 139 attempts to pick, 110 were for nothing: specks of bare soil 1 to 2 cm wide just in front of the robot. The detector knew the color of an apple, not its size.
  - Trunk fixes of the localization: only with a coarse GPS, in both worlds (`coarse_gps` of `launch_args.py`, `use_trunks` of `localizer`), the rule the mission already had for its anchor. The head camera of the
    new robot (D34) sees the wooden boards of the robot, and the detector took them for a trunk 0.35 to 0.4 m ahead; the filter accepts every trunk. **No mission with RTK had been tried on the new robot:**
    in Gazebo it believed itself at the first tree after 8 s and never picked an apple; in this world it was reset 175 times and the robot drove off the ground. A trunk less than 0.5 m ahead is now ignored (`trunk_min_ahead`).
  - The simulated gyro gives the mean rate since its last message, as a real one does, and no longer the rate at one instant.
- **Results:** same two missions after the correction, exact pose, friction only: seed 42 28 of 29 in 1523 s, seed 7 28 of 31 in 1510 s. The four apples left are half green. Every arm that found an apple put it in the crate (56 of 56).
  RTK GPS: one tree 4 of 4, position within 6 cm; six trees, seed 123: 26 of 32 in 1738 s, position error 3 cm on average, 5.5 cm at 95 %, 72 cm at worst (4 resets of the filter).
  Same mission in Gazebo: 27 of 32 in 1564 s, 7 cm at worst, no reset.
  **Over the three missions of six trees, 69 red, dark or striped apples of 69 were unloaded, and 13 half-green ones of 23:** the color mask is the limit, not the arm.
  Gazebo with the same detector, exact pose, seed 42: 29 of 29 in 1078 s (28 in T1).
  On 30 recorded pictures the size test loses none of the 62 apples found; on 374 pictures of the first missions, 3 sightings of 116.
- **Rejected:** 4 cm (removes the last false spots, 2.5 m away, but 13 sightings of 116).
- **Limit:** the trunk detector knows the plain brown trunks of Gazebo, not bark (0 of 30 seen): coarse GPS cannot work in this world. A wheel can run onto an apple and slide off it: 0.3 m sideways or backwards
  that the wheels do not measure, and the filter needs 1 to 3 s to accept the GPS again (3 times in the mission of seed 123; probable cause, seen only in the numbers).
  27 % of the mission still goes into picks for nothing (seed 42), now 22 cm (median) from the place of a true apple.
  Probable cause, not proven: the place seen from far is wrong on the uneven ground (T3b: 4 to 18 cm), so an apple already taken leaves a ghost beside it.
  About 450 s longer than Gazebo on the same orchard (1078 s). One run per seed.

## D45 — Emptying the crate without glue: the verdict waits for a better grasp, not for another robot (T2, 2026-12-31)
- **Context:** T2 had 15 min left of its 2 h 30. The grip by friction (step 4) and the views of the camera (step 2) say more about the design than the ROS action (step 3), so these two were done.
- **Decision:** the design of the robot stays as it is, the verdict stays open, `unload:=arm` is not added to the mission (criterion not met). `sim_newton/scripts/check_unload.py` is the reference check from now on, not the
  Gazebo one, whose glue hides the slips. The robot corrects the position its encoders show, and the jaw squeezes with a constant torque.
- **Result:** 106 apples of 120 out by friction, 13 fallen, 1 left; 51 of 52 of 6 cm, 43 of 55 of 9 cm. A 9 cm apple slips when it sits near the fingertips (1 try of 13 succeeds beyond 114 mm); the floor of the
  crate stops the fingers from going lower. Four fixed poses of the wrist camera see 97 % of the apples of a full crate at least half; the folded pose sees none.
- **Rejected:** grippier pads (friction 1.3: 29 of 40 of the 9 cm apples, 31 and 34 at 1.0).
- **Limit:** no true-position-free run, no pile, no training inside the crate, no variant of the robot measured. Perfect balls. The four poses are computed, checked on pictures of two crates; no detector ran on them.

## D46 — The camera knows how the robot leans, and a robot caught on a trunk gets free (T3d, 2026-12-31)
- **Context:** 22 to 30 % of a mission in the realistic world went into picks for nothing. The same two missions played again with the code of D44 gave 10 of 29 and 20 of 31 instead of 28 and 28: **one good run of
  each had hidden two faults.** Seed 7 spent its time around one tree on apples that were not there; seed 42 was caught on a trunk and turned around it.
- **Decision:**
  - The detector adds the pitch and the roll of `/imu` to the pose of the head camera (`use_tilt` of `apple_detector`). It took the robot for level; on 1 to 2 cm of bumps it leans by up to 2.5 degrees, and an apple 2.5 to 3 m
    away was misplaced by 23 cm (median), now 7. An apple seen from two places became two apples. The simulated IMU has errors on both angles: 0.5 degree constant, drawn once per run, and 0.2 degree of noise (assumed).
  - An approach checks its room again once the robot has turned toward the apple, where it can still turn (`approach_slack`). The room was only computed from the place where the apple was chosen; the robot may back off before turning.
  - An escape from a bump that turned the robot or hardly moved it counts as blocked, and the robot tries the other way (`BumpEscape._held`). A trunk behind a wheel held the robot while the bumper felt nothing: it went on for
    hundreds of seconds, in both worlds. Three recorded poses: free after 8 s and one bump; the old escape needed 58 s and 12 bumps on the first one (the only one tried with it).
  - Option `looks:=2` (`LOOKS=2 scripts/e2e_mission.sh`): the ground around a tree must be seen from two directions at least 70 degrees apart. Off by default.
- **Results:** one run each, friction only in the realistic world. Seed 42: 22 of 29 in 954 s, 57 s lost for nothing (243 and 416 s before). Seed 7: 28 of 31 in 1095 s, 19 s lost (473 and 337 s before).
  Seed 123 with RTK GPS: 27 of 32 in 1198 s (26 in 1738 s before). These three ran before the correction of the escape; none of them bumped. Seed 42 with `looks:=2`, final code: 26 of 29 in 1278 s.
  Gazebo, seed 123, RTK GPS, final code: **25 of 32 in 1279 s, under the 80 % asked** (27 in 1564 s before).
  Over the three missions of the realistic world with one look, 68 red, dark or striped apples of 69 and 9 half-green ones of 23 (69 and 13 in T3c): the robot that chased ghosts looked around more, and found some of them by luck.
  The 7 apples left in Gazebo are all half green.
- **Checked by a series** (same day, final code, Gazebo, `orchard_real.yaml`, RTK GPS, one look, two runs per seed): seed 42 27 and 26 of 29, seed 7 31 and 29 of 31, seed 123 25 and 25 of 32. Median 91 %, minimum 78 %:
  **the series fails**, 80 % is asked of every run. 138 red, dark or striped apples of 138 and 25 half-green ones of 46. Position error 1 cm on average, 12 cm at worst; one bump in six missions.
  In front of 16 of the 21 apples left, the robot had stopped, and the second look of the head camera (`ArmPick.step`) gave the apple up as gone; the other 5 were never tried. Only the red mask can explain why no other color is
  lost, but the pictures were not kept: not proven. When an apple vanishes, the arm goes and looks with the wrist camera only the second time.
  One tree in the realistic world, RTK GPS, final code: 4 of 4 in 198 s (one run, filmed for the report).
- **Rejected:** forgetting an apple that the camera should see and does not: it removes ghosts, but also true apples half hidden by the grass (3 to 5 of about 14 in the recordings).
- **Limit:** the gain depends on the IMU. Recorded pictures replayed: 97 tracks with no apple for a level robot, 22 on average with a constant error of 0.5 degree, 30 with 1 degree. On the real robot the IMU must be zeroed: read it, turn the
  robot by 180 degrees on the spot, read it again; half the sum is its error.

## D47 — With an apple in it, the gripper stays upright; the robot stays as it is for the crate (step 1 of the full mission, 2026-12-31)
- **Context:** 106 apples of 120 out by friction (D45). The traces of the slips show the apple swinging between the two fingers when the gripper leans by more than about 50 degrees, sometimes upside down.
- **Decision:** the planner limits the lean of a loaded gripper (30, then 40, then 50 degrees) and builds the way out (up, over the wall, down) instead of drawing it at random. Apples are put down in front of the robot, from its right to
  8 cm left of its axis; nowhere further left. Grasps 6 to 12 mm deeper than usual are tried first. New orchard `orchard_red.yaml`: `orchard_real.yaml` without half-green apples.
- **Result (Newton, final code, one run each):** crates of T2 120 of 120, none fallen; uneven apples of `orchard_red.yaml` 115 of 120, 1 fallen; the same with other errors and wrong sizes 119 of 120, none fallen.
- **Corrects D45:** the floor does not stop the fingers from going lower; a fault of the planner refused every deeper grasp.
- **Not needed, so not done:** a grasp learned in the crate, variants of the robot (lower wall, higher arm, flap).
- **Limit:** the second series meets the criterion by one apple. Small apples against the right wall may stay. In Gazebo, with its glue, one crate gave 5 of 10: that check is no longer a reference for the emptying.

## D48 — The apples of the crate are found by fitting spheres to four pictures at once, without learning (step 2 of the full mission, 2026-12-31)
- **Context:** the apples touch, so their red outlines join and the method of `/pick` (one outline, one apple) does not work. The arm needs places within 1 cm (D41).
- **Decision:** `crate_view.py` looks for the spheres, inside the crate of the URDF, that explain the four pictures of the wrist camera together: colour inside and outside, outlines, no overlap. Before that the robot
  corrects its joint angles on the edges of the boards. No learned detector. It uses neither the count nor the sizes known from the picks: they stay free for a check.
- **Result (realistic world, pictures not used for the tuning, 193 visible apples):** 95.3 % within 1 cm with joints wrong by 0.01 rad (84.5 % without the correction), 96.9 % with exact joints; 12 empty crates of 12 seen as empty.
- **Limits:** the colours are those of this wood under this light: blurred, noisy pictures with an exposure wrong by 20 % give ghosts (5 empty crates of 12 not seen as empty). Red apples only. About 11 s of computing for a full crate on this laptop.

## D49 — The arm empties the crate itself at the depot, and lays the apples in one carpet (step 3 of the full mission, 2026-12-31)
- **Context:** until now the simulator moved the apples at the depot. Three trips bring about 30 apples, and the robot must not drive over them.
- **Decision (human):** one carpet of rows of three, 11.5 cm apart, in a marked area of 1.5 x 0.9 m. The robot comes from the orchard side, fills the two farthest free rows, backs off by 23 cm, goes on, and leaves in reverse. Refused: ten places
  per stop without moving, 1 cm between apples, reached 21 times of 24 by the planner against 24 of 24.
- **How:** action `/unload` (look, one apple, put down, look again). The arm holds still while a process of its own finds the apples and another plans. It gives up after 3 looks without a grasp or 8 failures; with one or two places left and no way, it asks for
  the robot to move instead. The drive at the depot is a separate part (`depot.py`), ready for the mission.
- **Corrects D47:** the apples left against the right wall were not out of reach; the planner took their contact with the wall for a collision. The series of step 1 again (`orchard_red.yaml`, seed 0): 119 of 120, none fallen (115 and 1 before).
- **Result (realistic world, RTK GPS, joints wrong by 0.01 rad, final code, two seeds, one run each):** 30 of 30 and 30 of 30 on the area, 315 to 370 s per crate.
- **Also:** in the ROS world the foam of the crate now gives way under the fingers as in the unloading check (D35); `/pick` after that: 10 of 10, one series.
- **Limits:** an apple that falls outside is not looked for (one of 60, it touched a wheel); the robot is told the number of apples; red apples only.

## D50 — The whole mission without any true position: the arm empties the crate, the mission counts its apples itself (step 4 of the full mission, 2026-12-31)
- **Context:** the mission still used two things of the simulator: the crate emptied by a service that moved the apples, and a count of the crate taken from the true poses ("a scale").
- **Decision:** `unload:=arm`. `depot.DepotRun` replaces the end of GOTO_BASE and UNLOAD. The mission adds an apple when `/pick` says it worked, and takes the number left from `/unload`. In 481 picks of older logs, `/pick` and the true count agreed 480 times.
  A full crate of which the arm takes nothing ends the mission instead of going round for ever. The robot starts beside the marked area, not on it.
- **Scoring:** an apple counts when it lies on the marked area at the end, in truth. What the robot believes is written beside it, and does not count.
- **Result (realistic world, `orchard_red.yaml`, RTK GPS 2 cm, joints wrong by 0.01 rad, the time of computing counts, one run per seed):**

| Seed | On the area | Trips | Lost at the depot | Picks missed | Simulated time | Of which emptying | Distance |
|---|---|---|---|---|---|---|---|
| 42 | **28/29** (97 %) | 3 | 0 | 0 | 2048 s | 951 s | 188 m |
| 7 | **30/31** (97 %) | 4, the last one with an empty crate | 0 | 0 | 2252 s | 1090 s | 221 m |

  Criterion: 85 % on seed 42: met. The robot believed the right number both times. Emptying: 58 tries of 65 bring an apple out, not counting two looks without a way in.
- **The two apples left:** seed 42, 6 cm, behind a tuft of grass 1.45 m from the trunk, already missed in older missions (`blockers.md`). Seed 7, seen 39 times 0.6 m from the trunk, but no approach was judged safe from any place where the robot stood.
- **Filming:** `ros_world.py --log` writes every pose at 10 Hz, `film_mission.py` renders them afterwards with any camera.
- **Limits:** two runs, one per seed; red apples only; tree positions known in advance. The wheels stay 6 cm or more from the apples laid. A few apples roll once put down, by up to 19 cm, still on the area. An apple lost on the way is not looked for.

## D51 — The README shows the realistic world, filmed from the log of a mission (step 5 of the full mission, 2026-12-31)
- **Context:** the README showed Gazebo, where the simulator took the apples out of the crate and glued them to the gripper.
- **Decision:** one trip of the mission of seed 42 (D50), rendered again from its poses by `readme_shots.py` with cameras that do not move: easier to follow, and light once compressed, because only what moves is stored.
  Gazebo keeps one image, beside the realistic world, at the same place through the same camera (`gazebo_twin.py`). `record_media.py`, which filmed Gazebo, is removed.
- **Format:** animated WebP instead of GIF, for the page of the prototype tests too: `docs/media/` goes from 20 MB to under 10. GitHub does not play an MP4 of the repository inside a README.
- **Rejected:** a camera that follows the robot (`film_mission.py`): all the grass changes in each picture, 120 MB for the mission.
- **No figure on the speed or memory of OVRTX** in the repository: its license forbids it. The few that had slipped in are gone; the squashed commit does not carry the old ones.
