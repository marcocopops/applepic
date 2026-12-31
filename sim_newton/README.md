# The realistic world: Newton + OVRTX

A second simulation of the robot (D39, D42), beside Gazebo: physics by [Newton](https://github.com/newton-physics/newton) (MuJoCo solver, contact
model of the training), images by NVIDIA OVRTX (ray traced light and shadows), without the Isaac Sim application.
The robot comes from the same xacro as in Gazebo, the apples and the grass from the same generators, and it has the same ROS 2 topics (D43).
**Nothing holds an apple but friction.** The whole mission runs here too (T3c, D44; T3d, D46).

```bash
cd sim_newton
uv sync --locked                       # 3.4 GB on the disk
scripts/fetch_assets.sh                # bark, soil, sky: Poly Haven, CC0
env -u PYTHONPATH .venv/bin/python -m pytest -q tests          # physics only, no GPU, needs ROS for xacro
env -u PYTHONPATH .venv/bin/python scripts/bench.py pathtracing   # or minimal, warp: pictures in out/bench, memory, time per image
```
With ROS and the workspace sourced, from the root of the repository:
```bash
ros2 launch applepic_bringup sim_newton.launch.py orchard_config:=orchard_real.yaml x:=2.55 y:=4.05 detector:=true pick:=true world_args:="--trees 1"
scripts/check_newton.py drive [--localization gps]      # a square of 5 m: /odom and the localization against the true pose, no images, ~40 s
scripts/check_newton.py pick --seed 6 --rtf 2           # ten apples given to /pick; --view "x y z  x y z  fov": film camera
cd sim_newton && env -u PYTHONPATH .venv/bin/python scripts/camera_scenes.py head|wrist && cd .. && scripts/eval_newton_cameras.py head|wrist    # detector
SIMULATOR=newton TREES=1 ORCHARD_CONFIG=src/applepic_gazebo/config/orchard_real.yaml OUT=artifacts/one scripts/e2e_mission.sh 0.8 900 2    # mission: one tree; all six without TREES
```
Emptying full crates, only friction holding the apples (D45, D47), no ROS node: `OUT=<folder> scripts/unload_series.sh [--orchard orchard_red.yaml]`, about 4 min; one crate: `scripts/check_unload.py --crate 0 --film`.

A whole emptying at the depot, with its own eyes and the apples laid on the ground (D49): `scripts/check_depot.py [--trips 3 --film]`, GPU.

The whole mission with the crate emptied by the arm (D50): `UNLOAD=arm` in front of `scripts/e2e_mission.sh` (command in `CLAUDE.md`). It logs every pose, so the mission can be filmed afterwards with any camera:
`scripts/film_mission.py <OUT> <folder of pictures> [--speed 12 --from s --to s]`, then `scripts/make_film.py <folder of pictures> film.mp4`.
The images of the README come from the same log: `scripts/readme_shots.py`.

Pictures of the crate by the wrist camera, with the truth: `scripts/crate_scenes.py --set tuning|test`, scored by `scripts/eval_crate_view.py` (D48).

At most two worlds with images at once on this computer (RAM: 14 GB). Each one: its own `ROS_DOMAIN_ID` and `--output` folder.

The first start of OVRTX on a computer compiles its shaders: it is long, and it is not stuck. The next ones are quick.
OVRTX sends usage data to NVIDIA by default. `applepic_newton/ovrtx_camera.py` turns this off.

## Files
- `applepic_newton/urdf.py`: links, drawings and joints of the robot. `scene.py`: everything that is seen, as triangle meshes.
  `physics.py`: the Newton world. `usd.py` and `ovrtx_camera.py`: images with OVRTX. `warp_camera.py`: the ray tracer of Newton, for comparison.
  `orchard.py`: what a world is made of (trees of a config, or a pick bench).
- `scripts/ros_world.py`: the ROS node, physics and topics in one thread, images in another. One process: ROS Jazzy works with the packages of `.venv`.
- `scripts/one_tree.py`: the test scene. `scripts/bench.py`: compares the renderers.

## Go or no-go (T3a, 2026-12-31): GO
One tree, ten apples, 4 x 4 m of grass at 10,000 blades/m2, uneven ground, sky. Robot driving at 0.1 m/s for 10 s simulated, both cameras (1280 x 720 and
640 x 480) at 5 images/s. Computer: RTX 5070 Laptop, 8 GB.

| Renderer | What it lacks |
|---|---|
| **OVRTX path tracing** (kept) | |
| OVRTX Minimal | shadows are hard to see, light from the sky is missing |
| Newton Warp | no sky picture, no light bounces |

The license of OVRTX does not allow publishing its performance: the figures are in `docs/private/ovrtx_performance.md`, ignored by git. `scripts/bench.py` measures them again.

- Physics alone: 5.1 times real time at 480 Hz with MuJoCo on the **CPU**. MuJoCo Warp on the GPU gives 0.4 for one robot (it is made for thousands).

## Traps
- Always render the same list of cameras. When it changes from one call to the next, OVRTX builds its buffers again, which is slow.
- `builder.rigid_gap` is 0.1 m by default in Newton: thousands of useless contacts with the ground, 18 times slower. It is 1 mm here.
- A contact takes the larger friction of its two shapes. The caster needs `mujoco:geom_priority` to slide.
- MuJoCo lets things at rest slip slowly: apples crept by 1 to 3 mm/s. `noslip_iterations` (3) stops it, and the rolling distance stays the computed one.
- A wheel with a speed servo only (a damper) lets the stopped robot roll down the bumps. The servo here also holds the position.
- Two OVRTX that start together block one another: `ros_world.py` starts them one after the other (lock file).

## Not true yet
- The grass is only drawn: it does not slow the fingers, does not bend under the robot. Blades under an apple are left out at the start only.
- Assumed, never measured: errors of the IMU on pitch and roll (`--tilt-bias`, 0.5 degree), size of the bumps, density of the grass, friction of wheels and ground, wheel motors.
