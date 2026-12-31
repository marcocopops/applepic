# ApplePic learning project

Trains the grasping skill of the SO-101 arm in Isaac Lab 3.1 (Newton physics, no Isaac Sim application). It is a `uv` project separate
from the ROS workspace. It holds our
apple task (M17), the M16 study of the arm on the ApplePic chassis, and NVIDIA's vial tutorial, unchanged.

Run everything from `learning/`. **Keep `env -u PYTHONPATH`** in a shell where ROS is sourced: ROS Python paths otherwise leak in.

## Set up
Needs `uv`, `git lfs`, an NVIDIA driver for CUDA 13 and about 25 GB of free disk.
```bash
./scripts/setup_third_party.sh   # tutorial at a pinned commit, SO-101 assets, start poses
uv sync --locked
env -u PYTHONPATH .venv/bin/python scripts/check_env.py   # must end with PASS
```
If `nvidia-smi` fails after a kernel update, the NVIDIA module for the new kernel is missing:
`sudo apt install linux-modules-nvidia-595-open-generic-hwe-24.04`, then reboot.

## Train
```bash
# Pipeline check: 3 iterations, about 2 min the first time (GPU kernels are compiled)
env -u PYTHONPATH .venv/bin/isaaclab train --rl_library rsl_rl --task IsaacTutorial-Place-Vial-SO101 \
  --num_envs 64 --max_iterations 3 --run_name smoke --visualizer none presets=newton_mjwarp

# Full training: 800 iterations, 32 min, 1.8 GB of VRAM
env -u PYTHONPATH timeout 90m .venv/bin/isaaclab train --rl_library rsl_rl --task IsaacTutorial-Place-Vial-SO101 \
  --num_envs 4096 --seed 42 --run_name m14 --visualizer none presets=newton_mjwarp
```
Checkpoints go to `logs/rsl_rl/so101_vial_state/<date>_<run_name>/`. Curves:
`env -u PYTHONPATH .venv/bin/tensorboard --logdir logs/rsl_rl/so101_vial_state`. Follow `Episode_Termination/success`, not
`Metrics/success_rate` (see `reports/m14_environment.md`).

## Watch, evaluate, export
```bash
CK=$(ls -d $PWD/logs/rsl_rl/so101_vial_state/*_m14)/model_799.pt

# Watch four arms at real speed (Ctrl+C to stop)
env -u PYTHONPATH .venv/bin/isaaclab play --rl_library rsl_rl --task IsaacTutorial-Place-Vial-SO101 --num_envs 4 \
  --checkpoint "$CK" --visualizer newton_gl --real-time presets=newton_mjwarp

# Success rate over 1024 episodes from the home pose (line SO101_EVAL_RESULT)
env -u PYTHONPATH .venv/bin/isaaclab play --rl_library rsl_rl --task IsaacTutorial-Place-Vial-SO101 --num_envs 1024 \
  --checkpoint "$CK" --visualizer none \
  --external_callback isaaclab_tutorial.utils.evaluation.install_episode_counter presets=newton_mjwarp

# Export to ONNX and compare with torch
env -u PYTHONPATH .venv/bin/python scripts/check_onnx.py --checkpoint "$CK"
```
`isaaclab play` always exports the policy to `exported/` next to the checkpoint. The ONNX model is two files (`policy.onnx` and
`policy.onnx.data`), and its actions must be clipped to [-1, 1]. Do not pass `--deterministic` (it breaks this scene).

## Apple task on the robot of D35 (R2, R3)
The task since the branch `robot-d34`: pick an apple of 6 to 9 cm in front of the robot, let it go where there is room in the sloping crate (0 to 9
apples in it already), fold the arm. The version for the old robot (M17, M18) is on `main`; its checkpoints do not fit this task.
```bash
# Starting poses: about 14 min of planning on 12 CPU cores, then 2 min on the GPU, once
env -u PYTHONPATH OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/r2_resets.py --plan
env -u PYTHONPATH .venv/bin/python scripts/r2_resets.py --visualizer none

# 1. Exact sensors. Add --checkpoint <model.pt> to continue a run
env -u PYTHONPATH timeout 90m .venv/bin/isaaclab train --rl_library rsl_rl --task ApplePic-Pick-Apple-SO101 \
  --num_envs 4096 --seed 42 --max_iterations 800 --run_name r2 --visualizer none
# 2. From there, with the sensor and motor errors of M18
env -u PYTHONPATH timeout 90m .venv/bin/isaaclab train --rl_library rsl_rl --task ApplePic-Pick-Apple-SO101-Robust \
  --num_envs 4096 --seed 42 --max_iterations 600 --run_name r2 --visualizer none --checkpoint <model of step 1>
# 3. Same command from step 2 with --max_iterations 500 --run_name r3: the exported policy. Since R3 the task looks at the apple once
#    and rewards the release point; the runs of steps 1 and 2 were made before that change.
```
Runs are in `logs/rsl_rl/pick_apple_state/` and `pick_apple_robust/`. With `CK` a checkpoint:
```bash
# Watch four arms at real speed (Ctrl+C to stop)
env -u PYTHONPATH .venv/bin/isaaclab play --rl_library rsl_rl --task ApplePic-Pick-Apple-SO101-Robust --num_envs 4 \
  --checkpoint "$CK" --visualizer newton_gl --real-time

# Success rate over 1024 fixed starts, with crates never seen in training (line APPLEPIC_EVAL_RESULT)
env -u PYTHONPATH .venv/bin/isaaclab play --rl_library rsl_rl --task ApplePic-Pick-Apple-SO101-Robust --num_envs 1024 \
  --checkpoint "$CK" --visualizer none --external_callback applepic_learning.pick_apple.evaluation.count_episodes

# Is it physical? Torques, place and height of the release, distance to the camera, success by number of apples; --substeps 8 for finer physics,
# --look to start every pick from the pose where the robot looks at the apple
env -u PYTHONPATH .venv/bin/python scripts/m17_check.py --robust --look --policy "$(dirname "$CK")/exported/policy.pt" --visualizer none
env -u PYTHONPATH .venv/bin/python scripts/check_onnx.py --checkpoint "$CK" --task ApplePic-Pick-Apple-SO101-Robust --presets ''
```

## Look at the apple (R3)
Poses where the arm stops to look at the apple, written to `src/applepic_skills/config/look.json` (about 1 min, CPU):
```bash
env -u PYTHONPATH CUDA_VISIBLE_DEVICES= .venv/bin/python scripts/r3_look_poses.py
```

## Reference for Gazebo (M21)
Plays the ONNX policy on the CPU (~25 s) and writes what the ROS side needs: the numbers of the task next to the policy, and one recorded pick for the tests.
```bash
env -u PYTHONPATH CUDA_VISIBLE_DEVICES="" .venv/bin/python scripts/m21_reference.py --device cpu --visualizer none
```

## Arm on the chassis (M16)
`applepic_learning/` holds the arm model (`so101.py`), the reach study (`reach.py`) and the chosen mount (`mount.py`).
```bash
env -u PYTHONPATH .venv/bin/python scripts/m16_reach.py         # reach map, torques, basket, folded pose
env -u PYTHONPATH .venv/bin/python scripts/m16_lift.py --view   # watch the arm pick three apples; without --view: measure
env -u PYTHONPATH .venv/bin/python scripts/m16_grip.py          # gripper alone: apple size, depth, friction
env -u PYTHONPATH .venv/bin/python -m pytest -q tests
```

## Layout of the prototype (D34)
`applepic_learning/layout.py` checks where the arm reaches on a robot layout, and its balance; `scripts/robot_layout.py` compares the layouts and
draws the chosen one (about 40 s, CPU). The simulated robot follows it since R1, the training task since R2 (`applepic_learning/prototype.py`). Report: `reports/robot_layout.md`.
```bash
env -u PYTHONPATH OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/robot_layout.py
```

## Images of the main README
`scripts/readme_media.py` replays the checkpoints: `curve` measures their success (about 1 min, `--robust` for the errors of M18, results in
`reports/learning_curve.json`), `film` and `crowd` save images. Commands at the top of the script.

Results: [`reports/`](reports/).
