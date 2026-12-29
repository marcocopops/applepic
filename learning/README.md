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

## Apple task (M17)
```bash
# Starting poses: 3 min, once
env -u PYTHONPATH .venv/bin/python scripts/m17_resets.py --visualizer none

# Training: 38 min, 1.7 GB of VRAM. Add --checkpoint <model.pt> to continue a run
env -u PYTHONPATH timeout 90m .venv/bin/isaaclab train --rl_library rsl_rl --task ApplePic-Pick-Apple-SO101 \
  --num_envs 4096 --seed 42 --max_iterations 800 --run_name m17 --visualizer none

CK=$(ls -d $PWD/logs/rsl_rl/pick_apple_state/*_m17b)/model_1098.pt
# Watch four arms at real speed (Ctrl+C to stop)
env -u PYTHONPATH .venv/bin/isaaclab play --rl_library rsl_rl --task ApplePic-Pick-Apple-SO101 --num_envs 4 \
  --checkpoint "$CK" --visualizer newton_gl --real-time

# Success rate over 1024 fixed starts (line APPLEPIC_EVAL_RESULT)
env -u PYTHONPATH .venv/bin/isaaclab play --rl_library rsl_rl --task ApplePic-Pick-Apple-SO101 --num_envs 1024 \
  --checkpoint "$CK" --visualizer none --external_callback applepic_learning.pick_apple.evaluation.count_episodes

# Is it physical? Torques, release height, distance to the camera; --substeps 8 for finer physics
env -u PYTHONPATH .venv/bin/python scripts/m17_check.py --policy "$(dirname "$CK")/exported/policy.pt" --visualizer none
```

## Robust apple task (M18)
Same commands as M17 with the task `ApplePic-Pick-Apple-SO101-Robust`. Its runs are in `logs/rsl_rl/pick_apple_robust/`.
```bash
# Training from the M17 policy: 32 min, 1.6 GB of VRAM, with a brief peak of 5.8 GB when it starts
env -u PYTHONPATH timeout 90m .venv/bin/isaaclab train --rl_library rsl_rl --task ApplePic-Pick-Apple-SO101-Robust \
  --num_envs 4096 --seed 42 --max_iterations 600 --run_name m18 --visualizer none \
  --checkpoint $(ls -d $PWD/logs/rsl_rl/pick_apple_state/*_m17b)/model_1098.pt

CK=$(ls -d $PWD/logs/rsl_rl/pick_apple_robust/*_m18a)/model_1697.pt
env -u PYTHONPATH .venv/bin/python scripts/m17_check.py --robust --policy "$(dirname "$CK")/exported/policy.pt" --visualizer none
env -u PYTHONPATH .venv/bin/python scripts/check_onnx.py --checkpoint "$CK" --task ApplePic-Pick-Apple-SO101-Robust --presets ''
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

## Images of the main README
`scripts/readme_media.py` replays the checkpoints: `curve` measures their success (about 1 min, `--robust` for the errors of M18, results in
`reports/learning_curve.json`), `film` and `crowd` save images. Commands at the top of the script.

Results: [`reports/`](reports/).
