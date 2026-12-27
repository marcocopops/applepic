# M14 — Learning environment

Run on 2026-12-27. Task: `IsaacTutorial-Place-Vial-SO101` (NVIDIA tutorial, not ours yet), `presets=newton_mjwarp`.

## Versions
| | |
|---|---|
| GPU | RTX 5070 Laptop, 7.53 GiB VRAM, compute capability 12.0 (`sm_120`), 55 W limit |
| Driver | 595.112.07 |
| Python / torch | 3.12.3 / 2.11.0+cu130 (built with `sm_120`, no change needed for Blackwell) |
| Isaac Lab | 3.1.0, commit `49b8bd0` (D27) |
| Tutorial | commit `6eaa89a` |
| Newton / MuJoCo-Warp / Warp | 1.9.0 / 4.1.0 / 1.20.1 |
| RSL-RL (`rsl-rl-lib-extras`) | 6.0.0.2 |

`scripts/check_env.py` passes. Tutorial tests for the SO-101 task: 127 passed, 4 skipped (`cv2`, `leapp` not installed).

## Number of environments
| `num_envs` | Peak VRAM (whole GPU) | Steps/s | Time per iteration | 800 iterations |
|---|---|---|---|---|
| 4096 | 1789 MiB | 103,000 | 2.55 s | 34 min |
| 8192 | 3145 MiB | 117,000 | 4.50 s | 60 min |
| 16384 | 6081 MiB | 129,000 | 8.15 s | 109 min |
| 32768 | out of memory | | | |

Probes of 4 iterations (8 for 4096); the last column is an extrapolation. The largest value tested that fits is 16384, but it would
exceed the 90-minute limit. More environments barely raise the throughput, so training used 4096, the tutorial's setting.

## Training
- Seed 42, 4096 environments, 800 iterations (last one reached), 209.7 million steps.
- Wall time 1944 s (32 min 24 s), of which 4 min with a viewer open next to it.
- Peak VRAM 1789 MiB for training alone (2254 MiB with the viewer). Mean power 54 W, at most 62 °C.

| Iteration | `Episode_Termination/success` | Mean reward | Mean episode length (steps) |
|---|---|---|---|
| 0 | 0.021 | 1.48 | 59 |
| 50 | 0.496 | 4.08 | 342 |
| 200 | 0.581 | 4.82 | 257 |
| 300 | 0.665 | 5.36 | 243 |
| 400 | 0.846 | 7.20 | 166 |
| 500 | 0.987 | 8.29 | 114 |
| 799 | 0.999 | 8.09 | 73 |

`Metrics/success_rate` is not the episode success rate: it averages, over all environments, a flag that is true only on the last step of
a successful episode. It ends at 0.012 for a policy that almost always succeeds. Follow `Episode_Termination/success`, and keep in
mind that training episodes start at any of 8 phases of the task, some of them nearly finished.

## Evaluation
Tutorial episode counter, 1024 episodes, all from the home pose (128 start poses, 8 times each):

| | |
|---|---|
| **`success_rate`** | **0.996** (1020 / 1024) |
| grasp / lift / insertion | 1.000 / 1.000 / 0.999 |
| Time-outs / vial lost | 4 / 0 |
| Mean time to success | 7.1 s |
| Hard contacts with the rack | 0.7 % of episodes |

Limits: one training seed; the start poses are the tutorial's own; no `sim2real` randomization; the policy gets the exact vial pose.
