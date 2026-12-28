# M17: apple pick task, state-based (2026-12-28)

**Criterion met: `success_rate` 0.996 over 1024 fixed starts** (required 0.90), on grounds not used in training. One training seed.

![Four trained arms](m17_pick.png)

## Task `ApplePic-Pick-Apple-SO101`
Code in `applepic_learning/pick_apple/`, built from NVIDIA's vial task. The robot sees its joints, the exact apple position and size, and
what it has done so far. It commands the six joints at 30 Hz.

| Randomized | Range |
|---|---|
| Apple position | the whole M16 pick zone, 24 x 24 cm |
| Apple diameter, mass | 6 to 9 cm (7 sizes, one per world), 120 to 250 g |
| Friction pads / apple, ground | 0.8 to 1.2, 0.3 to 0.8 |
| Ground | 6 bumps per world, up to 8 mm high; rolling resistance of 2 to 8 mm |

- **Success:** apple inside the basket, not touched, arm within 0.15 rad of its stowed pose, for a third of a second.
- **Failure:** apple dropped or pushed away, arm link inside the robot or the ground, 20 s elapsed.
- **Physics:** 480 Hz, elliptic cone (M16). Motor torque limited to 2.94 N m, the stall torque of the 12 V servos.
- **Action scale:** 0.03 to 0.15 rad. With the tutorial's 0.033 the shoulder turns at 0.25 rad/s and the elbow does not move.

## Starting poses
`scripts/m17_resets.py` plans 420 collision-free picks, plays them in 1260 worlds and records 163,000 poses of those that succeed. The
script succeeds in 91 % of the worlds. In training, 80 % of the episodes start from these poses, so every step of the pick is practised
from the beginning. Evaluations always start with the arm folded.

## Training
4096 environments, seed 42, PPO settings of the tutorial, RTX 5070 Laptop.

| Run | Iterations | Wall time | Peak VRAM (whole GPU) |
|---|---|---|---|
| `m17a` | 800 | 2289 s | 1699 MiB |
| `m17b`, from `m17a`, with a cost for releasing the apple too high | 300 | 850 s | 1601 MiB |

`m17a` already met the criterion (0.999) but let the apple go at 0.54 m, 25 cm above its place in the basket. `m17b` is the one to keep.

## Checks
Median values, 1024 starts, `scripts/m17_check.py` unless stated.

| | `m17a` | `m17b` |
|---|---|---|
| Success, official evaluation (`isaaclab play`) | 0.999 | **0.996** |
| Success, physics at 960 Hz instead of 480 Hz | 0.978 | 0.979 |
| Success, pad friction of 0.6, below the training range | 0.927 | **0.686** |
| Height of the apple when released | 0.54 m | 0.39 m |
| Top speed of the falling apple | 1.9 m/s | 1.2 m/s |
| Time per pick | 6.2 s | 6.4 s |

## To fix in M18
- **Close to the camera:** the arm passes 8 mm from the camera or its mast (4 mm for the closest 5 %, measured on 24 points per link).
  No contact, but the real arm needs more room: add a cost for the distance.
- **Slippery apples:** `m17b` loses a third of them at a friction of 0.6. Train with a wider range.
- **Torque:** the pan, lift and both wrist motors reach their limit at times. The jaw holds with 67 % of the stall torque on average,
  which would heat a real servo.
- **Known state:** the policy uses the exact apple position, even in the gripper, and exact milestones. The real robot will have to
  estimate them.

## Reproduce
Commands in [`../README.md`](../README.md). The evaluation counter is ours (`pick_apple/evaluation.py`): the tutorial's checks its own
vial poses and cannot run another task. It follows the same rule, one first episode per environment.
