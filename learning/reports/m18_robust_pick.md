# M18: apple pick robust to perception and hardware error (2026-12-28)

**Criterion met: 0.924 success over 1024 starts with all perturbations** (required 0.85), 0.995 without. ONNX check passed, policy in
[`../policies/pick_apple_robust.onnx`](../policies/pick_apple_robust.onnx). One training seed.

**Main reservation:** with the physics computed twice as finely (960 Hz), success with all perturbations falls to **0.775**. The cause is not
known. The M20-M22 trials in Gazebo, another physics engine, will tell whether it matters.

![Four arms with all perturbations](m18_robust.png)

## Task `ApplePic-Pick-Apple-SO101-Robust`
The M17 task and observation layout, with imperfect sensors and motors (`robust_cfg.py`, `robust_mdp.py`, `estimate.py`).

| Perturbation | Range |
|---|---|
| Apple position, noise at each measurement | sigma 1.5 cm on each axis |
| Apple position, bias for the whole episode | up to 2 cm, any direction |
| Dropouts (the last measurement repeats) | 0.1 to 0.5 s, about one every 2 s |
| Apple diameter given to the policy | ±3 mm |
| Encoder bias | ±0.01 rad per joint, which also moves the believed gripper pose |
| Drive gains | arm stiffness x0.85 to 1.15, jaw stiffness x0.6 to 1.7, damping x0.7 to 1.5 |
| Joint friction, armature, viscosity | x0.6 to 2.5, x0.7 to 1.5, x0.6 to 3.5 |
| Pad friction | 0.6 to 1.3 (0.8 to 1.2 in M17) |

The motor and encoder ranges are those of the tutorial's `sim2real` preset. The policy gets the last measurement and a running average of the
last 10, kept in the gripper frame once the apple is held. Two costs are new: passing within 4 cm of the camera, and motor torque.
Episodes last up to 30 s and 40 % start from a recorded pose.

## Training
Run `m18a`, continued from `m17b`: 4096 environments, seed 42, 600 iterations, 1915 s. VRAM (whole GPU): 1607 MiB, with one sample at
5775 MiB while starting.

## Results
1024 starts each. "Before" is the M17 policy `m17b`.

| | Before | `m18a` |
|---|---|---|
| **All perturbations** (`isaaclab play`) | 0.398 | **0.924** |
| All perturbations, physics at 960 Hz | not measured | **0.775** |
| No perturbation | 0.996 | 0.995 |
| No perturbation, pad friction of 0.6 | 0.686 | 0.761 |
| Time per pick, all perturbations | 9.7 s | 9.1 s |
| Arm to camera, all perturbations: median, closest 5 % | 10 cm, 0.2 cm | 5.5 cm, 3.5 cm |
| Episodes touching the camera, all perturbations | 4.8 % | 0.1 % |

The median distance of the M17 policy is not comparable: many of its episodes stop before the arm gets near the camera.

- **Failures:** almost all are lost apples (7.4 %). They are rarer for apples of 60 and 65 mm (0.98 success) than for larger ones (0.88 to 0.92).
- **ONNX:** largest difference with torch 3.1e-6 over 1000 samples, 0.01 ms per step on one CPU thread.

## Limits
- **Slippery apples** still fail one time in four at a friction of 0.6. The friction of a real apple on the pads must be measured.
- **Torque:** every motor still reaches its limit at times. The jaw holds with 71 % of the stall torque on average, so the cost changed little.
- **Still exact in simulation:** the milestones (apple held, lifted, in the basket) and the gripper speed. M21 must rebuild them on the robot.
- **The averaging is outside the ONNX file:** `estimate.py` must be reproduced on the robot, as must the clipping of actions to [-1, 1].

## Reproduce
Commands in [`../README.md`](../README.md).
