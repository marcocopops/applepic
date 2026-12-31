# R2: pick trained again for the robot to build (2026-12-30)

> **Correction (R3, same day): the criterion of R2 was not met by this policy.** "Success" below only means that the apple ended in the
> crate and the arm folded. Measured afterwards, this policy ignores the release point: it lets the apple go 26 cm away from it (median), over
> another apple in 67 % of the picks. The stored apples were fixed and the reward did not depend on the place, so nothing showed it. The
> release heights were also computed at the wrong place; they are corrected below. With one look at the apple instead of a continuous
> measurement, as on the robot, success is 0.84. In Gazebo: 13 apples of 30. The policy is trained again in R3.

**0.970 success over 1024 starts with all the perturbations of M18, crate holding 0 to 9 apples**
(required 0.85, but see above). Policy in [`../policies/pick_crate.onnx`](../policies/pick_crate.onnx), ONNX check passed. One training seed.

**Main reservation:** the apples already in the crate are fixed in this simulation. The arm can hit them, but cannot push them or make them roll.
R3 will test the policy in Gazebo, where they move.

![The trained policy with 0, 3, 6 and 9 apples in the crate, real speed](../../docs/media/prototype/learned_pick.webp)

## Task
The M17 and M18 tasks (same 55 observations, 6 actions, rewards and perturbations) on the robot of D35: `applepic_learning/prototype.py`.
- Sloping crate with its boards, cabin, head, camera boom and bumper. Touching the robot or a stored apple ends the episode as a failure.
- Apples of 6 to 9 cm in a zone of 20 x 20 cm, x 0.22 to 0.42 m and y -0.05 to 0.15 m in the robot frame.
- The apple is let go 3 cm above the floor, at the reachable place with the most room between the apples already there (`drop_point`).
- Crates: 36 for training, 12 others for all the results below, filled with the poses of apples settled in Gazebo.

## Training
4096 environments, seed 42, GPU memory 1.8 GB.

| Run | Task | Iterations | Time |
|---|---|---|---|
| `r2a` | exact sensors, from 1260 planned picks (84 % work when simply played) | 800 | 38 min |
| `r2b` | all perturbations, from `r2a` | 600 | 31 min |

## Results
1024 starts each, arm folded, crates never seen in training.

| | `r2a` | `r2b` (exported) |
|---|---|---|
| **All perturbations** (`isaaclab play`) | not measured | **0.970** |
| All perturbations (`m17_check.py`) | 0.574 | 0.967 |
| All perturbations, physics at 960 Hz | not measured | 0.935 |
| All perturbations, pad friction of 0.6 | not measured | 0.882 |
| No perturbation | 0.993 | 0.988 |
| Time per pick (`isaaclab play`) | 6.5 s, no perturbation | 9.7 s, all perturbations |

Success of `r2b` with all perturbations, by number of apples already in the crate (about 100 starts per column, so a few points of noise):

| | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
|---|---|---|---|---|---|---|---|---|---|---|
| 480 Hz | 0.98 | 0.98 | 0.94 | 0.98 | 0.97 | 0.98 | 0.98 | 0.96 | 0.97 | **0.92** |
| 960 Hz | 0.94 | 0.95 | 0.92 | 0.93 | 0.93 | 0.96 | 0.95 | 0.93 | 0.98 | **0.84** |
| Friction 0.6 | 0.87 | 0.90 | 0.88 | 0.84 | 0.90 | 0.89 | 0.91 | 0.90 | 0.93 | **0.82** |

- **The tenth apple is the hardest** in the three cases. 90 mm apples are the hardest size (0.90, against 0.96 to 1.00 for the others).
- **Failures** (`isaaclab play`): apple lost 1.6 %, too slow 1.3 %, robot or stored apple hit 0.2 %.
- **Head and boom:** never touched. The arm passes 4.3 cm from them (median of the closest point of each pick, 3.9 cm for the closest 5 %).
- **Release:** 2 to 8 cm above the floor (5th to 95th percentile), at the wrong place.
- **ONNX:** the file without local paths gives exactly the same outputs as the export.

## Limits
- Stored apples fixed (above), level ground, no grass.
- Friction of a real apple on the pads still to be measured: 0.88 at 0.6.
- The jaw holds with 70 % of its stall torque on average, as in M18: watch the heating of the real servo.
- Still exact in simulation, as in M18: the milestones (held, lifted, in the crate). R3 must also give the policy the release point, so the
  place of the apples in the crate has to be known or remembered.

## Reproduce
Commands in [`../README.md`](../README.md); film: `scripts/r2_film.py`.
