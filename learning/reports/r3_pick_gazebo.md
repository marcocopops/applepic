# R3: `/pick` on the robot to build (2026-12-30)

**164 apples of 180 in the crate in Gazebo (91 %)**, 18 series of ten (required: 8 of 10). 17 series reach it, one has 7. The success is the one of the training (0.917).
Apples of 6 to 9 cm, place given up to 2 cm wrong, size not given, level ground. Policy in [`../policies/pick_crate.onnx`](../policies/pick_crate.onnx).

![The trained policy with 0, 3, 6 and 9 apples in the crate, real speed](../../docs/media/prototype/learned_pick.webp)

## How a pick goes
1. **Look.** The arm stops above the zone, jaw open, and measures the apple in three pictures of the wrist camera: 1 mm off (median), size 1 to 2 mm too small.
   Gazebo pictures are clean: expect worse outside.
2. **Pick.** The learned policy takes over from there. It does not see the apple again.
3. **Let go** at a place that depends only on how many apples are already in the crate (`DROP_ORDER`): the robot does not look into its crate.
4. **Again if missed.** Nothing held after 5 s: the arm goes back up and looks again, three looks at most.

About 13 s per pick.

## Policy trained again
R2 ignored the release point ([its report](r2_pick_crate.md)). Changes: the reward depends on the distance to that point; the apple is measured once, as
on the robot; most picks start from the looking pose. 500 iterations from the R2 policy, all perturbations of M18. 1024 starts, crates never seen:

| | Apple in the crate | Within 5 cm of the release point too |
|---|---|---|
| **All perturbations** | **0.917** | **0.891** |
| Physics at 960 Hz | 0.881 | 0.841 |
| Pad friction of 0.6 | 0.815 | 0.735 |

- Release: 1 cm from the point (median), 4 cm (95th percentile), 1 to 4 cm above the floor.
- By number of apples already in the crate, 0 to 9: .91 .92 .90 .89 .94 .91 .93 .92 .96 .89.
- The R2 criterion (0.85) is met with the release point counted. One training seed.

## What Gazebo showed
| Policy and skill | Apples in the crate |
|---|---|
| R2 policy, one look, jaw closed on arrival | 13 of 30 |
| R2 policy, one look, jaw open | 17 of 30 |
| R3 policy, one look | 29 of 30, and one series where nothing was ever held |
| R3 policy and safety nets, seeds used to tune them (0 to 5) | 56 of 60 |
| Same, seeds never used before (6 to 10, 12) | 57 of 60 |
| Same, filmed, seeds 5 to 8, 10, 12 | 52 of 60 |
| **Jaw correction below completed**, seeds 6 to 10, 12 | **55 of 60** |

The same seed gives a different result from one run to the next: a single series says little.

Four faults of the skill, not of the policy, found and corrected:
- **Nothing held in a whole simulation** (2 starts out of 12): `apple_holder` now waits for the Gazebo topics before it subscribes. Never seen again since, cause probable but not proven.
- **Apple missed:** the policy went on for 30 s at the old place and could not fold the arm from there. Hence the second look.
- **Apple held askew:** the arm stopped 5 cm from the release point and waited. The jaw is now opened after 1 s.
- **Jaw closed again on an apple just let go**, which took it out of the crate: it opens for a third of a second after each new touch.

## Limits
- **A missed apple rolls away for ever in Gazebo**, which has no rolling friction: the five misses of the last six series are apples that rolled out of reach after a bad grasp. In grass it should stop close by.
- The last three apples of a crate have less room: 56 to 58 % land with 3 cm to spare, against 95 % of the first seven (`check_drop_order.py`). Nose up by 5°, it gets bad from the sixth or seventh.
- Slippery fingers still cost the most (friction 0.6).
- The apple is attached to the gripper once both fingers touch it and the jaw squeezes, as in M21.
- No grass, no slope, no wind-moved light in these picks.

## Reproduce
`scripts/check_skill_pick.sh --seed n` and `scripts/check_drop_order.py` from the root; training in [`../README.md`](../README.md).
