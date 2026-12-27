# M16: payload and reach of the SO-101 on the ApplePic chassis (2026-12-27)

**Verdict: GO by the criterion**, with two conditions for the real arm: **12 V servos** and **rubber pads on the fingers**.

| Criterion | Required | Measured |
|---|---|---|
| Ground zone with a top-down grasp | 20 x 20 cm | **24 x 24 cm**, apples of 6, 7.5 and 9 cm |
| Most loaded joint, 250 g held 10 cm above the ground | under 80 % of 3.35 N m | **49 %** (shoulder lift, simulated), 43 % (computed) |
| Gripper opening | fits a 9 cm apple | jaw at 59° around the apple, it opens to 100° |

## Mount
![Reachable cells](m16_reach.png)

Chosen by the human: **front left corner**, on a shelf 15 cm above the ground. Values in `applepic_learning/mount.py`, robot frame
(x forward from the wheel axis, y left):

| Item | Position |
|---|---|
| Arm pan axis | x = 0.470, y = 0.231, mounting face at z = 0.15, arm facing forward |
| Pick zone (apple centre) | x 0.54 to 0.78, y 0.08 to 0.32 |
| Basket (outer box) | x 0.02 to 0.30, y -0.19 to 0.19, z 0.25 to 0.33 |

- **On the chassis (25 cm):** too high, only 10 x 10 cm.
- **Shelf:** apples still pass under it (at least 10 cm of clearance). At 20 cm high the square falls to 18 cm; 11 and 15 cm both give
  24 cm, and 15 cm reaches the basket better.
- **Front centre:** same reach, but 47 % of the arm base stays in the camera image, and the basket is almost out of reach.
- **Corner:** folded, no part of the moving arm is in the image; 6.5 % of the base is.
- **Basket:** it has to move forward by 20 cm and be 8 cm high instead of 12. The arm drops a 9 cm apple at x = 0.17, y = 0.11, so
  apples land in the left half of the basket.

The arm sticks out about 10 cm in front of the bumper when folded: M20 and M22 must take it into account.

## Torques
Peak over the pick zone, in % of the 3.35 N m limit of the Isaac Lab asset. "Computed" is static, for the least loaded pose. "Simulated"
is the whole arm in Newton, over the lifts that succeeded.

| Joint | Computed, holding | Simulated, holding | Simulated, lifting |
|---|---|---|---|
| shoulder_pan | 0 | 2.5 | 9.8 |
| shoulder_lift | 43.2 | 49.3 | 59.1 |
| elbow_flex | 25.4 | 25.4 | 33.9 |
| wrist_flex | 6.5 | 10.5 | 30.6 |
| wrist_roll | 0.7 | 4.0 | 8.3 |
| gripper | - | 40.6 (set) | 40.6 (set) |

**Real servos are weaker than the asset.** [Waveshare](https://docs.waveshare.com/ST3215_Servo) gives for the ST3215:

| Version | Stall torque | Shoulder lift, holding (1.65 N m) | Shoulder lift, lifting (1.98 N m) | Rated torque |
|---|---|---|---|---|
| 7.4 V | 1.91 N m (19.5 kg cm) | 86 % | 104 %: **not enough** | 0.49 N m |
| 12 V | 2.94 N m (30 kg cm) | 56 % | 67 % | 0.98 N m |

Even at 12 V, the worst hold is above the rated (continuous) torque: hold an apple for seconds, not minutes.

## Grip
The moving jaw touches the apple at an angle (31° to 45° from the fixed finger, 6 to 9 cm apples), so it pushes the apple down and out.
Friction has to hold it. Whole arm, 25 ground positions, 250 g apples, lifted 10 cm and held 2 s:

| Friction | 6 cm | 7.5 cm | 9 cm |
|---|---|---|---|
| 0.6 | 18/24 | 17/25 | 13/25 |
| 0.8 | 24/24 | 25/25 | 19/25 |
| 1.0 | 24/24 | 25/25 | 25/25 |

For 6 cm apples, one corner of the zone has no collision-free scripted motion. The gripper alone shows the same trend; the wrist camera
mount changes nothing. The friction of a real apple on the real pads is **not known**: measure it before relying on 9 cm apples.

## For M17
- **Contact settings:** the tutorial's (pyramidal cone, 240 Hz) lose nearly every apple. Elliptic cone at 480 Hz holds them, and 960 Hz
  with a ten times higher `impratio` agrees. The ground needs its own friction (`geom_priority`), otherwise it takes the apple's.
- **Action scale:** actions are offsets from the measured position, so scale x stiffness caps the torque. The elbow needs 0.85 N m to
  hold, the tutorial allows 0.49 N m (14.7 N m/rad x 0.033 rad).
- **Smooth lift:** an abrupt start or stop throws the apple out.

## Limits
- The apple is a rigid, perfect sphere; no stem, no bruise, no soft pad.
- The scripted arm knows the apple position exactly and compensates for gravity.
- Only the gripper and jaw collide in the simulation; the other links were checked for collisions when the motion was planned.
- Tilt up to 15° from vertical is accepted as "top-down".

## Reproduce
From `learning/`, about 1 min each: `env -u PYTHONPATH .venv/bin/python scripts/m16_reach.py` (map, torques, basket, folded pose),
`scripts/m16_lift.py` (whole arm, `--view` to watch) and `scripts/m16_grip.py` (gripper alone).
