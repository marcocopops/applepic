# Layout of the prototype (2026-12-29, crate changed on 2026-12-30)

Decisions D34 and D35. The robot simulated today cannot be emptied by its own arm: with the same tool, **none** of the apples of its basket can be
taken back (too high, too far). This study compares three layouts and fixes the one to build.

![Chosen layout](robot_layout.png)

## Chosen layout
Origin on the drive axle, x forward, y left. Values in `scripts/robot_layout.py` (`CHOSEN`).

| Part | Position and size |
|---|---|
| Arm | pan axis x 12 cm, y 11 cm, mounting face 15.5 cm high, turned 90° to the right (its 220° cover the front and the crate) |
| Crate | removable box, 38.5 x 50 cm, only 28 cm wide beside the arm; set 5° nose down, front edge 15 cm high; walls 10 cm above the floor, 7 cm towards the arm; three boards across the corners; 1 cm of foam on the walls |
| Pick zone | 20 x 20 cm, x 22 to 42 cm, y -5 to 15 cm |
| Folded arm | pan -102.9, lift -74.1, elbow -72.5, wrist -65.9, roll 5.4, jaw 0 degrees: 2 cm above any pile seen in simulation, behind the bumper, 42 cm high |
| Frame | two rails 12 cm above the ground, a plate under the arm, a 63 cm bumper at x 18 cm |
| Drive wheels | 25 cm, 61 cm overall width; motors of 37 mm diameter or less under the crate (10.6 cm above the ground) |
| Caster | 12 cm, at the back, under the cabin |
| Cabin | 20 x 50 x 21 cm: battery (space for 12.8 V 30 Ah, about 3.7 kg), computer, drivers, 12 V and 5 V supplies |
| Head | camera 65 cm high on a stiff boom, 15 cm ahead of the head; RTK antenna on top on a 10 cm metal plate, 31 cm behind the axle (lever arm to correct with the heading) |
| Wrist camera | USB module on the gripper |

## Results
| | A: arm beside the crate | B: arm ahead of the crate | C: arm between two crates | **Chosen (B, raised)** |
|---|---|---|---|---|
| Apples of a full crate the arm can take out, 9 cm | 10/12 | 10/12 | 10/10 | **10/10** |
| Same with 6 cm apples | 9/12 | 10/12 | 10/10 | **10/10** |
| Pick zone, apples of 6, 7.5 and 9 cm | 20 cm | 20 cm | 10 cm | **20 cm** |
| Middle of the zone, sideways from the robot axis | 29 cm | 5 cm | 7 cm | **5 cm** |
| Paths from the zone to the crate | 50/50 | 50/50 | 50/50 | planned and played in Gazebo |
| Distance between two piles beside the robot | 48 cm | 57 cm | 40 cm | **48 cm** |
| Zone seen by the head camera, arm folded, crate full | 6 % | 83 % | 8 % | **75 %** |
| Height under the crate | 10.5 cm | 10.5 cm | 10.5 cm | **15 cm** |

A, B and C are first drafts, without frame and bumper, their apples on fixed seats. The apples of the chosen crate roll: see below. "Raised" leaves room for the motors, a 12 cm caster and longer grass.

A 40 x 30 x 12 cm crate on the ground: 7 seats of 12 can be emptied from one stop, so sorting a whole crate takes two stops.

## Crate with a sloping floor (D35)
`scripts/check_crate.py`: twelve crates filled one apple at a time in Gazebo (9 cm, 6 cm, mixed). The arm planner then takes out one apple
after the other, and the others roll in between.

| Crate | Apples taken out, level ground |
|---|---|
| Plain box with a sloping floor | 79/119 |
| With boards across the corners and foam on the walls | 108/116 |
| Board behind the arm as high as the walls, apples put down gently, a finger may push an apple 5 mm aside | **120/120** |

- Without the boards, the apples stop behind the arm or in the front corners, where the gripper cannot go down.
- Without foam, the finger does not fit between a wall and a 6 cm apple.
- First idea of D34, ten holes of 3.8 cm: every apple in its place, but one more thing to aim at, and unreachable small apples from 4.2 cm on.

## Where the driven wheels go
Smallest slope that tips the robot, over four cases (empty, and full with the arm stretched ahead, left, ahead right):

| | Tips at | Weight on the driven wheels, full |
|---|---|---|
| Draft B: axle at the middle of the crate, caster at the back | 14° | 82 to 86 % |
| Motors at the back, caster at the front | 27° | 51 to 55 % |
| **Chosen: axle near the front of the crate, caster at the back** | **32°** | 66 to 69 % |

In long grass the large driven wheels meet the ground first and the small caster carries only a third of the weight.

## Two cameras
- **Weight:** a 30 g wrist camera takes the most loaded joint from 47 to 49 % of the stall torque (250 g apple, 2.94 N m).
- **Sorting:** the wrist camera moves with the apple and sees 29 % of its skin. Turned in front of the head camera, the rest can be seen,
  except under the fingers.
- **Driving:** with the wrist camera alone, the arm would have to stay up under the branches, and the robot would see nothing while picking.
- The crate hides the near side of the pick zone from the head camera (first ground at 30 cm): the wrist camera has to do the last look.
  Zone seen: nothing at 50 cm high, 36 % at 60 cm, 72 % with a boom of 15 cm, 75 % with the boom and 65 cm (chosen), 50 % with a boom of 25 cm: the
  zone then leaves the image. The arm passes at least 9 cm from the boom on 42 planned paths.

## Limits
- Geometry only: no contact, no dynamics. A place is "reachable" when one of the sampled poses is free of collision; the gripper is within
  15° of vertical, as in M16.
- **Every mass is an estimate** (14.8 kg empty, 17.6 kg full). Redo the balance with the real parts.
- Tipping angles are static, in the worst direction: no bump, no braking.
- Paths are joint lines with at most one pose in between, not what the learned policy will do.
- In Gazebo (R1, arm folded, crate full, high-grip wheels) the robot tips forward between 34° and 39°; 37.0° computed for that model.
  With the normal wheels of the simulation it slides down first, from about 30°.
- Battery life, motors and wheel grip in grass are not computed.

## Reproduce
From `learning/`, about 80 s, CPU only:
`env -u PYTHONPATH OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/robot_layout.py`
