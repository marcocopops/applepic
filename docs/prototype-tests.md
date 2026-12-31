# Tests of the robot to build

What was tried on the robot of decisions D34 and D35 before building it, what happened, and what to remember with the real parts in hand.
Positions and drawing: [`robot_layout.md`](../learning/reports/robot_layout.md). Things to buy, weigh and measure:
[`human-actions.md`](ai-workflow/human-actions.md).

**These are simulations.** Every mass is an estimate, the ground is flat and hard, the wheels grip like rubber on a dry floor.
The order of magnitude helps to choose; the numbers must be measured again on the prototype.

![The simulated robot, arm folded, crate full](media/prototype/robot.jpg)

![Walk around the robot](media/prototype/turn.webp)

![Front, side, top and back](media/prototype/views.jpg)

## Before you build: the short list
| Do | Because |
|---|---|
| Weigh every part, put the masses in `applepic.urdf.xacro`, run `scripts/check_tipping.py` | the balance rests on estimates |
| Keep the battery in the cabin, low, behind the axle | it is the counterweight of the arm and the apples |
| Keep the axle under the front of the crate, not under its middle | 32° instead of 14° before tipping |
| Crate: floor 5° down towards the arm, walls 10 cm, **7 cm** on the side of the arm | at 6 cm apples jump out, at 8 cm the small ones cannot be taken out |
| Boards across three corners, 1 cm of soft foam on the walls | otherwise a third of the apples cannot be reached |
| Put each apple where there is room, not on top of the others | an apple on top rolls or jumps over the front wall |
| Empty the crate on level ground, or nose down | nose up by 5°, a quarter of the apples stay in |
| Use the folded pose below, not a tighter one | it passes 2 cm above the apples |
| Motors of 37 mm diameter or less | they have to fit under the crate |
| Correct the position of the GPS antenna in the software | it is 31 cm behind the axle |
| Drive slowly on a slope | the wheels slip well before the robot tips |

## 1. The crate
A plain box, 38.5 x 50 cm, set 5° nose down: the apples roll towards the arm by themselves. It goes on to the bumper beside the arm.

![Ten apples put down one by one](media/prototype/fill.webp)

![The full crate, its three corner boards and its foam](media/prototype/crate.jpg)

Twelve crates of ten apples (9 cm, 6 cm, mixed) are emptied one apple at a time (`scripts/check_crate.py`); the others roll in between.

| Crate, level ground | Apples taken out |
|---|---|
| Plain box | 79/119 |
| With corner boards and foam | 108/116 |
| Board behind the arm raised to 10 cm, apples put down gently, a finger may push an apple 5 mm aside; front wall 6 or 7 cm | **120/120** |
| Same, front wall 8 cm | 104/120, only small apples left |

| Robot on a slope, final crate | Apples taken out |
|---|---|
| 5° nose down | 120/120 |
| 5° nose up (the floor is then level) | 92/120 |

**Remember:**
- With the wrist camera taken into account and three other fillings, the final crate gives 360/360.
- The planner knows the exact place of every apple and moves the arm without error. The real arm will miss some: this shows that the gripper
  has room, not that the robot can do it alone.
- The arm has since emptied such crates by itself, seen by its wrist camera and held by friction only, in the realistic world: [`unload.md`](../learning/reports/unload.md).
- The foam must be soft: the check lets a finger push into it.
- Ten apples of 9 cm fit in one layer. Let each one go where there is room, in the back half, a few centimetres above the floor.

## 2. Picking, storing and emptying
![The arm picks two apples, stores them, then takes two out](media/prototype/tour.webp)

Two apples go from the ground to the crate, two others from the crate to the two piles.
Computing times are cut out. Same warning: planned movements with true positions, not the learned policy (test 9).

## 3. Driving and braking with a full crate
Ten apples of 9 cm and 250 g, 1 m/s, sudden stop, then reverse, pivot and curve. White lines every 50 cm.

![Braking on flat ground and 8 degrees downhill](media/prototype/brake.webp)

![Over three boards of 2 cm](media/prototype/bump.webp)

| Ground | Largest extra tilt | Apples kept | Largest position error |
|---|---|---|---|
| Flat | 1.5° | 10/10 in 2 runs | 6 cm |
| 8° (14 %) downhill, uphill, sideways | 2.3° | 10/10 in 4 runs | 7 cm |
| 15° (27 %) downhill, uphill, sideways | 2.8° | 10/10 in 6 runs | 16 cm |
| 20° (36 %) downhill | 1.8° | 10/10 in 1 run | 20 cm |
| Flat, three boards of 2 cm | 3° | 10/10 in 5 runs | 5 cm |

**Remember:**
- An apple on top of the others is the weak point: with a filling that stacked them, one apple was lost in 3 runs of 3 at 15° downhill and in 1 run of 3
  over the boards.
- Downhill the wheels slip when braking, so the wheel odometry is wrong for a moment: brake gently on the real robot, and trust the GPS and
  the gyro more than the wheels.

## 4. Standing on a steep slope: it slides first
![The robot slides down a 30 degree slope](media/prototype/slide.webp)

With its wheels locked, the robot holds at 20° and slides at 30°. Only the two driven wheels hold it: they carry about 60 % of the weight,
the caster turns freely.

**Remember:** wet grass grips much less than this ground, so expect sliding at a much smaller angle. Try it by hand on your slope, with the
crate full, before letting the robot drive there.

## 5. Tipping forward
Same robot with wheels that cannot slip, to find the real limit.

![Holds at 34 degrees, tips over at 39](media/prototype/tip.webp)

Computed with the arm folded: 37.0°. Gazebo agrees: it holds at 34° and tips at 39°. With the arm stretched ahead and an apple in the
gripper, the layout study gives 32°.

**Remember:** this margin comes from the place of the axle and of the battery. Three layouts of the study:

| Layout | Tips at |
|---|---|
| Axle under the middle of the crate, caster at the back | **14°**: rejected |
| Motors at the back, caster at the front | 27°, and the small caster ploughs through long grass first |
| Axle near the front of the crate, battery at the back (chosen) | 32° |

A lighter battery, or one placed further forward, reduces it. Run the check again after any change.

## 6. Where the arm can go
The arm goes through the places of a pick and of the sorting; every joint ends within 2° of its target. This shows reach, not picking:
for that, see test 9.

| | |
|---|---|
| Pick zone | 20 x 20 cm, x 22 to 42 cm ahead of the axle, y -5 to 15 cm |
| Two piles beside the robot | 48 cm apart |
| Folded pose (degrees) | pan -102.9, lift -74.1, elbow -72.5, wrist -65.9, roll 5.4, jaw 0 |

**Remember:**
- Gazebo does not stop the arm when it goes through its own robot. These poses were checked apart, with the geometry of the layout study.
  On the real arm, play every new movement slowly first, one hand on the power switch.

## 7. What the two cameras see
The two small images of the film of test 2, and this one:

![Head camera, arm folded, crate full](media/prototype/head_view.jpg)

 The head camera sees the orchard and the crate, but the folded arm and the front of the robot hide a part of the
ground close by: it sees 75 % of the pick zone, from 30 cm ahead of the axle.
It stands on a boom 15 cm ahead of the head: without it, it sees 36 % of the zone. The wrist camera sees the fingers and what is below them.

**Remember:** the head camera finds the apples from afar, the wrist camera does the last look. One cannot replace the other. Before
fixing the head for good, hold the camera at 65 cm, 15 cm ahead of the head, tilted 28° down, and look at the picture. Make the boom stiff (square
aluminium tube or thick printed part): vibrations were not simulated. Longer than 20 cm, the pick zone leaves the image and the arm passes close to it.

## 8. GPS antenna away from the axle
The antenna is on the head, 31 cm behind the axle, so it moves when the robot pivots on the spot. The software corrects this with the
heading: during a pivot, the position stays within 4 cm with a GPS noise of 2 cm. Without the correction, the error could reach twice 31 cm.

**Remember:** if the antenna moves, change `gps_joint` in `applepic.urdf.xacro`; the localization reads it from there.

## 9. Learned pick, from the ground to the crate
![Learned pick with 0, 3, 6 and 9 apples in the crate](media/prototype/learned_pick.webp)

This is the trained policy, not a planned movement, in the training simulator and at real speed. Camera, encoder and motor errors are included.
It starts where the arm has just looked at the apple with its wrist camera. Out of 1024 picks with crates it had never seen, 92 % ended with the apple in the crate and the arm folded.
In Gazebo, where the stored apples move and the whole pick is played (look, pick, look again after a miss): **164 apples out of 180** (91 %), about 13 s each.

| Case (training simulator) | Success |
|---|---|
| All errors | 92 % |
| Same, nine apples already in the crate | 89 % |
| Same as the first, slippery fingers (friction 0.6) | 82 % |

**Remember:**
- Put rubber on the fingers and measure how well they grip a real apple: slippery fingers cost the most here.
- The arm passes about 4 cm from the head and its boom. Do not make them wider, and keep cables on the side away from the arm.
- The robot counts its apples to choose where to let the next one go. If you take one out by hand, reset the count.
- Before it looks, the jaw must be open: closed, it pushes the apple when it comes down.
- Check the wrist camera first: hold an apple at a known place and compare. The arm trusts that single measurement; the pick was trained with up to about 1 cm of error.
- The last three apples have less room, and it is worse nose up. Eight apples per trip is a safer start than ten.
- A missed apple rolls; see how far it goes in your grass.

## Not tested
Long grass, mud, wet ground, bumps higher than 2 cm, holes, foam and wood as they really are, bruised apples, motor power, battery life, vibrations of a camera on a printed head, a real trunk
against the bumper, and picking on a slope.

## Do it again
After `make build`, with ROS sourced:

| Command | What it does |
|---|---|
| `scripts/check_base.sh [slope_deg [downhill_deg]]` | test 3 (and 4 with 30), about 40 s; `BUMP=0.02`: with the boards |
| `scripts/check_crate.py [--pitch 5]` | test 1, about 50 s; + = nose down |
| `scripts/check_arm_tour.sh` | test 2, about 2 min |
| `scripts/check_tipping.py [--slopes 34 39]` | test 5, about 10 s |
| `scripts/check_arm_control.sh` | test 6 |
| `scripts/check_skill_pick.sh [--seed 3]` | test 9 in Gazebo, ten apples, about 3 min |
| `scripts/check_drop_order.py [--pitch -5]` | where the apples settle when let go in the order of the robot |
| `scripts/film_prototype_tests.sh` | all of them, and the images of this page, about 4 min |
