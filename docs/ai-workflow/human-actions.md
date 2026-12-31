# Human actions

## Before a training
Plug the laptop in and use the `performance` profile (`powerprofilesctl set performance`). The GPU limit is then 55 W (42 W on battery).
After a kernel update, check `nvidia-smi`; if it fails, see `learning/README.md`.

## Before buying the arm (M16)
- Take the **12 V** servos: the 7.4 V version is too weak at the shoulder with a 250 g apple.
- Plan rubber pads on both fingers and measure their friction on a real apple: at least 0.8, 1.0 for 9 cm apples. Tilt a board covered
  with the pad until the apple, kept from rolling, slides: friction = tan(angle), so 39° for 0.8 and 45° for 1.0.

## Before building the base (D34)
Read `docs/prototype-tests.md` first: what was tried in simulation, with images, and the mistakes to avoid.
- Weigh the parts and put the real masses in `balance` (`learning/applepic_learning/layout.py`): the tipping angles rest on estimates.
- Measure a few of your apples: the crate is made for 9 cm and 250 g at most.
- Before cutting wood, try the crate in cardboard (D35): floor 5° down, 7 cm wall in front, 1 cm of soft foam. Do your apples roll to the front, do they
  bruise, and does the open gripper fit between them and the walls?
- Choose gear motors of 37 mm diameter or less, otherwise they do not fit under the crate.

- The IMU must also give the pitch and the roll (accelerometer + gyro), fixed to the chassis, within about 0.5 degree. To zero it: read both angles, turn the robot by 180 degrees on the spot,
  read again; half the sum of the two readings is the error of the IMU (D46).

## Publishing
The repository is public on GitHub. Autonomous sessions never push: push yourself, or ask for it in an interactive session.

## After M22
Run `make demo` with nothing else running and check it goes to the end: on 2026-12-28 it worked for about 2 min 30 s, then crashed (`blockers.md`).
