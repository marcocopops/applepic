# Emptying the crate with the gripper

**State (2026-12-31, step 1 of the full mission): held by friction alone, the arm empties the crate, without any change of the robot.** Places wrong by 1 cm, joints by 0.01 rad, soft motors, in Newton. Final code, one run each:

| Twelve full crates of ten apples | Out | Fallen elsewhere | Left | Simulated time per apple |
|---|---|---|---|---|
| The crates of T2 (perfect balls) | **120/120** (106 before) | 0 (13 before) | 0 | 18.9 s |
| Uneven apples of `orchard_red.yaml`, 6 to 9 cm | **115/120** | 1 | 4 | 19.4 s |
| The same apples, other errors, sizes wrong by up to 4 mm | **119/120** | 0 | 1 | 17.9 s |

Criterion: 95 % out, at most 2 fallen: **met**, by one apple only in the second series. A fallen apple is one that left the gripper before it was let go, wherever it landed.

**What was wrong**
- **The way out, not the grip.** Two fingers hold an apple by two points, and it hangs from them. The random path leaned the gripper by 50 to 180 degrees, and the apple swung and rolled out. The gripper now leans by 30 degrees
  at most (40, then 50, if no way is found), on a path made on purpose: up, over the wall, down (`over` in `unload_arm.py`). The places to put apples on the left are gone: the arm only gets there with the gripper upside down.
- **The deeper grasps were never tried.** The planner drew the held apple at its usual place in the gripper, so for a deeper grasp it saw it inside the floor, and refused all of them. "The floor of the crate sets the limit" (step 4
  below) was wrong: there is room for 4 to 12 mm more.
- Smaller faults: the size of the apple rounded to 6, 7.5 or 9 cm; the same missed apple tried again and again; an apple pressed against a board taken for a miss.

**What remains**
- The apples left are mostly small ones (6 cm) against the right wall, at the end of the reach of the arm: no grasp is found.
- About three tries of ten still fail (28 slips and 16 misses for 115 apples out); nearly all these apples fall back into the crate. It costs time.
- The planner depends on the speed of the computer (it searches for a given time): two runs with the same seed differ. Before the last corrections, one crate kept 6 apples in one run and 1 in another.
- **In Gazebo, where the apple is glued to the gripper, the new way out is worse**: 5 of 10 on crate 0, 15 jams (one run, same errors as table C below). Not explained; a glued apple cannot turn when it rubs a wall.
- An apple put down is taken away at once: no pile yet. The places come from the simulator with an error added: no camera yet. Rubber friction 1.0: assumed.

Again: `OUT=<folder> sim_newton/scripts/unload_series.sh [--orchard orchard_red.yaml --seed 1 --size-error 0.004]`. The rest of this page is the report of the night (T2), before these corrections.

# Step 3 of the full mission: a crate emptied for real at the depot (2026-12-31)

**The robot arrives, empties its crate with its own eyes, lays the apples in rows and leaves without driving over them.** Nothing it uses is a true place: position by the simulated RTK GPS, apples by the wrist camera, joints wrong by
0.01 rad, friction only, apples of `orchard_red.yaml`. The only help: it is told that ten apples are in the crate. Realistic world, real speed (its computing counts in the time), ground uneven by about 1 cm.

| Three crates of ten, one after the other | On the marked area | Left in the crate | Lost on the way | Under a wheel | Time per crate |
|---|---|---|---|---|---|
| Seed 0, final code | **30/30** | 0 | 0 | 0 | 352, 360, 320 s |
| Seed 1, final code | **30/30** | 0 | 1 (it rolled on the area) | 0, but the lost one touched the front of a wheel | 341, 315, 370 s |
| Seed 0, before the last correction | 29/30 | 1 | 0 | 0 | 301, 397, 309 s |
| Seed 1, before the last correction | 26/30 | 4 | 0 | 0 | 370, 402, 393 s |

Criterion: 28 of 30, none under a wheel: **met**, one run per seed. The check first called seed 1 a failure: it took the wheel for a full rectangle on the ground. The apple lay 13 cm ahead of the axle, against the tread, and the robot
only backed off. The check now tells the two apart; seed 1 was judged again from the recorded places, not played again.

- **The last correction:** an apple that lies against the right wall touches it by 1 to 2 mm in the model, and the planner refused every grasp for that contact. Four of the six crates of the first series kept one. 4 mm of
  contact are now allowed on the way up. Also the reason of most apples left in step 1: the same twelve
  crates of uneven apples, again with that correction and without camera, give **119 of 120, none fallen** (115 of 120 and 1 before; one run each).
- **Tries:** 59 of 70 bring an apple out (7 slips, 3 jams, 1 miss). About 32 s per apple: 11.5 s to look and compute, 20 s to move. Two worlds ran at once, so the computing is slower than alone.
- **Where the time could be won:** faster movements with an apple (0.8 rad/s now), planning while the arm comes back, two pictures instead of three.
- **What stays weak:** an apple that slips just above the front wall falls from 28 cm and rolls; nothing looks for it afterwards. The rows are 1 to 6 cm off their places (GPS 1 to 5 cm off, robot up to 4 cm beside its line). Three stops
  instead of two when a place is out of reach.
- **Pictures: three are as good as four** (30 of 30 against 29 of 30 within 1 cm with five apples, tuning set), two are enough for five apples or fewer. Starting from the apples of the last look is worse (21 of 30): not kept.

Again: `scripts/check_depot.py --seed 0 --film`, `--seed 1 --first 1`. Code: `unload_skill.py`, `unload_server.py`, `depot.py`.

# Step 2 of the full mission: see the apples (2026-12-31)

**The robot finds the apples of its crate with the wrist camera, well enough for the arm.** Four pictures from the poses of T2 (`crate_look.json`), rendered with OVRTX; apples of `orchard_red.yaml`; the robot turned another
way for each crate, so other shadows; apples already taken out lie on the ground in view. Method in D48 and `src/applepic_skills/applepic_skills/crate_view.py`. No learning.

Pictures never used for the tuning: the twelve crates of T2, each one full, then with 5 apples, 2 and none. Visible: at least half of the apple seen in one picture (193 of 204).

| Condition | Visible apples within 1 cm | Of all 204 | Ghosts | Empty crates seen as empty |
|---|---|---|---|---|
| Exact joints | 187/193 (96.9 %) | 198 | 0 | 12/12 |
| **Joints wrong by 0.01 rad, as in T2** | **184/193 (95.3 %)** | 194 | 0 | **12/12** |
| The same, the robot trusts its encoders | 163/193 (84.5 %) | 173 | 2 | 12/12 |
| Joints wrong, and a worse camera (blur, noise, exposure 20 % off) | 180/193 (93.3 %) | 189 | 66 | **7/12** |

Criterion: 90 % within 1 cm, and an empty crate seen as empty: **met**. Full crates alone: 108/115 (93.9 %). Median error 3.4 mm in a full crate, 9 of 10 under 8.1 mm. Right number of apples in 47 cases of 48.

**What remains**
- **The colours belong to this wood and this light.** With an exposure wrong by 20 %, sunlit wood is taken for the yellow stripes of an apple. To solve before the real robot (a crate of another colour, blue for example, is the simplest).
- Small apples packed in the right corner: two may be taken for one large (once in 48, crate 7). The number of apples stored would show it; it is not used yet.
- About 11 s of computing for a full crate, 2.5 s for an empty one (one process). Looking again after each apple needs a start from what is already known.
- The four poses were chosen in T2 on the fillings of these same twelve crates (not on these apples or pictures).
- Not simulated: camera badly fixed on the gripper, lens distortion, dirt and leaves in the crate, half-green apples.

Again: `sim_newton/scripts/crate_scenes.py --set tuning|test` (GPU), `scripts/eval_crate_view.py sim_newton/out/crates_test --joints 0.01 [--spoil 0.2 | --trust]` (under 1 min), `scripts/crate_view_board.py`.

# Report of T2 (night of 2026-12-30)

**Verdict: not settled for the largest apples; nothing measured asks for another robot so far.** T2 stopped at its time limit (2 h 30) before the whole action was tried.
Held by friction alone, with every apple believed 1 cm from its place, the arm of D35 takes 106 apples of 120 out of twelve full crates (88 %): 51 of 52 of 6 cm, 12 of 13 of 7.5 cm, **43 of 55 of 9 cm**.
13 slip out of the gripper and fall outside the crate, 8 of them within 10 cm of the place where they were to be put down. One stays inside.
Criterion of T2: at least 95 % out (**not met**), none falling elsewhere (**not met**). With the apple attached to the gripper (Gazebo): 119 of 120, 1 fallen.

| Step | State |
|---|---|
| 1. With errors | done: 119 of 120 in Gazebo, apple attached |
| 2. With its eyes | poses found and checked on pictures: four of them see 97 % of the apples at least half. **How well an apple is measured there is not known** |
| 3. The whole action, no true position, with a pile | **not done** |
| 4. Without glue | done with the planned grasp: 106 of 120. No training was tried |

What is weak is the way the planned movement holds a 9 cm apple, not the reach of the arm. `/pick`, which is learned, holds the apples of D40 (6 to 9 cm) by friction: 60 of 60 on the ground (T3b). Next to try, in this order:
hold the gripper pointing down on the way, a grasp learned inside the crate, and only then variants of the robot (none was measured).

## Step 1: with errors (2026-12-31)
The twelve full crates of D35 (ten apples: 9 cm, 6 cm, mixed) in Gazebo, with the real contacts of the fingers against apples and boards. Before each try the planner
gets a new, wrong picture of the crate: every apple is moved by the error, in a random direction. A miss is tried again.

The behaviour of the arm was corrected three times along the way, so there are three tables. Same crates each time.

**A. Blind arm** (does not notice that it is blocked; gives up after 12 failures, or 3 looks without a grasp)

| Condition | Crates | Apples out | Fallen elsewhere | Left |
|---|---|---|---|---|
| No error | 12 | 110/120 | 0 | 10 |
| Place 0.5 cm off | 6 | 60/60 | 0 | 0 |
| Place 1 cm off | 12 | 108/120 | 0 | 12 |
| Place 1.5 cm off | 12 | 114/120 | 2 | 4 |
| Joints 0.01 rad off, arm bending, nothing corrected | 6 | 60/60 | 0 | 0 |
| All: place 1 cm, joints, bending corrected for the empty arm | 12 | 109/120 | 1 | 10 |

Three crates stopped at 0, 1 and 2 apples: after a jam the arm closed its jaw again inside the crate and stayed stuck.

**B. The arm notices that it is blocked** (a joint 0.15 rad from its target for 0.2 s), opens and goes back; believed places inside a board are moved out of it

| Condition | Crates | Apples out | Fallen elsewhere | Left | Tries that bring an apple out | Simulated time per apple |
|---|---|---|---|---|---|---|
| No error | 12 | 118/120 | 1 | 1 | 67 % | 18.7 s |
| Place 1.5 cm off | 12 | 114/120 | 3 | 3 | 59 % | 19.8 s |
| All | 12 | 119/120 | 0 | 1 | 60 % | 20.1 s |

The apples left are due to the limit of 12 failures per crate. Three falls of four are in the only crate where an apple lies on top of the others.

**C. Final** (an apple on top of others goes first; a blocked arm brings the apple back over the crate before it opens; gives up after 8 failures in a row)

| Condition | Crates | Apples out | Fallen elsewhere | Left | Tries that bring an apple out | Simulated time per apple |
|---|---|---|---|---|---|---|
| All | 12 | **119/120** | 1 | 0 | 64 % | 19.4 s |

Only this condition was run on the final version. The time counts every try, missed ones included, not the planning (about 2 s per look on this laptop, 4 processes).
"Bending": motors as soft as in the training (stiffness of the asset, 0.85 to 1.15 times). Joint error: ±0.01 rad on each joint, for a whole crate.

**What it means**
- An error of 1 cm costs little: apples roll aside in front of a finger, and the arm tries again. Retrying does the work, not precision. At 1.5 cm more tries fail (41 % against 33 %).
- A third of the tries fail **even with exact places**: the jaw closes without holding (23 %), or the arm jams while it lifts the apple out (10 %).
- **The arm is low for this crate.** With the gripper upright it lifts an apple by about 5 cm, rarely by 7, too little to clear the front wall (7 cm). The gripper has to lean on
  the way out, close to the walls: that is where it jams. Walls must not get higher. An arm mounted higher, or a lower wall in front, are the first variants to measure if step 3 fails.
- **Apples that fall** (7 over all the runs of tables B, C and a retest of the six worst crates, 540 apples): 5 of them just after a jam on the way out, when the arm lets go near the wall. To solve in step 3.
- The robot has to notice a blocked joint (position error, or servo load). Without that, a whole crate can be lost. Same need on the real robot.

**About the older numbers**
- `check_crate.py` (120 of 120, again this night) removes the apples without moving the arm: it proves that the gripper has room, not that the movement works.
- `check_arm_tour.sh`, which plays the movement with true places, moved 3 apples of 4 this night: FAIL. It uses the first grasp that fits. The new planner (`learning/scripts/unload_arm.py`) compares
  many and keeps the one with the most room around the fingers, 7 mm if possible.

## Step 2: what the wrist camera sees (2026-12-31)
`learning/scripts/unload_views.py`: computed from the geometry (picture, fingers, boards, other apples in front), for the 120 apples of the twelve crates. The poses are the same for all crates, reached from the folded
pose by a straight line, 1 cm away from everything.

| Poses | Apples seen at least half | At least a quarter | Worst crate (half) |
|---|---|---|---|
| Folded | 0 % | | |
| 1 | 63 % | 69 % | 40 % |
| 2 | 78 % | 91 % | 60 % |
| 3 | 92 % | 98 % | 80 % |
| 4 | 97 % | 100 % | 80 % |

- Checked with rendered pictures of crates 0 and 2 (`check_unload.py --look`): the four views show the apples where the computation puts them. **From the folded pose the camera sees no apple at all**: an earlier note
  of this night said the opposite, and was wrong. The head camera sees almost nothing of the crate.
- So the robot has to stop at two to four poses for a full crate. Time per round: not measured.
- **Not measured: the error on the place.** The look used by `/pick` finds one apple on the ground. In the crate the apples touch, their red outlines join, and half-green ones are missed: it needs a detector that
  separates them (M24). Step 1 says what is enough: 1 cm.

## Step 4: without glue (2026-12-31)
`sim_newton/scripts/check_unload.py`: same crates, same planner, all the errors of step 1, in Newton. Friction 1.0 between pads and apples; motors as soft as in the training, so the arm really bends.
Perfect balls, as in step 1. An apple put down outside is taken away.

| Condition | Crates | Out | Fallen | Left | Tries that bring an apple out | Simulated time per apple |
|---|---|---|---|---|---|---|
| Final | 12 | **106/120** | 13 | 1 | 106 of 162 | 20.4 s |
| of which the four crates of 9 cm apples only | 4 | 31/40 | 8 | 1 | | |
| Same four crates, other errors (`--seed 1`) | 4 | 34/40 | 6 | 0 | 34 of 65 | 25.8 s |
| Grippier pads (1.3), crates of 9 cm only | 4 | 29/40 | 11 | 0 | 29 of 61 | 28.9 s |

- **Why 9 cm apples slip:** the apple has to sit deep between the fingers. Tries with 9 cm apples in the final series, by distance from the gripper frame to the centre of the apple: 27 of 33 succeed under 106 mm,
  15 of 22 from 106 to 113 mm, **1 of 13 from 114 mm on**. Nearer the fingertips, the wide open jaw pushes a big apple out. The floor of the crate sets the limit: more than 8 mm lower, the fingertips touch it.
- Better rubber does not solve it: 29 of 40 against 31 and 34, no gain on this number of tries.
- **Two corrections were needed, and the real robot needs them too.** The friction of the servos stops the arm up to 0.03 rad too early, fingers too high: the robot now corrects slowly what its encoders show.
  The jaw squeezes with a constant torque (2.4 of the 2.94 N m of the servo), otherwise the grip loosens as soon as the apple moves. Before that, on the first apples of crate 0, 7 tries of 10 slipped.
- Many apples slip at the end of the way: the planned path is free to turn the gripper up or sideways with the apple in it. Seen on the film; keeping the gripper down was not tried.
- Only 3 jams in this world against 25 in Gazebo, with the same errors. Probable reason, not proven: an apple that can turn between the fingers passes the wall more easily.

## Limits
- Step 1: in Gazebo the apple is attached to the gripper as soon as both fingers touch it (`apple_holder`).
- An apple attached this way cannot turn or slip when it meets a wall: part of the jams may come from that.
- The apples are perfect balls here, not those of D40. Their size is known exactly; only their place is wrong.
- The foam gives way entirely under a finger (it only holds the apples); the boards behind it are hard.
- An apple put down outside is taken away: no pile is built yet.
- One filling per crate, one draw of the errors. The errors are drawn again at each look; a camera is often wrong the same way twice.

## Reproduce
`scripts/unload_series.sh --error 0.01 --joints 0.01 --sag model` (twelve crates, 4 at once, about 6 min, no GPU). `scripts/check_unload.sh --crates 0,1 ...` for a few.
`FILM=folder` records it.
Without glue: `OUT=<folder> sim_newton/scripts/unload_series.sh` (twelve crates, 6 at once, about 5 min, no GPU). Views: `learning/scripts/unload_views.py` (1 min). Raw results: `logs/night/results/t2/`.
