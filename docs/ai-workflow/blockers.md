# Blockers and unexplained issues

## Waiting for the human
- Start of M23 (human gate in `KICKOFF.md`). M19 (wrist camera) is optional and not done. The human accepted the M16 GO on 2026-12-28: 12 V servos and rubber finger pads.

## Unexplained, not being worked on
- **Arm that jams before it is folded** (T3b, 2026-12-31): 3 picks of about 250 in the realistic world, 2 of them with slippery pads; it stops 0.1 to 0.2 rad from the folded pose, the apple in the crate.
  The pick now ends (`arm not folded in time`); what holds the arm was not looked for. The first of the three was not recorded: same cause probable.
- **Half-green apples not seen by the head camera** (T3b, T3c): 0 of 14 pictures in the realistic world; every apple left by the missions there is one (10 of 23 left, 0 of the 69 others). Known cause (the mask knows only red), for M24.
  Last series in Gazebo (2026-12-31): 21 of 46 left, and 0 of the 138 others. In front of 16 of the 21, the robot had stopped, then took the apple for gone because the head camera no longer saw enough of it. To try before M24: let the
  wrist camera look the first time an apple vanishes, and count the time lost on places that are really empty.
- **An apple in plain sight found once in 229 pictures** (T3d, 2026-12-31): red, 1.45 m from the trunk of tree 2, seed 42, ground looked at from 16 places. Hidden by grass is likely, the pictures were not kept. Picked in the mission of T3c.
  Left again in step 4 (2026-12-31, `orchard_red.yaml`): it is one of the apples with a tall tuft beside it.
- **Apple close to a trunk, seen but never approached** (step 4, 2026-12-31): seed 7, tree 3, 0.6 m from the trunk, seen 39 times, no approach judged safe. The robot does not look for another place to come from.
- **Trunks not seen in the realistic world** (T3c, 2026-12-31): 0 of 30; the HSV trunk detector does not know bark, and takes brown soil for trunks. Coarse GPS relies on it, so it cannot work there, nor
  probably on the real robot. RTK does not need it. Not worked on (coarse GPS is frozen); a learned detector (M24) could also learn trunks.
- **Same pick, two outcomes** (R4): about 1 pick in 13 fails with the apple at the same place as the successful ones; the fingers close without holding it. Cause not found.
- **`apple_holder` that never holds** (R3): 2 starts of the simulation out of 12, not seen since it waits for the Gazebo topics. Cause probable (lost gz subscription), not proven.
- **GUI demo crash reported by the human** (M22, 2026-12-28): after about 2 min 30 s at normal speed, while another simulation was running. The logs show no
  error, the mission was still going 20 s before the window was closed. A frozen display is possible, not proven. What to look at next time: `ps` state of
  the `gz sim` GUI process, and whether `/clock` still advances.
- **M18 policy weaker with finer physics:** 0.775 success at 960 Hz instead of 0.923 at 480 Hz, all perturbations on. The M17 policy lost
  only 2 points without perturbations. To keep in mind if picks fail in the mission (M22).
- **Silent GUI demo start** (session 14): 1 GUI launch out of 9 had no mission transition for 90 s. Probably the lost `/clock`
  found and fixed in M22 (D33): same symptom, but not checked with the GUI.
- **EKF divergence** (session 13): one coarse-GPS run reached 6.8 m and 1.6 rad with 2 filter resets, and still finished 29/29.
  A robot stuck against a trunk is plausible, not proven; the run is gone. Coarse GPS is frozen.
- **`ANCHOR` without a trunk fix** (session 13): 9 arrivals out of 24 in coarse GPS. Frozen.
- **Apples lost in coarse GPS + obstacles** (sessions 16 and audit): 2 to 3 apples per run, cause not analyzed. Frozen.
