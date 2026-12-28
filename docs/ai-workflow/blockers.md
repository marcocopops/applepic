# Blockers and unexplained issues

## Waiting for the human
- Start of M22 (human gate in `KICKOFF.md`). M19 (wrist camera) is optional and not done. The human accepted the M16 GO on 2026-12-28: 12 V servos and rubber finger pads.

## Unexplained, not being worked on
- **M18 policy weaker with finer physics:** 0.775 success at 960 Hz instead of 0.923 at 480 Hz, all perturbations on. The M17 policy lost
  only 2 points without perturbations. To keep in mind if picks fail in the mission (M22).
- **Silent GUI demo start** (session 14): 1 GUI launch out of 9 had no mission transition for 90 s. Not reproduced in 6 cold
  starts. No milestone covers it since D22.
- **EKF divergence** (session 13): one coarse-GPS run reached 6.8 m and 1.6 rad with 2 filter resets, and still finished 29/29.
  A robot stuck against a trunk is plausible, not proven; the run is gone. Coarse GPS is frozen.
- **`ANCHOR` without a trunk fix** (session 13): 9 arrivals out of 24 in coarse GPS. Frozen.
- **Apples lost in coarse GPS + obstacles** (sessions 16 and audit): 2 to 3 apples per run, cause not analyzed. Frozen.
