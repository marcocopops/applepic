# Blockers and unexplained issues

## Waiting for the human
- Start of M23 (human gate in `KICKOFF.md`). M19 (wrist camera) is optional and not done. The human accepted the M16 GO on 2026-12-28: 12 V servos and rubber finger pads.

## Unexplained, not being worked on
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
