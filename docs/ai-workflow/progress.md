# Progress

Keep this file under 40 lines. Older entries go to the "Done" section of `docs/roadmap.md`.

## Full mission (`FULL_MISSION.md`, branch `full-mission`): steps 1 to 4 done and accepted by the human, step 5 waits for the human
- Step 1 (2026-12-31, D47): gripper upright with an apple in it, deeper grasps. Newton: 120/120 (T2 crates), 115/120 and 119/120 (`orchard_red.yaml`), 1 fallen in all. Robot unchanged.
- Step 2 (2026-12-31, D48): `crate_view.py`, spheres fitted to four wrist pictures, no learning. New pictures: 184 of 193 visible apples within 1 cm with joints wrong by 0.01 rad, 12 empty crates of 12. Weak with another exposure.
- Step 3 (2026-12-31, D49): action `/unload` and `depot.py`. Three crates one after the other, RTK GPS, two seeds: 30/30 and 30/30 on the area, 5 to 6 min per crate. One apple lost over the wall, against a wheel. `/pick` still 10/10.
- Step 4 (2026-12-31, D50): `unload:=arm`, no true position used. Six trees, RTK GPS, one run each: **28/29** (seed 42, 2048 s) and **30/31** (seed 7, 2252 s) on the area, nothing lost at the depot. One tree before: 4/4.
- Results: `artifacts/full_mission/step1/` to `step4/` (`seed42/`, `seed7/`: metrics, `commit.txt`, `world/poses.f32` to film again; `step4_mission.mp4`).
- Step 5 (2026-12-31, D51): README with the realistic world, `docs/media/` 9.8 MB (20 before), CI steps replayed in a clean clone in Docker: 270 tests, 0 failures. Preview: `artifacts/readme/README_preview.html`.
- **Next: the answer of the human to stop 5**, then the squashed commit on `main` (not pushed). To decide: the 21 commits of `main` not pushed yet hold 42 MB of old images.

## State (2026-12-31, morning: the night is over)
- **Night run** on the branch `night-2026-12-30` (not merged, not pushed): report `logs/night/report/index.html`, for the human, with five decisions to take. To change it: `sections/*.html`, then `python3 logs/night/tools/build_report.py`.
  Raw results `logs/night/results/<task>/`. **T1 and T3 done, T4 not needed, T2 stopped at its 2 h 30 with its verdict open (D45).**
- **Last series, final code** (Gazebo, `orchard_real.yaml`, RTK GPS, seeds 42, 7, 123, two runs each): 27, 26 of 29; 31, 29 of 31; 25, 25 of 32. Median 91 %, **minimum 78 %: FAIL** (80 % asked of every run).
  All 21 apples left are half green (25 of 46 unloaded, 138 of 138 for the others); the robot had stopped in front of 16 of them and took them for gone (D46, `logs/night/results/final/left_visits.py`).
- M10 to M18 and M20 to M22 done, M19 (optional) skipped. The arm picks during the mission, from the camera estimate (D33).
- **Robot of D34 and D35 merged into `main`** (2026-12-30, asked by the human, not pushed): `/pick`, the mission and the demo work with it (R3, R4).
- GUI demo: opened and picked 4 apples on the human's screen, then the human reported a crash (`blockers.md`). Audit: `docs/ai-workflow/audit.md`. Unexplained issues: `docs/ai-workflow/blockers.md`.

## T3d — time lost on apples that are not there (2026-12-31, night, 05:46 to 07:20, D46)
- T4 needs no training: no loss over 5 points on the picks (Gazebo 56/60 with the corrections, Newton 60/60). So T3 went on.
- **The missions of T3c played again, same code: 10/29 (caught on a trunk) and 20/31 (ghosts).** One good run proves little here.
- Corrected: pitch and roll of the IMU in the detector (23 cm to 7 cm of error at 3 m); room checked again once the robot has turned; a robot held by a trunk notices it (free in 8 s).
- After, one run each: 22/29 in 954 s, 28/31 in 1095 s, RTK GPS seed 123 27/32 in 1198 s. Gazebo, RTK GPS, seed 123: **25/32, under 80 %**. All apples left but one are half green.
- `LOOKS=2` (off by default): seed 42 26/29 in 1278 s, one run. **Next: three runs of each on other seeds, then decide its default.**
- Tools in `logs/night/results/t3d/`: `run.sh` (mission + recording), `lost.py` (time lost), `left.py` (apples left), `draws.py` (tracker replayed), `trap.sh` (caught on a trunk, 1 min, no GPU).

## T2 — stopped at its 2 h 30, verdict open (D41, D45, `learning/reports/unload.md`)
- Without glue 106/120 out; 9 cm apples slip near the fingertips. Four wrist poses see 97 % of the apples; the folded pose sees none. Next: gripper kept down, a grasp learned in the crate, then variants.
- Not done: step 3 (ROS action, pile), detector for touching apples, variants of the robot.

## T1 (`orchard_real.yaml`), R3, R4 (`/pick` and the mission on the new robot), 2026-12-30: D37, D38, D40, `docs/roadmap.md`
## Human decisions
- 2026-12-26 (D22): SO-101 arm, grasp skill learned in Isaac Lab 3.0 (Newton, kit-less), ONNX policy behind a ROS 2 action;
  no MoveIt; done means M25. New brief in `KICKOFF.md`, installed on 2026-12-27 (interactive session, docs only).
## Next
The human reads the report and decides (apple varieties, OVRTX license, largest apple, T2, `LOOKS=2`). Then: half-green apples (wrist camera at the first look, `blockers.md`; learned detector M23, M24),
`LOOKS=2` against 1 on several seeds in the realistic world, T2 (grasp in the crate).
