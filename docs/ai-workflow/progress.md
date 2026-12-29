# Progress

Keep this file under 40 lines. Older entries go to the "Done" section of `docs/roadmap.md`.

## State (2026-12-28)
- M10 to M18 and M20 to M22 done, M19 (optional) skipped. The arm picks during the mission, from the camera estimate (D33).
- GUI demo: opened and picked 4 apples on the human's screen, then the human reported a crash (`blockers.md`). Audit: `docs/ai-workflow/audit.md`. Unexplained issues: `docs/ai-workflow/blockers.md`.

## Last milestone: M22 — arm in the mission (2026-12-28, interactive)
- Series of 3 runs, default orchard: 29/29 each, 987 to 992 s simulated, no pick missed. Seeds 7 and 123: 31/31 and 32/32 (one run each).
- Not tested with the arm: coarse GPS, hard orchard, obstacles, moved trees.

## M21 — policy as the action `/pick` (2026-12-28)
- 10/10 twice, 28/30 with positions up to 2 cm wrong. Keep the `ode` contact detector (D32). `make python-deps` once.

## M18 — robust pick (2026-12-28, interactive)
- 0.924 success with all perturbations, 0.995 without. Report `learning/reports/m18_robust_pick.md`, decision D30.
- Policy: `learning/policies/pick_apple_robust.onnx` (run `m18a`, continued from `m17b`; checkpoints not in git).
- Reservation: 0.775 at 960 Hz physics, unexplained (`blockers.md`). 0.76 at friction 0.6.
- Always check a trained policy with `scripts/m17_check.py` (`--robust`, `--substeps 8`). Ask the human before using the GPU.

## M16 — payload and reach (2026-12-27, interactive)
- GO by the criterion: 24 x 24 cm zone, shoulder lift at 49 % of 3.35 N m holding 250 g, 9 cm apple fits. Report `learning/reports/m16_payload_reach.md`.
- Mount chosen by the human: front left corner, 15 cm high (D28); positions in `learning/applepic_learning/mount.py`. The basket moved in M20. 12 V servos; pad friction of at least 0.8.

## Human decisions
- 2026-12-28: M16 GO accepted, with 12 V servos and rubber finger pads.
- 2026-12-26 (D22): SO-101 arm, grasp skill learned in Isaac Lab 3.0 (Newton, kit-less), ONNX policy behind a ROS 2 action;
  no MoveIt; done means M25. New brief in `KICKOFF.md`, installed on 2026-12-27 (interactive session, docs only).

## Publication
- 2026-11-01: `LICENSE`, `.gitignore`, history scan; a personal email in old `package.xml`/`setup.py` versions was removed by a history rewrite the human approved.
- 2026-11-12 (interactive): docs reorganized (`docs/architecture.md`, `decisions.md`, `roadmap.md`, `media/`, `ai-workflow/`),
  README rewritten with visuals rendered headless (`scripts/record_media.py`, `make_media.py`), CI for build + unit tests.
  gitleaks on the full history: no leak. Measured: 29/29 (719 s, 725 s), hard orchard 29/29 (739 s), coarse GPS 28/29 (889 s).
- 2026-12-29 (interactive): README rewritten around the arm, all visuals remade (commands in `CLAUDE.md`), learning curve measured on every
  checkpoint (`learning/reports/learning_curve.json`), CI fixed for the new packages, local paths removed from the ONNX file (same outputs).

## Next milestone: M23 — auto-labelled dataset and trap scenes
Human gate in `KICKOFF.md`.
