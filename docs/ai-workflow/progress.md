# Progress

Keep this file under 40 lines. Older entries go to the "Done" section of `docs/roadmap.md`.

## State (2026-12-28)
- M10 to M18, M20 and M21 done, M19 (optional) skipped. `/pick` works next to the mission, which still uses magic picking, based on ground truth (D7). Wheels go through apples (D19).
- The GUI demo was not checked. Audit: `docs/ai-workflow/audit.md`. Unexplained issues: `docs/ai-workflow/blockers.md`.

## Last milestone: M21 — policy as the action `/pick` (2026-12-28, interactive)
- `scripts/check_skill_pick.sh`: 10/10 twice; 28/30 with positions up to 2 cm wrong. Sim-to-sim differences: D32.
- The fingers now have one collider per part (boxes where they touch the apple); `/joint_states` is at 125 Hz.
  Regression: e2e 29/29, 748 s (one run); arm targets within 0.14°.
- For M22: a missed apple rolls away and `/pick` waits for its 30 s timeout: look again and retry sooner. Keep the `ode` contact detector (D32). Give `/pick` a position within 2 cm. `skills.launch.py` must join the mission launch; `make python-deps` once.

## M20 — arm on the Gazebo robot (2026-12-28)
- Same link poses as Isaac Lab within 2 mm (`test_so101.py`); folded arm out of the camera footprint. Decision D31.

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

## Next milestone: M22 — arm in the mission
Human gate in `KICKOFF.md`.
