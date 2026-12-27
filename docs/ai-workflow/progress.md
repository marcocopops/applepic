# Progress

Keep this file under 40 lines. Older entries go to the "Done" section of `docs/roadmap.md`.

## State (2026-12-27)
- M10 to M13 done. The robot still has no arm: picking is magic, based on ground truth (D7). Wheels go through apples (D19).
- The GUI demo was not checked. Audit: `docs/ai-workflow/audit.md`. Unexplained issues: `docs/ai-workflow/blockers.md`.

## Last milestone: M13 — `mission.py` split (2026-12-27)
- `mission.py`: 667 to 399 lines. New pure modules: `search_views.py`, `bumps.py`, `anchor.py`, `motion.py` (D26). `test_mission.py` not changed.
- Old and new `Mission` compared on 60 random kinematic missions (276,702 steps): identical commands, transitions and stats. The "view not
  reached in time" branch did not occur there; its unit test covers it. Script in `artifacts/m13/` (not committed).
- `make test`: 179 tests, 0 failures. Series of 3 runs, default orchard: 29/29 each, 725.4 / 724.8 / 734.5 s simulated, median 725.4 s.
- Not re-run after the split: GPS localization (ANCHOR state) and the obstacle orchard in Gazebo; covered by the comparison and unit tests.
- Seen on this machine: `uv`, `git-lfs` installed, 33 GB of free disk after the Docker image. M14 needs 25 GB.

## Human decisions
- 2026-12-26 (D22): SO-101 arm, grasp skill learned in Isaac Lab 3.0 (Newton, kit-less), ONNX policy behind a ROS 2 action;
  no MoveIt; done means M25. New brief in `KICKOFF.md`, installed on 2026-12-27 (interactive session, docs only).

## Publication
- 2026-11-01: `LICENSE`, `.gitignore`, history scan; a personal email in old `package.xml`/`setup.py` versions was removed by a history rewrite the human approved.
- 2026-11-12 (interactive): docs reorganized (`docs/architecture.md`, `decisions.md`, `roadmap.md`, `media/`, `ai-workflow/`),
  README rewritten with visuals rendered headless (`scripts/record_media.py`, `make_media.py`), CI for build + unit tests.
  gitleaks on the full history: no leak. Measured: 29/29 (719 s, 725 s), hard orchard 29/29 (739 s), coarse GPS 28/29 (889 s).

## Next milestone: M14 — Learning environment (interactive)
Human gate in `docs/ai-workflow/KICKOFF.md`: autonomous sessions stop after M13, `STOP` is in place.
M20 needs `docs/ai-workflow/human-actions.md`.
