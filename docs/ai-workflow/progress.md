# Progress

Keep this file under 40 lines. Older entries go to the "Done" section of `docs/roadmap.md`.

## State (2026-12-27)
- M10 and M11 done. The robot still has no arm: picking is magic, based on ground truth (D7). Wheels go through apples (D19).
- The GUI demo was not checked. Audit: `docs/ai-workflow/audit.md`. Unexplained issues: `docs/ai-workflow/blockers.md`.

## Last milestone: M11 — Orchard config passed to every node (2026-12-27)
- Launch argument `orchard_config` reaches `mission`, `localizer`, `mission_viz`; `e2e_mission.sh` passes it (D24).
- `orchard_moved.yaml` (each tree at least 1 m from every default tree), one e2e run each, minimum ratio 90 %, ground truth:
  without the fix 14/29 (48 %), 688.1 s simulated, FAIL; with the fix 29/29, 754.3 s simulated, PASS.
- `make test`: 173 tests, 0 failures. `check_demo.sh`: PASS (10 unloaded at 234.5 s simulated).
- Not run: `gps` mode on the moved orchard (the localizer uses the trees only there; its parameter is covered by pytest).
- Seen on this machine: `uv`, `git-lfs` installed, 38 GB of free disk. The install prerequisites of M14 are met.

## Human decisions
- 2026-12-26 (D22): SO-101 arm, grasp skill learned in Isaac Lab 3.0 (Newton, kit-less), ONNX policy behind a ROS 2 action;
  no MoveIt; done means M25. New brief in `KICKOFF.md`, installed on 2026-12-27 (interactive session, docs only).

## Publication
- 2026-11-01: `LICENSE`, `.gitignore`, history scan; a personal email in old `package.xml`/`setup.py` versions was removed by a history rewrite the human approved.
- 2026-11-12 (interactive): docs reorganized (`docs/architecture.md`, `decisions.md`, `roadmap.md`, `media/`, `ai-workflow/`),
  README rewritten with visuals rendered headless (`scripts/record_media.py`, `make_media.py`), CI for build + unit tests.
  gitleaks on the full history: no leak. Measured: 29/29 (719 s, 725 s), hard orchard 29/29 (739 s), coarse GPS 28/29 (889 s).

## Next milestone: M12 — Remove superseded code
See `docs/ai-workflow/KICKOFF.md`. M12 and M13 need no installation; after M13, create `STOP` (human gate).
M20 needs `docs/ai-workflow/human-actions.md`.
