# Progress

Keep this file under 40 lines. Older entries go to the "Done" section of `docs/roadmap.md`.

## State (2026-12-27)
- M10 done. The robot still has no arm: picking is magic, based on ground truth (D7). Wheels go through apples (D19).
- The GUI demo was not checked. Audit: `docs/ai-workflow/audit.md`. Unexplained issues: `docs/ai-workflow/blockers.md`.

## Last milestone: M10 — Validation series (2026-12-27)
- `scripts/e2e_series.sh <config> <seeds> <runs>` + pure module `applepic_mission/series.py` (D23). `make test`: 168 tests, 0 failures.
- Default orchard, 3 runs, ground truth: 29/29, 29/29, 29/29 (722.3, 722.1, 722.2 s simulated), median 29/29, PASS.
- `check_demo.sh`: PASS after the first unload (10 apples, 235 s simulated, 132 s wall at RTF 2);
  FAIL with a 50 s timeout (4 picked, 0 unloaded).
- Seen on this machine: `uv`, `git-lfs` installed, 38 GB of free disk. The install prerequisites of M14 are met.

## Human decisions
- 2026-12-26 (D22): SO-101 arm, grasp skill learned in Isaac Lab 3.0 (Newton, kit-less), ONNX policy behind a ROS 2 action;
  no MoveIt; done means M25. New brief in `KICKOFF.md`, installed on 2026-12-27 (interactive session, docs only).

## Publication
- 2026-11-01: `LICENSE`, `.gitignore`, history scan; a personal email in old `package.xml`/`setup.py` versions was removed by a history rewrite the human approved.
- 2026-11-12 (interactive): docs reorganized (`docs/architecture.md`, `decisions.md`, `roadmap.md`, `media/`, `ai-workflow/`),
  README rewritten with visuals rendered headless (`scripts/record_media.py`, `make_media.py`), CI for build + unit tests.
  gitleaks on the full history: no leak. Measured: 29/29 (719 s, 725 s), hard orchard 29/29 (739 s), coarse GPS 28/29 (889 s).

## Next milestone: M11 — Orchard config passed to every node
See `docs/ai-workflow/KICKOFF.md`. M11 to M13 need no installation. M20 needs `docs/ai-workflow/human-actions.md`.
