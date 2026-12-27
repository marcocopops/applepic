# Progress

Keep this file under 40 lines. Older entries go to the "Done" section of `docs/roadmap.md`.

## State (2026-12-27)
- M10 to M12 done. The robot still has no arm: picking is magic, based on ground truth (D7). Wheels go through apples (D19).
- The GUI demo was not checked. Audit: `docs/ai-workflow/audit.md`. Unexplained issues: `docs/ai-workflow/blockers.md`.

## Last milestone: M12 — Superseded code removed (2026-12-27)
- `apple_picker`, `waypoint_follower`, `build_route`, `approach_points`, their launch files and scripts are gone (D25);
  `git grep` finds none of the names outside `docs/`. Two driving tests kept, rewritten on `plan_path`.
- Docker kept, as the criterion allows: the image builds, `make test USE_DOCKER=1` passes on the final code (171 tests).
  The simulation was not run in the image. Use a separate clone (root-owned files). Image `applepic:jazzy`: 4.94 GB of disk.
- Native `make test`: 171 tests, 0 failures. One e2e run on the default orchard: 29/29, 720.7 s simulated, 184.6 m, 0 given up.
- Seen on this machine (M11): `uv`, `git-lfs` installed, 38 GB of free disk before the Docker image. M14 needs 25 GB.

## Human decisions
- 2026-12-26 (D22): SO-101 arm, grasp skill learned in Isaac Lab 3.0 (Newton, kit-less), ONNX policy behind a ROS 2 action;
  no MoveIt; done means M25. New brief in `KICKOFF.md`, installed on 2026-12-27 (interactive session, docs only).

## Publication
- 2026-11-01: `LICENSE`, `.gitignore`, history scan; a personal email in old `package.xml`/`setup.py` versions was removed by a history rewrite the human approved.
- 2026-11-12 (interactive): docs reorganized (`docs/architecture.md`, `decisions.md`, `roadmap.md`, `media/`, `ai-workflow/`),
  README rewritten with visuals rendered headless (`scripts/record_media.py`, `make_media.py`), CI for build + unit tests.
  gitleaks on the full history: no leak. Measured: 29/29 (719 s, 725 s), hard orchard 29/29 (739 s), coarse GPS 28/29 (889 s).

## Next milestone: M13 — Split `mission.py`
See `docs/ai-workflow/KICKOFF.md`. No installation needed; after M13, create `STOP` (human gate).
M20 needs `docs/ai-workflow/human-actions.md`.
