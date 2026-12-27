# Progress

Keep this file under 40 lines. Older entries go to the "Done" section of `docs/roadmap.md`.

## State (2026-12-27)
- M10 to M16 done. The robot still has no arm: picking is magic, based on ground truth (D7). Wheels go through apples (D19).
- The GUI demo was not checked. Audit: `docs/ai-workflow/audit.md`. Unexplained issues: `docs/ai-workflow/blockers.md`.

## Last milestone: M16 — payload and reach (2026-12-27, interactive)
- GO by the criterion: 24 x 24 cm zone, shoulder lift at 49 % of 3.35 N m holding 250 g, 9 cm apple fits. Report `learning/reports/m16_payload_reach.md`.
- Mount chosen by the human: front left corner, 15 cm high (D28); positions in `learning/applepic_learning/mount.py`. The basket moves in M20.
- Conditions: 12 V servos; friction of at least 0.8 (1.0 for 9 cm apples). For M17: elliptic cone at 480 Hz, larger elbow action scale.

## M14 and M15 — learning environment and ONNX export (2026-12-27, interactive)
- `learning/`: Isaac Lab 3.1.0 (D27), NVIDIA's SO-101 vial task unchanged. `check_env.py` passes; torch supports the Blackwell GPU.
- Training: 4096 environments, 800 iterations, 32 min, 1.8 GB of VRAM. Up to 16384 environments fit (6.1 GB), too slow for 90 min.
- Evaluation: `success_rate` 0.996 over 1024 episodes from home (one training seed). Report `learning/reports/m14_environment.md`.
- ONNX: largest action difference 2.1e-6 on 1000 observations, 0.010 ms median on the laptop CPU. Report `learning/reports/m15_onnx.md`.
- For M21: clip the ONNX actions to [-1, 1]. For M17: `Metrics/success_rate` is per step, follow `Episode_Termination/success`.
- `make test`: 179 tests, 0 failures.

## Human decisions
- 2026-12-26 (D22): SO-101 arm, grasp skill learned in Isaac Lab 3.0 (Newton, kit-less), ONNX policy behind a ROS 2 action;
  no MoveIt; done means M25. New brief in `KICKOFF.md`, installed on 2026-12-27 (interactive session, docs only).

## Publication
- 2026-11-01: `LICENSE`, `.gitignore`, history scan; a personal email in old `package.xml`/`setup.py` versions was removed by a history rewrite the human approved.
- 2026-11-12 (interactive): docs reorganized (`docs/architecture.md`, `decisions.md`, `roadmap.md`, `media/`, `ai-workflow/`),
  README rewritten with visuals rendered headless (`scripts/record_media.py`, `make_media.py`), CI for build + unit tests.
  gitleaks on the full history: no leak. Measured: 29/29 (719 s, 725 s), hard orchard 29/29 (739 s), coarse GPS 28/29 (889 s).

## Next milestone: M17 — Apple pick task, state-based
Human gate in `KICKOFF.md`. gz_ros2_control and ros2_controllers, needed from M20, are installed.
