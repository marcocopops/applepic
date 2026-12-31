# Full mission, crate emptied by the arm, then publication

Brief of the human, 2026-12-31. It comes before the milestones of `KICKOFF.md` (M23 to M25 wait); the rules of `KICKOFF.md` and `CLAUDE.md` still apply.

## Goal
1. **One complete mission in the realistic world** (Newton + OVRTX): around the six trees, every apple picked, and at the depot **the arm empties the crate itself, with its cameras**.
2. Then a beautiful README with images of that world, one clean commit on `main`, and the human pushes.

## Not now
- Half-green apples (color is not a priority), grass that resists, repeated series, coarse GPS, M23 to M25. They go to "Next" in `docs/roadmap.md`.
- No polishing beyond the criterion of a step. The project is made more robust after the publication.

## How we work
- The human is **present**: this is an interactive session, not the night loop. **One step per session.** At the start: read this file, `docs/ai-workflow/progress.md`, `learning/reports/unload.md`,
  `sim_newton/README.md` and the last commits, say in two sentences which step comes next, then start.
- Branch `full-mission`. Small commits, never push.
- **Each step ends with a stop.** Show in French, in simple words: a short film or a board of images (check it yourself first, give the full path and open it with `xdg-open`), the numbers with their number of tries, what does not
  work, and one clear question. Wait for the answer. Write it under "Answers of the human" below, commit, update `progress.md`, and ask the human to type `/clear`.
- **Time limit reached:** stop too, show what is known, propose two or three options with their cost. Do not go on alone.
- The human alone decides: a change of the robot, a lower criterion, a training of more than 45 min, the shape of the depot.
- Everything is judged in Newton, where only friction holds an apple. Gazebo, with its glue, is for quick debugging.
- Films: the same view each time, so that steps can be compared. `VLC` and browsers must play them (H.264).

## Orchard of this goal
New config `src/applepic_gazebo/config/orchard_red.yaml`: `orchard_real.yaml` with ripe, dark and striped apples only. Shapes, sizes (6 to 9 cm), blemishes, stalks and grass stay. The README says that the apples are red.

## Step 1. Hold the apple while emptying the crate (limit: 2 h 30)
The biggest risk, so it goes first. Today: 106 apples of 120 out by friction, 43 of 55 for those of 9 cm (D45). `/pick` holds the same sizes 60 times of 60 on the ground.
1. With the current planner: keep the gripper pointing down on the way, never lift an apple that sits too close to the fingertips (over about 106 mm: put it back, take it again deeper or from another side), slow down near the wall.
2. If that is not enough: a grasp learned inside the crate, by adapting the training task of `/pick`. 400 + 400 iterations, about 40 min, one training. Say it to the human before starting it.
- *Criterion:* the twelve crates of T2 with all their errors, then twelve crates of apples of `orchard_red.yaml`: **at least 95 % out, at most 2 of 120 fallen anywhere else than on the heap.**
- *Stop 1:* film of a whole crate. Question: does the robot stay as it is? If the criterion is missed, measure before the stop, in the layout study only, a lower front wall and an arm mounted higher, and also describe a
  front flap that lets the apples roll out (the floor already slopes): simpler, but the arm could not sort apples on the way out, which the human wants later.

## Step 2. See the apples in the crate (limit: 2 h)
- Pictures of the wrist camera from the poses of T2 (four poses see 97 % of the apples), rendered with OVRTX, for the twelve crates and for crates half empty. The apples touch: red outlines join.
- What the robot may use: the shape of its crate, its joint angles, how many apples it stored, and the place and size measured when it picked and released each one. Never the true places.
- Try first without learning: circles or spheres fitted to the outlines, inside the known crate. A learned detector only if the human agrees.
- *Criterion:* on pictures not used for the tuning, 90 % of the visible apples found within 1 cm (enough according to T2), and an empty crate seen as empty.
- *Stop 2:* board of pictures with what the robot believes drawn on them. Question: go on with this precision?

## Step 3. Empty a crate for real at the depot (limit: 2 h)
- ROS 2 action `/unload`: look, take one apple, put it down on the ground, look again, until the crate is empty. No true position anywhere. It ends by itself, says how many apples it moved, and gives up cleanly on
  an apple it cannot take (it stays in the crate for the next trip).
- **The depot:** apples are put down gently, one beside the other, on a marked area. Three trips bring about 30 apples: the robot stops a little further each time and never drives over those already there. Propose the layout with a
  drawing at the start of this step, and ask the human before building it.
- *Criterion:* three full crates of ten, one after the other, at the depot: at least 28 apples of 30 on the area, none under a wheel. Time per crate given.
- *Stop 3:* film of a crate emptied from start to end. Question: does it look right, and is the time acceptable?

## Step 4. The whole mission (limit: 3 h)
- `unload:=arm` in `mission.launch.py` and `scripts/e2e_mission.sh`; the simulator no longer moves any apple. Scoring: an apple counts when it lies on the area of the depot at the end.
- One tree first (`TREES=1`), then the six trees, position by the simulated RTK GPS.
- *Criterion for "satisfying":* one mission of six trees on `orchard_red.yaml`, seed 42, that ends by itself, **with at least 85 % of the apples on the area of the depot**, no true position used, nobody helping.
  Then the same once on seed 7, to know whether it was luck: its result is told, whatever it is.
- Record the mission with a camera that follows the robot, and keep everything needed to film it again (seeds, code version, log of the poses).
- *Stop 4:* film of the whole mission, sped up. Question: good enough to publish?

## Step 5. README, then publication (limit: 2 h)
**What a visitor must get in 20 seconds:** what the robot does, that it does the whole job alone, that it is a simulation.
- At the top: one film of a whole trip in the realistic world, **emptying of the crate included**. One sentence, three numbers with their number of runs.
- Then, in this order: how it works (see, search, pick, **empty the crate**) with OVRTX images; how the arm learned (current images of Isaac Lab, still true); one skill, several simulators; what is not proven; try it.
- **Gazebo images stay only where they explain something:** one pair of images, same view, Gazebo and realistic world, to say why there are two (quick tests against realism), and the drawing of the paths. The others go.
- Remove what is no longer true: "the grip is helped", "rolls away for ever", "wheels pass through"... Keep the part on limits as honest as it is: red apples only, grass that is only drawn, few runs, friction of the rubber never measured,
  whatever was still missed in step 4.
- "Try it": Gazebo first (light), then the realistic world, with the size of the download, the NVIDIA card it needs, and the fact that OVRTX is under an NVIDIA license while this repository is Apache-2.0.
- Media made by a script, reproducible, in `docs/media/`: 10 MB in all at most, the first film under 5 MB. Look at every image. Delete those no longer used.
- **No performance figure of OVRTX**, in the files or in a commit message (rule of `CLAUDE.md`). No NVIDIA logo, nothing that suggests that NVIDIA supports the project.
- *Before the stop:* `make test`; the steps of `.github/workflows/ci.yml` in a clean clone (Docker image `ros:jazzy-ros-base`, if Docker is usable: the C++ plugin of the night has never been built there); every link of the
  README; a search for OVRTX figures, personal paths and large files in everything that will be published; `docs/roadmap.md`, `docs/architecture.md`, `CLAUDE.md` up to date.
- *Stop 5:* show the README as GitHub will display it. Once the human agrees, prepare the publication **without pushing**: `main`, `git merge --squash full-mission`, one clean commit message without any OVRTX figure (the commits of
  the night contain some, they must stay on this computer). The human reads `git show --stat`, then pushes himself.

## Answers of the human
(one line per stop: date, decision)
- Stop 1, 2026-12-31: no written answer; the human asked for the next step, taken as "the robot stays as it is".
- Stop 2, 2026-12-31: no written answer; the human asked for the next step, taken as "go on with this precision".
- Depot (start of step 3), 2026-12-31: layout A, one continuous carpet, rows of three; the robot backs off by 23 cm in the middle of an emptying (drawing: `artifacts/full_mission/step3/depot_options.png`).
- Stop 3, 2026-12-31: the result and 5 to 6 min per crate are "acceptable for now". Go on with step 4; making it faster can wait.
- Stop 4, 2026-12-31: "very satisfied with the result": good enough to publish. Go on with step 5.
