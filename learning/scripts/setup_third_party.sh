#!/usr/bin/env bash
# Clone IsaacLabTutorial at the pinned commit into learning/third_party/ (ignored by git).
# 591efdd is the last tutorial commit on Isaac Lab release/3.0.0; later ones use 3.1.0.
set -euo pipefail
cd "$(dirname "$0")/.."

URL=https://github.com/isaac-sim/IsaacLabTutorial.git
COMMIT=591efdde78286257d27b46c8f5fc76323e7652c7
DIR=third_party/IsaacLabTutorial

mkdir -p third_party
[ -d "$DIR/.git" ] || GIT_LFS_SKIP_SMUDGE=1 git clone "$URL" "$DIR"
cd "$DIR"
if [ "$(git rev-parse HEAD)" != "$COMMIT" ]; then
  GIT_LFS_SKIP_SMUDGE=1 git -c advice.detachedHead=false checkout "$COMMIT"
fi
git lfs install --local
# SO-101 task assets only: the Microduck files are non-commercial and not needed.
git lfs pull --include 'src/isaaclab_tutorial/assets/workshop/*'
