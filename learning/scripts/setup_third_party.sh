#!/usr/bin/env bash
# Clone IsaacLabTutorial at the pinned commit into learning/third_party/ (ignored by git).
# 6eaa89a (2026-12-22) is on Isaac Lab release/3.1.0, see D27.
set -euo pipefail
cd "$(dirname "$0")/.."

URL=https://github.com/isaac-sim/IsaacLabTutorial.git
COMMIT=6eaa89a5cdfe556feeec885d6dafb3c2988e1e22
DIR=third_party/IsaacLabTutorial

mkdir -p third_party
[ -d "$DIR/.git" ] || GIT_LFS_SKIP_SMUDGE=1 git clone "$URL" "$DIR"
cd "$DIR"
if [ "$(git rev-parse HEAD)" != "$COMMIT" ]; then
  git fetch origin
  GIT_LFS_SKIP_SMUDGE=1 git -c advice.detachedHead=false checkout "$COMMIT"
fi
git lfs install --local
# SO-101 task assets only: the Microduck files are non-commercial and not needed.
git lfs pull --include 'src/isaaclab_tutorial/assets/workshop/*'

# Start poses of the SO-101 task, checked against the digest the tutorial itself expects.
RESET=src/isaaclab_tutorial/assets/reset_poses.pt
RESET_URL=https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.3/Isaac/IsaacLab/PretrainedCheckpoints/IsaacLabTutorial/so101/reset_poses.pt
RESET_SHA256=388771453ab7e4128ac1bb8410583bac62119324b7290110c22501edd43bbac5
[ -f "$RESET" ] || curl -fsSL -o "$RESET" "$RESET_URL"
echo "$RESET_SHA256  $RESET" | sha256sum --check
