#!/usr/bin/env bash
# R3 check: 10 apples, one after the other, at random places of the pick zone in front of the stopped robot. Each is given to
# the /pick action, which looks at it with the wrist camera; at least 8 must end up in the crate according to gz. Renders on the GPU.
# Usage: scripts/check_skill_pick.sh [options of check_skill_pick.py].
# `--config src/applepic_gazebo/config/orchard_real.yaml`: apples that are all different, in grass. SKILL_ARGS: arguments of skills.launch.py,
# such as attach:=false (friction only) or look:=false (no wrist camera). FILM=folder: images, then
# `scripts/prototype_film.py pick FILM OUT video.mp4`.
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash && source install/setup.bash
OUT=${OUT:-artifacts/skill_pick}
mkdir -p "$OUT" && rm -f "$OUT"/pick_*.npz "$OUT"/truth.npz "$OUT"/result.json
OUT=$(realpath "$OUT")
# Own ROS and gz networks: another simulation on this computer must not mix with this one. To run several of these checks
# at the same time, give each its own ROS_DOMAIN_ID (0 to 101) and OUT.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} GZ_PARTITION=${GZ_PARTITION:-skill_pick_$$}
python3 scripts/check_skill_pick.py --write-world "$OUT/world.sdf" "$@" || exit 1
if [ -n "$FILM" ]; then
  python3 scripts/prototype_film.py world "$OUT/world.sdf" "$OUT/world.sdf" --view arm || exit 1
  python3 scripts/prototype_film.py record "$FILM" --seconds 400 --robot-cameras &
  RECORD=$!
fi
set -m
{ ros2 launch applepic_bringup sim.launch.py headless:=true world:="$OUT/world.sdf" &
  ros2 launch applepic_skills skills.launch.py record:="$OUT" $SKILL_ARGS & wait; } > "$OUT/sim.log" 2>&1 &
LAUNCH=$!
cleanup() {
  [ -n "$RECORD" ] && kill "$RECORD" 2>/dev/null
  kill -INT -- -"$LAUNCH" 2>/dev/null
  for _ in $(seq 10); do kill -0 -- -"$LAUNCH" 2>/dev/null || return 0; sleep 1; done
  kill -KILL -- -"$LAUNCH" 2>/dev/null || true
}
trap cleanup EXIT
timeout 400 python3 scripts/check_skill_pick.py --output "$OUT" "$@"
