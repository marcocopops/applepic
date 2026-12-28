#!/usr/bin/env bash
# M21 check: 10 apples, one after the other, at random places of the M16 zone in front of the stopped robot. Each is
# given to the /pick action; at least 8 must end up in the basket according to gz. No camera, so no GPU.
# Usage: scripts/check_skill_pick.sh [options of check_skill_pick.py]. SKILL_ARGS: arguments of skills.launch.py,
# such as attach:=false (friction only).
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash && source install/setup.bash
OUT=${OUT:-artifacts/skill_pick}
mkdir -p "$OUT" && rm -f "$OUT"/pick_*.npz "$OUT"/truth.npz "$OUT"/result.json
OUT=$(realpath "$OUT")
# Own ROS and gz networks: another simulation on this computer must not mix with this one. To run several of these checks
# at the same time, give each its own ROS_DOMAIN_ID (0 to 101) and OUT.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} GZ_PARTITION=${GZ_PARTITION:-skill_pick_$$}
python3 scripts/check_skill_pick.py --write-world "$OUT/world.sdf" || exit 1
set -m
{ ros2 launch applepic_bringup sim.launch.py headless:=true world:="$OUT/world.sdf" &
  ros2 launch applepic_skills skills.launch.py record:="$OUT" $SKILL_ARGS & wait; } > "$OUT/sim.log" 2>&1 &
LAUNCH=$!
cleanup() {
  kill -INT -- -"$LAUNCH" 2>/dev/null
  for _ in $(seq 10); do kill -0 -- -"$LAUNCH" 2>/dev/null || return 0; sleep 1; done
  kill -KILL -- -"$LAUNCH" 2>/dev/null || true
}
trap cleanup EXIT
timeout 400 python3 scripts/check_skill_pick.py --output "$OUT" "$@"
