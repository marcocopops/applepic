#!/usr/bin/env bash
# Robot with a full crate (ten apples of 9 cm and 250 g): drive at 1 m/s, brake, pivot. It must not tip, must keep its apples
# and know where it is with a GPS antenna that is not above its wheels (position error: a criterion on flat ground only). No camera, so no GPU.
# Usage: scripts/check_base.sh [slope_deg [downhill_deg]]: ground slope, and its downhill direction (0 = ahead of the robot,
# 90 = to its left). BUMP=0.02: three boards 2 cm high across the way. SEED: places of the apples. FILM=folder: images for scripts/prototype_film.py (uses the GPU). To run several at once, give each its own ROS_DOMAIN_ID and OUT.
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash && source install/setup.bash
SLOPE=${1:-0}; DOWNHILL=${2:-0}; BUMP=${BUMP:-0}; SEED=${SEED:-0}
OUT=${OUT:-artifacts/check_base}
mkdir -p "$OUT" && rm -f "$OUT/result.json"
OUT=$(realpath "$OUT")
# Own ROS and gz networks: another simulation on this computer must not mix with this one.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78} GZ_PARTITION=${GZ_PARTITION:-check_base_$$}
python3 scripts/check_base.py --write-world "$OUT/world.sdf" --slope "$SLOPE" --downhill "$DOWNHILL" --bump "$BUMP" || exit 1
if [ -n "$FILM" ]; then
  python3 scripts/prototype_film.py world "$OUT/world.sdf" "$OUT/world.sdf" --slope "$SLOPE" || exit 1
  python3 scripts/prototype_film.py record "$FILM" --seconds "${FILM_SECONDS:-45}" &
fi
set -m
{ ros2 launch applepic_bringup sim.launch.py headless:=true world:="$OUT/world.sdf" localization:=gps &
  ros2 run applepic_mission basket --ros-args -p use_sim_time:=true & wait; } > "$OUT/sim.log" 2>&1 &
LAUNCH=$!
cleanup() {
  kill -INT -- -"$LAUNCH" 2>/dev/null
  for _ in $(seq 10); do kill -0 -- -"$LAUNCH" 2>/dev/null || return 0; sleep 1; done
  kill -KILL -- -"$LAUNCH" 2>/dev/null || true
}
trap cleanup EXIT
timeout 120 python3 scripts/check_base.py --output "$OUT/result.json" --slope "$SLOPE" --bump "$BUMP" --seed "$SEED"
