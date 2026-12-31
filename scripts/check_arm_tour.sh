#!/usr/bin/env bash
# The arm picks apples on the ground, puts them in the crate, and takes others out onto two piles (R1, D35). See check_arm_tour.py.
# Usage: scripts/check_arm_tour.sh [options of check_arm_tour.py]. OUT: folder. FILM=folder: images for scripts/prototype_film.py.
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash && source install/setup.bash
OUT=${OUT:-artifacts/arm_tour}
mkdir -p "$OUT" && rm -f "$OUT/tour.json"
OUT=$(realpath "$OUT")
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-79} GZ_PARTITION=${GZ_PARTITION:-arm_tour_$$}
python3 - "$OUT/world.sdf" <<'P' || exit 1
import sys
from applepic_gazebo.orchard import build_world_sdf, load_config
config = load_config('src/applepic_gazebo/config/orchard.yaml')
open(sys.argv[1], 'w').write(build_world_sdf(config, []))
P
if [ -n "$FILM" ]; then
  python3 scripts/prototype_film.py world "$OUT/world.sdf" "$OUT/world.sdf" --view arm || exit 1
  python3 scripts/prototype_film.py record "$FILM" --seconds 400 --robot-cameras &
  RECORD=$!
fi
set -m
{ ros2 launch applepic_bringup sim.launch.py headless:=true world:="$OUT/world.sdf" &
  ros2 run applepic_skills apple_holder & wait; } > "$OUT/sim.log" 2>&1 &
LAUNCH=$!
cleanup() {
  [ -n "$RECORD" ] && kill "$RECORD" 2>/dev/null
  kill -INT -- -"$LAUNCH" 2>/dev/null
  for _ in $(seq 10); do kill -0 -- -"$LAUNCH" 2>/dev/null || return 0; sleep 1; done
  kill -KILL -- -"$LAUNCH" 2>/dev/null || true
}
trap cleanup EXIT
timeout 300 python3 scripts/check_arm_tour.py --output "$OUT" "$@"
