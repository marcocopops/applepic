#!/usr/bin/env bash
# Launch the headless sim and move the arm through the places of a pick: each joint must end within 2 degrees.
# Also saves what both cameras see at each place. Usage: scripts/check_arm_control.sh [x y yaw]
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash && source install/setup.bash
X=${1:-0.0}; Y=${2:-0.0}; YAW=${3:-0.0}
mkdir -p artifacts
# Job control: the background launch gets its own process group (PGID == $LAUNCH), so the
# whole tree (ros2 launch, gz sim server, bridge...) is stopped by PGID, never by name pattern.
set -m
ros2 launch applepic_bringup sim.launch.py headless:=true ${WORLD:+world:="$WORLD"} x:="$X" y:="$Y" yaw:="$YAW" \
  > artifacts/check_arm_sim.log 2>&1 &
LAUNCH=$!
cleanup() {
  kill -INT -- -"$LAUNCH" 2>/dev/null
  for _ in $(seq 10); do kill -0 -- -"$LAUNCH" 2>/dev/null || return 0; sleep 1; done
  kill -KILL -- -"$LAUNCH" 2>/dev/null || true
}
trap cleanup EXIT
timeout 120 python3 scripts/check_arm_control.py
