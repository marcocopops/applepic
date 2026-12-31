#!/usr/bin/env bash
# The arm empties full crates in Gazebo from a wrong picture of them (T2): apples not where they are believed to be, joints off, arm
# that bends. See check_unload.py. No camera image, no GPU.
# Usage: scripts/check_unload.sh [options of check_unload.py]. OUT: folder. SPEED: simulation speed asked for (4). Several crates at once:
# scripts/unload_series.sh. FILM=folder: images for scripts/prototype_film.py, at normal speed.
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash && source install/setup.bash
OUT=${OUT:-artifacts/unload}
mkdir -p "$OUT" && rm -f "$OUT/unload.json"
OUT=$(realpath "$OUT")
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-80} GZ_PARTITION=${GZ_PARTITION:-unload_$$}
SPEED=${FILM:+1} SPEED=${SPEED:-4} FILM=$FILM python3 - "$OUT/world.sdf" <<'P' || exit 1
import os
import re
import sys
from applepic_gazebo.orchard import build_world_sdf, load_config
sdf = build_world_sdf({**load_config('src/applepic_gazebo/config/orchard.yaml'), 'trees': []}, [])
sdf = sdf.replace('<real_time_factor>1.0<', f'<real_time_factor>{os.environ["SPEED"]}<')
if not os.environ['FILM']:          # no picture is needed: the cameras would take most of the time
    sdf, count = re.subn(r'<plugin filename="gz-sim-sensors-system".*?</plugin>', '', sdf, flags=re.S)
    assert count == 1
open(sys.argv[1], 'w').write(sdf)
P
xacro src/applepic_description/urdf/applepic.urdf.xacro arm_controllers:="$PWD/src/applepic_description/config/arm_controllers.yaml" \
  > "$OUT/robot.urdf" || exit 1
# The foam gives way under a finger (D35): here the fingers go through it, and still meet the boards behind it. Only the apples touch it.
gz sdf -p "$OUT/robot.urdf" 2> /dev/null | python3 -c '
import sys, xml.etree.ElementTree as ET
sdf = ET.fromstring(sys.stdin.read())
def mask(collision, value):
    parent = collision
    for tag in ("surface", "contact", "collide_bitmask"):
        parent = parent.find(tag) if parent.find(tag) is not None else ET.SubElement(parent, tag)
    parent.text = value
crate = [c for c in sdf.iter("collision") if "basket_link" in (c.get("name") or "")]
assert len(crate) == 18
for c in crate[-7:]:
    assert abs(float(c.find(".//box/size").text.split()[0]) - 0.01) < 1e-6 or abs(float(c.find(".//box/size").text.split()[1]) - 0.01) < 1e-6
    mask(c, "0x02")
for link in sdf.iter("link"):
    if link.get("name") in ("gripper_link", "moving_jaw_so101_v1_link"):
        for c in link.findall("collision"):
            mask(c, "0xFFFD")
ET.ElementTree(sdf).write(sys.argv[1])' "$OUT/robot.sdf" || exit 1
if [ -n "$FILM" ]; then
  python3 scripts/prototype_film.py world "$OUT/world.sdf" "$OUT/world.sdf" --view arm || exit 1
  python3 scripts/prototype_film.py record "$FILM" --seconds 400 --robot-cameras &
  RECORD=$!
fi
set -m
export GZ_SIM_RESOURCE_PATH="$PWD/install/applepic_description/share:$GZ_SIM_RESOURCE_PATH"      # meshes of the arm
# Only what the arm needs: the localizer and the camera bridges would take most of the processor
{ gz sim -s -r ${FILM:+--headless-rendering} "$OUT/world.sdf" &
  ros2 run robot_state_publisher robot_state_publisher "$OUT/robot.urdf" &
  ros2 run ros_gz_sim create -name applepic -file "$OUT/robot.sdf" -z 0.02 &
  ros2 run controller_manager spawner arm_controller --controller-manager-timeout 120 &
  until timeout 5 gz topic -l 2> /dev/null | grep -qx /joint_states; do sleep 0.2; done
  ros2 run ros_gz_bridge parameter_bridge '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model' &
  wait; } > "$OUT/sim.log" 2>&1 &
LAUNCH=$!
ros2 run applepic_skills apple_holder > "$OUT/holder.log" 2>&1 &
HOLDER=$!
cleanup() {
  [ -n "$RECORD" ] && kill "$RECORD" 2>/dev/null
  kill -INT -- -"$LAUNCH" -"$HOLDER" 2>/dev/null
  for _ in $(seq 10); do kill -0 -- -"$LAUNCH" 2>/dev/null || return 0; sleep 1; done
  kill -KILL -- -"$LAUNCH" 2>/dev/null || true
}
trap cleanup EXIT
( sleep 8; ! grep -q "Unable to find file" "$OUT/sim.log" || { echo "FAIL: Gazebo does not find the meshes of the arm"; kill $$; } ) &
timeout "${LIMIT:-1500}" python3 scripts/check_unload.py --output "$OUT" "$@"
