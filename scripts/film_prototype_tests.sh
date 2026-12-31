#!/usr/bin/env bash
# Run the checks of the robot to build with extra cameras and remake the images of docs/prototype-tests.md (~4 min, GPU rendering).
# Usage: scripts/film_prototype_tests.sh [output folder, default artifacts/prototype]
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash && source install/setup.bash
R=${1:-artifacts/prototype}; mkdir -p "$R"
# One folder per run: frames of an earlier run would mix with the new ones
R=$(mktemp -d "$(realpath "$R")/run_XXXX")
base() { FILM="$R/$1" OUT="$R/check_$1" BUMP=$5 ROS_DOMAIN_ID=$3 GZ_PARTITION="film_$1_$$" FILM_SECONDS=$4 scripts/check_base.sh "$2" > "$R/$1.txt" 2>&1; }
base base0 0 51 75 0 &
base base8 8 52 75 0 &
base bump 0 56 75 0.02 &
wait
{ base slide30 30 53 25 0; scripts/check_tipping.py --slopes 34 39 --film "$R" > "$R/tip.txt" 2>&1; } &
scripts/film_robot_views.py "$R/views" > "$R/views.txt" 2>&1 &
FILM="$R/tour" OUT="$R/tour_check" ROS_DOMAIN_ID=54 GZ_PARTITION="film_arm_$$" scripts/check_arm_tour.sh > "$R/tour.txt" 2>&1 &
wait
grep -H 'PASS\|FAIL' "$R"/*.txt
python3 scripts/prototype_film.py images "$R"
echo "frames: $R"
