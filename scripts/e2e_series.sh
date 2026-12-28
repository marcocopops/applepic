#!/usr/bin/env bash
# Several e2e runs of one scenario (runs are not deterministic: judge on the median and minimum).
# PASS if every run passes e2e_mission.sh and the median ratio reaches MIN_MEDIAN.
# Outputs: artifacts/series.json (at the end), artifacts/series/seed<s>_run<n>.{json,log,out}, and the other files of
# each run in artifacts/series/work_seed<s>_run<n>/.
# Usage: scripts/e2e_series.sh <config.yaml> <seeds> <runs per seed>
#   seeds: comma-separated, `default` = the seed of the config. ~8 min per run at RTF 3.
#   e.g. scripts/e2e_series.sh src/applepic_gazebo/config/orchard.yaml 42,7,123 3
# Env: MIN_MEDIAN (0.9), MIN_RATIO per run (0.8), SIM_LIMIT (1800 s), RTF (3),
#   JOBS runs at the same time (1; 3 is fine on the development laptop), and the
#   localization variables of e2e_mission.sh (LOCALIZATION, GPS_NOISE, GPS_BIAS, ...).
set -o pipefail
if [ $# -ne 3 ] || ! [[ $3 =~ ^[1-9][0-9]*$ ]]; then
  echo "usage: $0 <config.yaml> <seed[,seed...]> <runs per seed>" >&2; exit 2
fi
CONFIG=$(realpath -e "$1") || exit 2
IFS=', ' read -ra SEEDS <<< "$2"; RUNS=$3
[ ${#SEEDS[@]} -gt 0 ] || { echo "no seed given" >&2; exit 2; }
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash && source install/setup.bash
OUT=artifacts/series
rm -rf "$OUT" artifacts/series.json; mkdir -p "$OUT"
trap 'kill $(jobs -p) 2>/dev/null; exit 130' INT TERM
run_one() {   # seed run slot
  local name="$OUT/seed$1_run$2" dir="$OUT/work_seed$1_run$2"
  ORCHARD_CONFIG="$CONFIG" OUT="$dir" ROS_DOMAIN_ID=$((60 + $3)) GZ_PARTITION="series_$$_$3" \
    scripts/e2e_mission.sh "${MIN_RATIO:-0.8}" "${SIM_LIMIT:-1800}" "${RTF:-3}" 10 1800 "${1/#default/}" > "$name.out" 2>&1
  cp "$dir/e2e_metrics.json" "$name.json" 2>/dev/null
  cp "$dir/e2e.log" "$name.log" 2>/dev/null
}
JOBS=${JOBS:-1}; started=0; status=1
for seed in "${SEEDS[@]}"; do
  for run in $(seq "$RUNS"); do
    while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n; done
    echo "=== seed $seed, run $run/$RUNS ($(date +%T)) ==="
    run_one "$seed" "$run" "$started" &
    started=$((started + 1))
  done
done
wait
python3 scripts/aggregate_series.py --dir "$OUT" --config "${CONFIG#"$PWD"/}" \
  --seeds "${SEEDS[@]}" --runs "$RUNS" --done "$started" \
  --min-median "${MIN_MEDIAN:-0.9}" --localization "${LOCALIZATION:-truth}"
