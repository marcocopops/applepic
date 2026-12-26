#!/usr/bin/env bash
# Several e2e runs of one scenario (runs are not deterministic: judge on the median and minimum).
# PASS if every run passes e2e_mission.sh and the median ratio reaches MIN_MEDIAN.
# Outputs: artifacts/series.json (rewritten after each run), artifacts/series/seed<s>_run<n>.{json,log,out}.
# Usage: scripts/e2e_series.sh <config.yaml> <seeds> <runs per seed>
#   seeds: comma-separated, `default` = the seed of the config. ~5 min per run at RTF 3.
#   e.g. scripts/e2e_series.sh src/applepic_gazebo/config/orchard.yaml 42,7,123 3
# Env: MIN_MEDIAN (0.9), MIN_RATIO per run (0.8), SIM_LIMIT (1200 s), RTF (3), and the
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
trap 'exit 130' INT TERM
done_runs=0; status=1
for seed in "${SEEDS[@]}"; do
  for run in $(seq "$RUNS"); do
    name="$OUT/seed${seed}_run${run}"
    echo "=== seed $seed, run $run/$RUNS ($(date +%T)) ==="
    # Stale metrics must not be credited to a run that crashes.
    rm -f artifacts/e2e_metrics.json artifacts/e2e.log
    ORCHARD_CONFIG="$CONFIG" scripts/e2e_mission.sh "${MIN_RATIO:-0.8}" "${SIM_LIMIT:-1200}" \
      "${RTF:-3}" 10 1800 "${seed/#default/}" > "$name.out" 2>&1
    cp artifacts/e2e_metrics.json "$name.json" 2>/dev/null
    cp artifacts/e2e.log "$name.log" 2>/dev/null
    done_runs=$((done_runs + 1))
    python3 scripts/aggregate_series.py --dir "$OUT" --config "${CONFIG#"$PWD"/}" \
      --seeds "${SEEDS[@]}" --runs "$RUNS" --done "$done_runs" \
      --min-median "${MIN_MEDIAN:-0.9}" --localization "${LOCALIZATION:-truth}"
    status=$?
  done
done
exit $status
