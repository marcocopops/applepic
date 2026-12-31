#!/usr/bin/env bash
# Several crates emptied at once: scripts/check_unload.sh on each, then the total. About 6 min for the twelve crates; more than 4 at once overloads 16 threads.
# Usage: OUT=folder [JOBS=4] [CRATES="0 1 2"] scripts/unload_series.sh [options of check_unload.py]
cd "$(dirname "$0")/.."
OUT=${OUT:-artifacts/unload_series}; mkdir -p "$OUT"; export OUT
run() {   # crate slot options...
  local crate=$1; shift
  ROS_DOMAIN_ID=$((60 + crate)) GZ_PARTITION="unload_$$_$crate" OUT="$OUT/crate_$crate" LIMIT=${LIMIT:-600} \
    scripts/check_unload.sh --crates "$crate" "$@" > "$OUT/crate_$crate.out" 2>&1
}
export -f run
rm -rf "$OUT"/crate_*   # results of an earlier series in the same folder
printf '%s\n' ${CRATES:-0 1 2 3 4 5 6 7 8 9 10 11} | xargs -P "${JOBS:-4}" -I{} bash -c 'run "$@"' _ {} "$@"
python3 - "$OUT" <<'P'
import glob, json, os, sys
rows = [c for f in glob.glob(sys.argv[1] + '/crate_*/unload.json') for c in json.load(open(f))['crates']]
rows.sort(key=lambda r: r['crate'])
total = {k: sum(r[k] for r in rows) for k in ('apples', 'out', 'fallen', 'left', 'missed', 'dropped', 'jammed')}
times = sorted(e[3] for r in rows for e in r['log'] if e[0] == 'out')
total |= {'crates': len(rows), 'per_crate': {r['crate']: r['out'] for r in rows}, 'median_s': times[len(times) // 2] if times else None,
          's_per_apple_all_tries': round(sum(e[3] for r in rows for e in r['log'] if len(e) > 3) / max(1, total['out']), 1)}
json.dump(total, open(sys.argv[1] + '/total.json', 'w'), indent=1)
print(total)
P
