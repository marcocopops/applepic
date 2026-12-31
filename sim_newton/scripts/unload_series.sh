#!/usr/bin/env bash
# The twelve crates of scripts/check_unload.py, JOBS at once (6), then the total. Usage: OUT=folder sim_newton/scripts/unload_series.sh [options]
cd "$(dirname "$0")/.."
OUT=${OUT:-out/unload_series}; mkdir -p "$OUT"; rm -f "$OUT"/crate_*
printf '%s\n' ${CRATES:-0 1 2 3 4 5 6 7 8 9 10 11} | xargs -P "${JOBS:-6}" -I{} sh -c 'out=$1; shift; timeout "${LIMIT:-400}" env -u PYTHONPATH .venv/bin/python scripts/check_unload.py --crate {} --out "$out" "$@" > "$out/crate_{}.txt" 2>&1' _ "$OUT" "$@"
python3 - "$OUT" <<'P'
import glob, json, sys
rows = [json.load(open(f)) for f in glob.glob(sys.argv[1] + '/crate_*.json')]
keys = ('apples', 'out', 'fallen', 'left', 'missed', 'slipped', 'jammed', 'dropped', 'no way in')
total = {k: sum(r[k] for r in rows) for k in keys} | {'crates': len(rows), 'per_crate': {r['crate']: r['out'] for r in sorted(rows, key=lambda r: r['crate'])}}
total['s_per_apple'] = round(sum(r['seconds'] for r in rows) / max(1, total['out']), 1)
tries = [e for r in rows for e in r['log'] if e[0] != 'no way in']
total['tries_by_size'] = {str(d): [sum(e[0] == 'out' for e in tries if e[4] == d), sum(e[4] == d for e in tries)] for d in sorted({e[4] for e in tries}) if len({e[4] for e in tries}) < 10}
json.dump(total, open(sys.argv[1] + '/total.json', 'w'), indent=1)
print(total)
P
