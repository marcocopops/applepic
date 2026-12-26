#!/usr/bin/env python3
"""Aggregate the per-run metrics of scripts/e2e_series.sh into one JSON; exits 0 on PASS.

Reads <dir>/seed<seed>_run<n>.json for every seed and run already made (--done of them, in order).
"""
import argparse
import json
from pathlib import Path
import sys

from applepic_mission.series import aggregate, summarize_run


def load(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', type=Path, required=True)
    ap.add_argument('--config', required=True, help='orchard config, recorded in the output')
    ap.add_argument('--seeds', nargs='+', required=True)
    ap.add_argument('--runs', type=int, required=True, help='runs per seed')
    ap.add_argument('--done', type=int, required=True, help='runs made so far')
    ap.add_argument('--min-median', type=float, default=0.9)
    ap.add_argument('--localization', default='truth')
    ap.add_argument('--out', type=Path, default=Path('artifacts/series.json'))
    args = ap.parse_args()
    plan = [(s, r) for s in args.seeds for r in range(1, args.runs + 1)]
    runs = [summarize_run(s, r, load(args.dir / f'seed{s}_run{r}.json'))
            for s, r in plan[:args.done]]
    summary = {'config': args.config, 'localization': args.localization,
               **aggregate(runs, len(plan), args.min_median)}
    args.out.write_text(json.dumps(summary, indent=2) + '\n')

    for r in runs:
        print(f'seed {r["seed"]} run {r["run"]}: {r["unloaded"]}/{r["total"]} = {r["ratio"]:.0%}, '
              f'sim {r["sim_time_s"]} s, {r["result"]} {" ".join(r["failed_checks"])}'.rstrip())
    count = (f' ({summary["median_unloaded"]:g}/{summary["apples_total"]})'
             if summary['apples_total'] else '')
    print(f'{summary["runs_done"]}/{len(plan)} runs: median {summary["median_ratio"]:.0%}{count}, '
          f'min {summary["min_ratio"]:.0%}, median sim {summary["median_sim_time_s"]} s '
          f'-> {summary["result"]}')
    return 0 if summary['result'] == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
