"""Pure-Python aggregation of several end-to-end runs (no rclpy), used by scripts/e2e_series.sh.

Runs are not deterministic, so a scenario is judged on the median and the minimum of several
runs. A run that left no metrics (crash, world generation failure) counts as 0 apples: it is
never dropped from the statistics.
"""
from statistics import median


def summarize_run(seed, run, metrics):
    """Reduce the metrics of one run (dict from `metrics.evaluate`, None if missing)."""
    m = metrics or {}
    return {
        'seed': seed,
        'run': run,
        'result': m.get('result', 'NO_METRICS'),
        'unloaded': m.get('apples_unloaded', 0),
        'total': m.get('apples_total'),
        'ratio': m.get('unloaded_ratio', 0.0),
        'sim_time_s': m.get('sim_time_s'),
        'failed_checks': sorted(k for k, ok in m.get('checks', {}).items() if not ok),
    }


def aggregate(runs, expected_runs, min_median=0.9):
    """Aggregate the output of `summarize_run` over a series.

    PASS if all `expected_runs` were made, every run passed its own checks (minimum ratio, time
    limit, gz consistency) and the median ratio reaches `min_median`.
    """
    runs = list(runs)
    ratios = [r['ratio'] for r in runs]
    times = [r['sim_time_s'] for r in runs if r['sim_time_s'] is not None]
    totals = {r['total'] for r in runs if r['total'] is not None}
    complete = len(runs) == expected_runs and expected_runs > 0
    ok = (complete and all(r['result'] == 'PASS' for r in runs)
          and median(ratios) >= min_median)
    return {
        'result': 'PASS' if ok else 'FAIL',
        'runs_expected': expected_runs,
        'runs_done': len(runs),
        'runs_passed': sum(r['result'] == 'PASS' for r in runs),
        'median_ratio': round(median(ratios), 3) if runs else None,
        'min_ratio': min(ratios) if runs else None,
        'required_median_ratio': min_median,
        # Apple counts are only comparable between runs of orchards with the same number of apples.
        'median_unloaded': median(r['unloaded'] for r in runs) if len(totals) == 1 else None,
        'apples_total': totals.pop() if len(totals) == 1 else None,
        'median_sim_time_s': round(median(times), 1) if times else None,
        'max_sim_time_s': max(times) if times else None,
        'runs': runs,
    }
