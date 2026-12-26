from applepic_mission.series import aggregate, summarize_run


def _metrics(unloaded, total=29, sim=720.0, **checks):
    checks = {'mission_done': True, 'ratio_ok': True, **checks}
    return {'result': 'PASS' if all(checks.values()) else 'FAIL', 'checks': checks,
            'apples_unloaded': unloaded, 'apples_total': total,
            'unloaded_ratio': round(unloaded / total, 3), 'sim_time_s': sim}


def _runs(*metrics):
    return [summarize_run('42', i + 1, m) for i, m in enumerate(metrics)]


def test_median_and_minimum_of_a_passing_series():
    s = aggregate(_runs(_metrics(29, sim=700.0), _metrics(26, sim=800.0),
                        _metrics(29, sim=710.0)), 3)
    assert s['result'] == 'PASS'
    assert (s['median_unloaded'], s['apples_total']) == (29, 29)
    assert s['median_ratio'] == 1.0 and s['min_ratio'] == round(26 / 29, 3)
    assert s['median_sim_time_s'] == 710.0 and s['max_sim_time_s'] == 800.0


def test_one_failed_run_fails_the_series_despite_a_good_median():
    s = aggregate(_runs(_metrics(29), _metrics(20, ratio_ok=False), _metrics(29)), 3)
    assert s['median_ratio'] == 1.0 and s['result'] == 'FAIL' and s['runs_passed'] == 2
    assert s['runs'][1]['failed_checks'] == ['ratio_ok']


def test_run_without_metrics_counts_as_zero():
    s = aggregate(_runs(_metrics(29), None, None), 3)
    assert s['result'] == 'FAIL'
    assert s['median_ratio'] == 0.0 and s['min_ratio'] == 0.0
    assert s['runs'][1]['result'] == 'NO_METRICS'
    assert s['median_sim_time_s'] == 720.0


def test_low_median_or_incomplete_series_fails():
    low = _runs(_metrics(25), _metrics(25), _metrics(29))
    assert aggregate(low, 3)['result'] == 'FAIL'
    assert aggregate(low, 3, min_median=0.8)['result'] == 'PASS'
    assert aggregate(_runs(_metrics(29)), 3)['result'] == 'FAIL'
    empty = aggregate([], 3)
    assert empty['result'] == 'FAIL' and empty['median_ratio'] is None


def test_no_common_apple_count_across_different_orchards():
    s = aggregate(_runs(_metrics(29), _metrics(31, total=31)), 2)
    assert s['result'] == 'PASS' and s['median_ratio'] == 1.0
    assert s['median_unloaded'] is None and s['apples_total'] is None
