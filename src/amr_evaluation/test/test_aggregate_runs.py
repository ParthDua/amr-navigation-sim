import pytest

from amr_evaluation.aggregate_runs import table


def test_table_mean_std_and_missing_values():
    runs = [{'Mission time (s)': 200.0, 'Waypoints reached': 4},
            {'Mission time (s)': 210.0, 'Waypoints reached': 4},
            {'Mission time (s)': None, 'Waypoints reached': 3}]
    lines = table(['r1', 'r2', 'r3'], runs).splitlines()
    assert lines[0].startswith('| Metric | r1 | r2 | r3 | Mean | Std (n-1) | Min-max |')
    t = [c.strip() for c in lines[2].split('|')[1:-1]]
    assert t[:4] == ['Mission time (s)', '200.000', '210.000', 'n/a']
    assert float(t[4]) == pytest.approx(205.0)            # mean of the two available values
    assert float(t[5]) == pytest.approx(7.0711, abs=1e-3)  # sample std (n-1)
    w = [c.strip() for c in lines[3].split('|')[1:-1]]
    assert w[1:4] == ['4', '4', '3'] and float(w[4]) == pytest.approx(11 / 3, abs=1e-3)
