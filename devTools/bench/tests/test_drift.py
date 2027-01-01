import numpy as np
import pytest

from pvbench import drift


def test_drift_of_a_turned_and_too_long_path():
    t = np.arange(0, 12, drift.STEP_S)
    true, yaw = t + 0j, np.zeros(len(t))
    # the same path in a turned frame, 1 % too long, at 1 m/s
    d = drift.drift(t, 1.01 * true * np.exp(0.3j), yaw + 0.3, true, yaw)
    assert d[5.0] == pytest.approx(5.0) and d[10.0] == pytest.approx(10.0)
    assert 12.0 not in d


def test_time_to_counts_short_runs_until_they_end():
    runs = [{1.0: 12.0}, {1.0: 1.0}, {1.0: 1.0, 2.0: 12.0}, {1.0: 1.0, 2.0: 1.0}]
    assert drift.time_to(runs, 11.0) == [(1.0, pytest.approx(0.25)), (2.0, pytest.approx(0.625))]
