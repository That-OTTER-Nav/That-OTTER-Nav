"""The links between IMU and coprocessor (pvbench.imulink)."""
import numpy as np
import pytest
from pvbench import imulink as L

LOOPS = {"fast": np.full(50, 0.007), "slow": np.full(50, 0.033)}


def _rows(seconds=10):
    t = 1 + np.arange(int(seconds / L.PERIOD)) * L.PERIOD
    return np.c_[t, t, np.zeros((len(t), 5))]  # the second column remembers the true time


def _sent(link):
    rows = _rows()
    got, arrival = L.deliver(rows, link, LOOPS, 3)
    assert np.all(np.diff(got[:, 1]) > 0)  # none twice, none out of order
    assert np.all(arrival >= got[:, 1]) and len(arrival) == len(got)
    return len(got) / len(rows), got[:, 0] - got[:, 1]


def test_callbacks_wait_for_the_main_loop():
    t = L.callback_times(LOOPS["fast"], 0, 10, np.random.default_rng(0))
    phase = t % L.LOOP
    assert np.all((phase >= 0.007 - 1e-9) | (phase < 1e-9))  # never while the loop runs
    assert len(t) / 10 == pytest.approx(150, abs=1)  # of 200: the one due during the loop runs after it, one is lost


def test_can_loses_nothing():
    kept, late = _sent("can")
    assert kept == 1 and 0 < late.min() and late.max() < 0.003


def test_a_notifier_loses_little_and_add_periodic_much():
    notifier, _ = _sent("notifier")
    fast, _ = _sent("periodic_fast")
    slow, _ = _sent("periodic_slow")
    assert notifier > 0.75 and 0.5 < fast <= 0.76 and slow < fast


def test_times_of_reading_are_later_than_the_bus():
    _, bus = _sent("periodic_fast")
    _, read = _sent("periodic_fast_read")
    assert read.mean() > bus.mean() + 0.001


def test_summary_counts_lost_runs_as_worst():
    rows = [{"drive": d, "link": k, "tags": 0, "lost": lost, "error_m": e}
            for d, k, lost, e in (("a", "can", 0, 0.1), ("b", "can", 0, 0.1), ("c", "can", 0, 0.1),
                                  ("a", "notifier", 0, 0.2), ("b", "notifier", 0, 0.2), ("c", "notifier", 1, 9))]
    line = next(x for x in L.summarize(rows) if "notifier" in x)
    assert "median 20.0 cm" in line and "lost 1" in line and "2.00 times CAN" in line
