import numpy as np
import pytest

from pvbench import questnav as Q
from pvbench import traj as T


def line(seconds=20.0, speed=2.0, stop=None):
    """Straight along x; STOP: an impact that stops it dead."""
    t = np.arange(0, seconds, 0.005)
    x = speed * (t if stop is None else np.minimum(t, stop))
    p = np.column_stack([x, np.zeros_like(t), np.zeros_like(t)])
    return T.Trajectory(t, p, np.tile([1.0, 0, 0, 0], (len(t), 1)))


def test_every_figure_has_a_source_or_says_it_is_assumed():
    spec = Q.load_spec()
    for name, p in spec["parameters"].items():
        assert p["kind"] in ("measured", "reported", "claimed", "assumed"), name
        assert (p["source"] is None) == (p["kind"] == "assumed"), name
        assert p["source"] is None or p["source"] in spec["sources"], name


def test_the_errors_have_the_sizes_of_the_spec():
    gt, par = line(), Q.parameters()
    claimed = np.concatenate([Q.model(gt, "claimed", s).p - gt.interp(Q.model(gt, "claimed", s).t).p for s in range(20)])
    assert np.sqrt((claimed**2).sum(1).mean()) == pytest.approx(par["slow_m"], rel=0.15)
    room = np.concatenate([Q.model(gt, "room", s).p - gt.interp(Q.model(gt, "room", s).t).p for s in range(20)])
    assert np.sqrt((room**2).sum(1).mean()) == pytest.approx(par["room_m"], rel=0.15)
    # 40 m of drift on the floor: drift_m * sqrt(40 / 100), and jitter and tracking on top
    end = np.array([Q.model(gt, "reported", s).p[-1] - gt.p[-1] for s in range(400)])[:, 1]
    want = np.sqrt(par["drift_m"] ** 2 / 2 * 0.4 + par["slow_m"] ** 2 / 3 + par["jitter_m"] ** 2)
    assert end.std() == pytest.approx(want, rel=0.15)


def test_a_wrong_stamp_costs_speed_times_time():
    gt = line()
    est = Q.model(gt, "claimed", 1, stamp_error_s=0.03)
    assert np.mean(gt.interp(est.t).p[:, 0] - est.p[:, 0]) == pytest.approx(0.06, abs=0.003)


@pytest.mark.parametrize("recovers, left", [(True, 0.0), (False, 3.0)])
def test_an_outage_costs_the_way_driven(recovers, left):
    gt = line()
    est = Q.model(gt, "reported", 3, [(8.0, 1.0)], recovers)
    worst, after, driven = Q.outage_error(est, gt, 8.0, 1.0)
    assert worst == pytest.approx(2.0, abs=0.08)  # it stands still for 1 s at 2 m/s
    assert after == pytest.approx(left, abs=0.08)  # 1.5 s missed with the time to track again
    assert driven == pytest.approx(2.0, abs=0.03)


def test_impacts_are_found_once():
    assert Q.impacts(line(), 1.0) == []
    hits = Q.impacts(line(stop=7.0), 1.0)
    assert len(hits) == 1 and hits[0] == pytest.approx(7.0, abs=0.15)


def test_scores_are_zero_for_the_truth():
    gt = line()
    gt.p[:, 1] = np.sin(gt.t)
    s = Q.score(gt, gt)
    assert s["ate_m"] == pytest.approx(0, abs=1e-6) and s["end_m"] == pytest.approx(0, abs=1e-6)
