import pytest

from placement import report


def run(setup, drive, ate, **kw):
    return {"setup": setup, "drive": drive, "mode": "vio", "coverage": 1.0, "ate_m": ate, **kw}


def test_compares_drive_by_drive():
    runs = [run("control", "a", 0.1), run("control", "b", 0.4), run("fov_100", "a", 0.05), run("fov_100", "b", 0.2)]
    r = report.ratios(report.per_drive(runs, "vio"), "fov_100")
    assert r == pytest.approx({"a": 0.5, "b": 0.5})
    g, lo, hi, better, n = report.summary(r)
    assert (g, lo, hi) == pytest.approx((0.5, 0.5, 0.5)) and (better, n) == (2, 2)


def test_a_lost_run_counts_as_a_large_error():
    assert report.lost(run("control", "a", 0.1, coverage=0.2))
    assert report.lost(run("control", "a", None))
    assert report.error(run("control", "a", 7.0)) == report.LOST_M
    assert not report.lost(run("control", "a", 0.3))


def test_only_poses_while_driving_count(tmp_path):
    d = tmp_path / "a_v01/control/mav0/state_groundtruth_estimate0"
    d.mkdir(parents=True)
    # Stands for one second, then drives at 1 m/s
    (d / "data.csv").write_text("#t,x,y\n" + "".join(f"{int(t * 1e8)},{max(0, t / 10 - 1)},0\n" for t in range(31)))
    poses = [(0.5, 1, 3, 0, 0), (2.0, 1, 3, 0, 0)]
    assert report.moving(poses, "a/v01", tmp_path) == poses[1:]
