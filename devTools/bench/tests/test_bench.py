"""pvbench metrics on known errors, baselines, and synthetic IMU from ground truth."""

import json
from pathlib import Path

import numpy as np
import pytest

from pvbench import metrics, traj as T
from pvbench.__main__ import main
from pvbench.dataset import Dataset

SIM = Path(__file__).resolve().parents[2] / "sim"


def _yawq(yaw):
    return np.column_stack([np.cos(yaw / 2), 0 * yaw, 0 * yaw, np.sin(yaw / 2)])


def _circle(n=2001, dur=20.0):
    t = np.linspace(0, dur, n)
    a = 2 * np.pi * t / dur
    p = np.column_stack([3 + 2 * np.cos(a), 4 + 2 * np.sin(a), np.full(n, 0.2)])
    return T.Trajectory(t, p, _yawq(a + np.pi / 2))


def test_ate_known_offset_and_alignment():
    gt = _circle()
    est = T.Trajectory(gt.t, gt.p + [0.3, 0, 0], gt.q)
    a = T.ate(est, gt)
    assert a["field"]["trans_m"]["rmse"] == pytest.approx(0.3, abs=1e-6)
    assert a["se3_aligned"]["trans_m"]["rmse"] < 1e-6
    assert a["yaw_aligned"]["trans_m"]["rmse"] < 1e-6
    # A rotation about z of the whole estimate is removed by both alignments.
    th = np.radians(10)
    Rz = np.array([[np.cos(th), -np.sin(th), 0], [np.sin(th), np.cos(th), 0], [0, 0, 1]])
    est = T.Trajectory(gt.t, gt.p @ Rz.T, _yawq(np.unwrap(T.yaw_of(gt.R)) + th))
    a = T.ate(est, gt)
    assert a["field"]["yaw_deg"]["rmse"] == pytest.approx(10, abs=1e-4)
    assert a["yaw_aligned"]["trans_m"]["rmse"] < 1e-6 and a["yaw_aligned"]["rot_deg"]["rmse"] < 1e-4


def test_rpe_and_drift_scale_error():
    gt = _circle()
    c = gt.p.mean(0)
    est = T.Trajectory(gt.t, c + (gt.p - c) * 1.02, gt.q)  # 2% scale error
    r = T.rpe(est, gt)
    assert r["1m"]["trans_pct"]["median"] == pytest.approx(2.0, rel=0.02)
    d = T.drift(est, gt)
    assert d["path_m"] == pytest.approx(4 * np.pi, rel=1e-3)


def test_reacquisition():
    gt = _circle()
    # Tags in view 0-2 s and from 8 s; estimate drifts while they are gone and converges 0.5 s after.
    tv = np.arange(0, 20, 1 / 60)
    vis = {0: (tv, ((tv < 2) | (tv >= 8)).astype(int))}
    off = np.where(gt.t < 2, 0.0, np.where(gt.t < 8.5, 0.5, 0.0))
    est = T.Trajectory(gt.t, gt.p + off[:, None] * [1, 0, 0], gt.q)
    r = metrics.reacquisition(est, gt, vis)
    assert r["events"] == 2 and r["unresolved"] == 0
    assert r["detail"][0]["time_s"] == pytest.approx(0, abs=0.02)
    assert r["detail"][1]["time_s"] == pytest.approx(0.5, abs=0.02)
    assert r["detail"][1]["error_at_event_m"] == pytest.approx(0.5)


@pytest.fixture(scope="module")
def simset(tmp_path_factory):
    """A small simulated dataset without images (frcsim, backend none)."""
    from frcsim import pipeline

    out = tmp_path_factory.mktemp("ds") / "spike"
    pipeline.generate(SIM / "scenarios" / "spike_2024.yaml", out, seed=7, backend="none")
    return out


def test_baselines_and_report(simset, tmp_path):
    rc = main(["run", "--mode", "wheel_odometry", "odometry_heading", "--dataset", str(simset),
               "--imu", "recorded", "pigeon2", "--out", str(tmp_path)])
    assert rc == 0
    ms = [json.loads(p.read_text()) for p in tmp_path.glob("*/*/metrics.json")]
    assert len(ms) == 4
    for m in ms:
        assert "error" not in m
        # Wheel odometry and gyro + wheels from the true start pose: tens of cm over a short auto.
        assert m["ate"]["field"]["trans_m"]["rmse"] < 0.5
        assert m["cost"]["cpu_s"] is not None
    assert (tmp_path / "index.html").read_text(encoding="utf-8").count("<tr>") >= 6


def test_gt_imu_matches_simulator_truth(simset):
    """The spline IMU from ground truth reproduces the simulator's own IMU signals as well as the
    ground truth's rate allows (finite differences at the same rate)."""
    from frcsim import scenario as sc
    from frcsim.gtimu import GtTrajectory, load_gt

    t, p, q = load_gt(simset)
    g = GtTrajectory(t, p, q)
    tr = sc.build(sc.load(SIM / "scenarios" / "spike_2024.yaml", seed=7)).trajectory
    k = np.arange(200, len(t) - 200, 3)
    a, b = g.body(t[k]), tr.body(t[k])
    assert np.sqrt(np.mean((a.omega_S - b.omega_S) ** 2)) < 0.01  # rad/s
    h = float(np.median(np.diff(t)))
    fd = (p[k + 1] - 2 * p[k] + p[k - 1]) / h ** 2
    e_spline = np.median(np.linalg.norm(a.a - b.a, axis=1))
    e_fd = np.median(np.linalg.norm(fd - b.a, axis=1))
    assert e_spline <= 1.1 * e_fd
    # With a cutoff (noisy real ground truth) the result is the low-passed motion: still close at
    # the body's own rates, smaller vibration.
    gc = GtTrajectory(t, p, q, cutoff_hz=20.0).body(t[k])
    assert np.sqrt(np.mean((gc.omega_S - b.omega_S) ** 2)) < 0.05


def test_imu_swap_leaves_source_untouched(simset, tmp_path):
    from pvbench.imuswap import with_imu

    before = (simset / "mav0" / "imu0" / "sensor.yaml").read_text()
    d = with_imu(simset, "adis16470", tmp_path)
    assert (simset / "mav0" / "imu0" / "sensor.yaml").read_text() == before
    assert "adis16470" in (d / "mav0" / "imu0" / "sensor.yaml").read_text()
    assert Dataset.load(d).gt is not None
