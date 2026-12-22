"""Tests for check_imu.py's geometry and fitting helpers."""

import check_imu
import numpy as np


def test_quaternion_and_log_round_trip():
    angle, axis = 0.7, np.array([1.0, -2.0, 0.5]) / np.linalg.norm([1.0, -2.0, 0.5])
    q = np.array([[np.cos(angle / 2), *(np.sin(angle / 2) * axis)]])
    R = check_imu.quat_to_rot(q)
    assert np.allclose(R[0] @ R[0].T, np.eye(3))
    assert np.allclose(check_imu.log_so3(R)[0], angle * axis)
    assert np.allclose(check_imu.log_so3(np.eye(3)[None])[0], 0.0)


def test_reads_t_bs(tmp_path):
    f = tmp_path / "sensor.yaml"
    f.write_text(
        "T_BS:\n  cols: 4\n  rows: 4\n  data: [1.0, 0.0, 0.0, 0.5,\n 0.0, 1.0, 0.0, 0,\n"
        " 0.0, 0.0, 1.0, -1,\n 0, 0, 0, 1]\nrate_hz: 200\n"
    )
    T = check_imu.t_bs(f)
    assert T.shape == (4, 4) and T[0, 3] == 0.5 and T[2, 3] == -1


def test_window_mean_and_fit():
    t = np.arange(0, 1, 0.01)
    x = np.stack([t, 2 * t, np.ones_like(t)], -1)
    m = check_imu.window_mean(t, x, np.array([0.0, 0.5]), np.array([0.1, 0.6]))
    assert np.allclose(m[:, 0], [0.045, 0.545])
    ref = np.stack([np.sin(t * 6), np.cos(t * 6), t], -1)
    s = check_imu.fit_stats(ref + np.array([0.1, -0.2, 0.3]), ref)
    assert (
        np.allclose(s["bias"], [0.1, -0.2, 0.3])
        and s["residual_rms"] < 1e-9
        and s["r2"] > 0.999
    )
