"""Two coprocessors with opposite views (pvbench.twovio)."""

import numpy as np
import yaml

from pvbench import skid, twovio


def test_rear_pair_faces_backward(tmp_path):
    from frcsim import scenario

    cfg = scenario.load({"name": "x", "field": {"year": 2024},
                         "robot": {"motion": {"segments": [{"waypoints": [[2, 2], [5, 3]]}]},
                                   "cameras": {"sensor": "ov9281", "lens": "standard_70",
                                               "mount": {"xyz_m": [0.3, 0.05, 0.5], "tilt_up_deg": 12.0}}},
                         "disturbances": {"random_dropouts": {"rate_hz": 0.1}}})
    (tmp_path / "sim").mkdir()
    (tmp_path / "sim" / "scenario.yaml").write_text(scenario.resolved_yaml(cfg))
    front, rear = scenario.build(cfg), scenario.build(scenario.load(twovio.rear_scenario(tmp_path)))
    A, B = (s.rig.T_chassis_rig for s in (front, rear))
    half_turn = np.diag([-1.0, -1, 1, 1])
    np.testing.assert_allclose(B, half_turn @ A, atol=1e-12)  # the whole rig turned about the robot's center
    assert B[2, 0] > 0.2  # still tilted up
    np.testing.assert_allclose(front.rig.cam.K, rear.rig.cam.K)
    np.testing.assert_allclose(front.rig.cam.distortion, rear.rig.cam.distortion)
    t = np.linspace(front.t0, front.t1, 50)
    np.testing.assert_allclose(front.trajectory.body(t).p, rear.trajectory.body(t).p)
    assert len(rear.frame_times) < len(front.frame_times) / 2.9
    assert rear.cfg["disturbances"]["random_dropouts"] is None


def test_replayed_adds_newer_ones_again():
    v = [(1.0, 1.05, "a", 0), (1.05, 1.10, "b", 0), (1.02, 1.12, "late", 0), (1.10, 1.15, "c", 0)]
    got = twovio.replayed(v)
    assert [q[2] for q in got] == ["a", "b", "late", "b", "c"]
    assert [q[1] for q in got] == [1.05, 1.10, 1.12, 1.12, 1.15]


def test_wpilib_drops_newer_measurements_and_replaying_keeps_them():
    """A late measurement undoes the correction of a newer one, unless that is added again."""
    t = np.arange(0, 1, skid.DT)
    still, gyro, start = np.zeros((len(t) - 1, 1, 2)), np.zeros(len(t)), [0, 0, 0]
    std = np.array([1e-4, 1e-4, 1e-4])
    good, old = (0.50, 0.55, np.array([1.0, 0, 0]), std), (0.46, 0.56, np.array([0.0, 0, 0]), std)
    x = lambda v: skid.estimate(t, still, gyro, start, v)[-1, 0]
    assert x([good]) > 0.99
    assert x([good, old]) < 0.01
    assert x(twovio.replayed([good, old])) > 0.99


def test_unsure_poses_are_left_out_or_count_as_in_a_kalman_filter():
    v = [(1.0, 1.05, "a", np.array([0.02, 0.03, 0.01])), (1.1, 1.15, "b", np.array([0.02, 0.9, 0.01]))]
    assert [q[2] for q in twovio.sure(v)] == ["a"]
    t = np.arange(0, 1, skid.DT)
    std = np.array([0.3, 0.3, 0.3])
    seen = twovio.squared([(0.5, 0.55, np.array([1.0, 0, 0]), std)])
    x = skid.estimate(t, np.zeros((len(t) - 1, 1, 2)), np.zeros(len(t)), [0, 0, 0], seen)[-1, 0]
    np.testing.assert_allclose(x, 0.1**2 / (0.1**2 + 0.3**2), atol=1e-3)
