"""The simulation-library benchmark: tag poses, the two tag estimators, rectification, scoring."""

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from pvbench import simlib, tagfusion
from pvbench import traj as T
from pvbench.dataset import Dataset  # noqa: F401  puts devTools/sim on the path
from pvbench.modes import _chassis_to_body

from frcsim.camera import CameraModel  # isort: skip
from frcsim.fields import Tag  # isort: skip
from frcsim.validate import read_sensor_yaml  # isort: skip

SIZE = 0.1651
LENS = np.array([1.389, 0.5114, 0, 0, 0.0416, 1.489, 0.6002, 0.0552])
K = np.array([[950.0, 0, 639.5], [0, 950.0, 399.5], [0, 0, 1]])
CAM = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])  # camera axes of a robot facing +x


def _tag(i, y, z=1.2, x=3.0):
    M = np.eye(4)
    M[:3, :3] = Rotation.from_euler("z", 180, degrees=True).as_matrix()  # faces the robot
    M[:3, 3] = x, y, z
    return Tag(i, M).corners_world(SIZE)


@pytest.mark.parametrize("ids", [(1,), (1, 2)])
def test_tag_pose_through_a_rational_lens(ids):
    world = {1: _tag(1, 0.6), 2: _tag(2, -0.7)}
    T_WC = np.eye(4)
    T_WC[:3, :3] = Rotation.from_euler("z", 25, degrees=True).as_matrix() @ CAM
    T_WC[:3, 3] = 0.4, -0.3, 0.5
    m = CameraModel(1280, 800, 950.0, 950.0, 639.5, 399.5, LENS)
    dets = [(i, m.project(T_WC, world[i])[0]) for i in ids]
    X, C, n, _ = tagfusion.tag_pose(dets, world, SIZE, K, LENS)
    assert n == len(ids)
    np.testing.assert_allclose(X, T_WC, atol=2e-3)
    assert np.all(np.linalg.eigvalsh(C) > 0)
    # the covariance predicts the scatter of noisy corners
    rng = np.random.default_rng(0)
    if len(ids) == 2:
        E = [np.linalg.norm(tagfusion.tag_pose([(i, c + rng.normal(0, 0.3, c.shape)) for i, c in dets], world, SIZE,
                                               K, LENS)[0][:3, 3] - T_WC[:3, 3]) for _ in range(200)]
        want = 0.3 / tagfusion.SIGMA_PX * np.sqrt(np.trace(C[3:, 3:]))
        assert 0.6 < np.sqrt(np.mean(np.square(E))) / want < 1.6


def test_wheel_estimator_matches_wpilib():
    est = pytest.importorskip("wpimath.estimator")
    from wpimath.geometry import Pose2d, Rotation2d
    from wpimath.kinematics import DifferentialDriveKinematics

    k = DifferentialDriveKinematics(0.6)
    e = est.DifferentialDrivePoseEstimator(k, Rotation2d(0), 0, 0, Pose2d(1, 2, 0), (0.1,) * 3, (0.5, 0.5, 1.0))
    t = np.arange(0, 2, 0.02)
    v, w = 1.5, 0.8
    od = np.column_stack([1e9 * t, 0 * t, 0 * t, 0 * t, 0 * t + v, 0 * t, 0 * t + w])
    z = Pose2d(2.0, 2.4, 0.6)
    for i, ti in enumerate(t):
        d = v * ti
        e.updateWithTime(ti, Rotation2d(w * ti), d - w * ti * 0.3, d + w * ti * 0.3)
        if i == 50:
            e.addVisionMeasurement(z, ti, (0.5, 0.5, 1.0))
    got = tagfusion.fuse_wheels(od, np.column_stack([1e9 * t, w * t]), [(t[50], (2.0, 2.4, 0.6), 2, 0.0)], (1, 2, 0))[1]
    p = e.getEstimatedPosition()
    np.testing.assert_allclose(got[-1], [p.X(), p.Y(), p.rotation().radians()], atol=1e-3)


def test_imu_filter_follows_a_circle_and_recovers_from_a_gap():
    t = np.arange(0, 12, 0.005)
    w, r = 0.8, 1.5
    yaw = w * t
    p = np.column_stack([r * np.sin(yaw), r * (1 - np.cos(yaw)), 0 * t])
    imu = np.column_stack([1e9 * t, 0 * t, 0 * t, 0 * t + w, 0 * t, 0 * t + r * w * w, 0 * t + 9.80665])
    imu[:, 3] += 0.01  # gyro bias

    def pose(i):
        X = np.eye(4)
        X[:3, :3], X[:3, 3] = Rotation.from_euler("z", yaw[i]).as_matrix(), p[i]
        return X

    C = np.diag([1e-4] * 3 + [1e-4] * 3)
    meas = [(t[i], pose(i), C) for i in range(0, len(t), 7) if not 6 < t[i] < 7]
    est, used = tagfusion.fuse_imu(imu, (1e-4, 1e-5, 1e-3, 1e-4), meas, pose(0), 0.0)
    e = np.linalg.norm(est.p - p, axis=1)
    assert used == len(meas)
    assert e[t > 3].max() < 0.1 and e[-1] < 0.01


def test_rectified_pair_of_unequal_cameras_is_row_aligned():
    m0 = CameraModel(1280, 800, 950.0, 950.0, 639.5, 399.5, LENS)
    m1 = CameraModel(984, 800, 700.0, 700.0, 490.0, 402.0, np.zeros(8))
    T0, T1 = np.eye(4), np.eye(4)
    T0[:3, :3], T0[:3, 3] = CAM, (0.3, 0.05, 0.4)
    T1[:3, :3] = Rotation.from_euler("zy", [2, 1], degrees=True).as_matrix() @ CAM
    T1[:3, 3] = 0.3, -0.06, 0.4
    Kr, size, maps, poses = simlib.rectify_pair(m0, T0, m1, T1)
    X = np.array([3.0, 0.2, 0.7, 1.0])
    uv = []
    for m, TB, TR, mp in ((m0, T0, poses[0], maps[0]), (m1, T1, poses[1], maps[1])):
        x = np.linalg.inv(TR) @ X
        q = (Kr @ x[:3] / x[2])[:2]
        uv.append(q)
        # the map sends that rectified pixel to where the real lens sees the point
        f = cv2.convertMaps(*mp, cv2.CV_32FC1)
        i, j = np.round(q[::-1]).astype(int)
        raw = m.project(TB, X[None, :3])[0][0]
        assert np.hypot(f[0][i, j] - raw[0], f[1][i, j] - raw[1]) < 1.5
        assert min(f[0].min(), f[1].min()) > -0.6 and f[0].max() < m.width - 0.4 and f[1].max() < m.height - 0.4
    assert abs(uv[0][1] - uv[1][1]) < 1e-6 and uv[0][0] > uv[1][0]
    np.testing.assert_allclose(poses[0][:3, :3], poses[1][:3, :3], atol=1e-9)


def test_a_teleport_ends_the_run(tmp_path):
    t = np.arange(0, 10, 0.005)
    x = np.where(t < 4, 0.0, 0.3)
    g = np.zeros((len(t), 17))
    g[:, 0], g[:, 1], g[:, 4] = 1e9 * t, x, 1
    d = tmp_path / "mav0" / "state_groundtruth_estimate0"
    d.mkdir(parents=True)
    np.savetxt(d / "data.csv", g, delimiter=",", fmt="%.9f")
    lo, hi = simlib.continuous_window(tmp_path)
    assert lo == 0 and hi == pytest.approx(3.995)


def test_detections_from_another_window_are_not_reused(tmp_path):
    g = tmp_path / "mav0" / "state_groundtruth_estimate0"
    g.mkdir(parents=True)
    rows = np.zeros((50, 17))
    rows[:, 0] = np.arange(50) * 1e7
    np.savetxt(g / "data.csv", rows, delimiter=",", header="t")
    d = np.zeros((0, 11))
    path = tmp_path / "tags.npz"
    assert not simlib.detections_current(path, tmp_path)
    np.savez_compressed(path, d=d)  # written before the window was recorded
    assert not simlib.detections_current(path, tmp_path)
    np.savez_compressed(path, d=d, window=(0.2, 0.4))
    assert not simlib.detections_current(path, tmp_path)
    np.savez_compressed(path, d=d, window=simlib.continuous_window(tmp_path))
    assert simlib.detections_current(path, tmp_path)


def _camera(tmp_path):
    for c in (0, 1):
        d = tmp_path / "mav0" / f"cam{c}"
        d.mkdir(parents=True)
        T = np.eye(4)
        T[0, 3] = 0.2 * c
        (d / "sensor.yaml").write_text(simlib._camera_yaml(np.array([[700.0, 0, 640], [0, 700, 400], [0, 0, 1]]), (1280, 800), T, 60))


def test_a_replayed_window_is_cut_where_the_robot_starts_and_stops_dead(tmp_path, monkeypatch):
    from frcsim.imudevices import SpeedJumps

    jumps = SpeedJumps.__new__(SpeedJumps)
    jumps.jumps = [(1.5, np.array([1.1, 0])), (3.0, np.array([2.0, 0])), (5.5, np.array([0, -0.4])), (5.6, np.array([0.05, 0]))]
    sim = type("Sim", (), {"t0": 1.0, "t1": 6.0, "trajectory": type("T", (), {"disturbances": [jumps]})})
    monkeypatch.setattr(simlib, "_motion", lambda src: sim)
    (tmp_path / "sim").mkdir()
    (tmp_path / "sim" / "scenario.yaml").write_text("")
    assert simlib._driven(tmp_path) == pytest.approx((1.55, 5.45))
    jumps.jumps = jumps.jumps[1:2]
    assert simlib._driven(tmp_path) == (-np.inf, np.inf)


def test_calibration_error_is_small_and_repeatable(tmp_path):
    _camera(tmp_path)
    (m0, T0), (m1, T1) = simlib.calibration(tmp_path)
    assert 0 < abs(m0.fx - 700) < 700 * 5 * simlib.FOCAL_ERROR and 0 < abs(m0.cx - 640) < 5 * simlib.CENTER_ERROR_PX
    np.testing.assert_array_equal(T0, np.eye(4))  # the first camera defines the pair
    angle = np.degrees(Rotation.from_matrix(T1[:3, :3]).magnitude())
    assert 0 < angle < 9 * simlib.STEREO_ERROR_DEG and T1[0, 3] == 0.2
    true = [read_sensor_yaml(tmp_path / "mav0" / f"cam{c}" / "sensor.yaml") for c in (0, 1)]
    assert abs(simlib.pair_error(true, true)) < 1e-3
    again = simlib.calibration(tmp_path)
    assert again[1][0].cx == m1.cx and np.array_equal(again[1][1], T1)

def test_pairs_are_off_by_the_expected_calibration_error(tmp_path):
    errors = []
    for k in range(200):
        d = tmp_path / f"s{k}" / "v00"
        _camera(d)
        true = [read_sensor_yaml(d / "mav0" / f"cam{c}" / "sensor.yaml") for c in (0, 1)]
        errors.append(simlib.pair_error(true, simlib.calibration(d)))
    size = np.abs(errors)
    assert size.mean() == pytest.approx(simlib.PAIR_ERROR_PX[0], abs=0.06)
    assert size.std() == pytest.approx(simlib.PAIR_ERROR_PX[1], abs=0.05)
    assert 70 < np.sum(np.array(errors) > 0) < 130  # too near as often as too far


def test_scoring(tmp_path):
    t = np.arange(0, 10, 0.01)
    q = Rotation.from_euler("z", 0.2 * t[:, None]).as_quat()[:, [3, 0, 1, 2]]
    gt = T.Trajectory(t, np.column_stack([t, np.sin(t), 0 * t]), q)
    R = Rotation.from_euler("z", 1.0).as_matrix()
    moved = T.Trajectory(t, gt.p @ R.T + 5, Rotation.from_matrix(R @ gt.R).as_quat()[:, [3, 0, 1, 2]])
    simlib.write_tum(moved, tmp_path / "a.txt")
    s = simlib.score_file(tmp_path / "a.txt", gt, t[::2], False, (0, 10))
    assert s["coverage"] == 1 and s["ate_m"] < 1e-4 and s["field_rmse_m"] < 1e-4
    assert simlib.score_file(tmp_path / "a.txt", gt, t[::2], True, (0, 10))["field_rmse_m"] > 3
    assert simlib.score_file(tmp_path / "none.txt", gt, t, False, (0, 10))["coverage"] == 0


def test_vio_is_told_the_start_of_the_others(monkeypatch):
    monkeypatch.setattr(simlib, "start_heading_error", lambda src: np.radians(-1.5))
    assert simlib.told_start("match") == ["--placed-start", "0,-1.500000"]


def test_tag_systems_are_scored_from_the_first_fix(tmp_path):
    w = (1.0, 9.0)
    assert simlib.first_fix(tmp_path, "pigeon2", w) == 1.0  # not run
    (tmp_path / "vio_tags").mkdir()
    f = tmp_path / "vio_tags" / "pigeon2.txt"
    f.write_text("")
    assert simlib.first_fix(tmp_path, "pigeon2", w) == 9.0  # never placed
    simlib.write_tum(T.Trajectory(np.array([2.5, 2.6]), np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1))), f)
    assert simlib.first_fix(tmp_path, "pigeon2", w) == pytest.approx(2.5)


def test_chassis_pose_facing_backward():
    class D:
        def T_body_chassis(self):
            return np.eye(4)

    tr = _chassis_to_body(D(), np.zeros(1), np.zeros(1), np.zeros(1), np.array([np.pi]))
    np.testing.assert_allclose(tr.R[0], np.diag([-1, -1, 1]), atol=1e-9)


def test_tables_keep_the_drawn_imu_and_count_lost_runs():
    base = {"scenario": "s", "sim": "s/v00", "drawn_imu": "pigeon2", "path_m": 1, "duration_s": 2}
    rows = [{**base, "system": "vio", "imu": "pigeon2", "coverage": 1.0, "ate_m": 0.1},
            {**base, "system": "vio", "imu": "systemcore", "coverage": 1.0, "ate_m": 2.0},
            {**base, "system": "vo", "imu": "none", "coverage": 0.4, "ate_m": 0.1},
            {**base, "system": "vio", "imu": "adxrs450", "drawn_imu": "adxrs450", "coverage": 0.0}]
    a, d = simlib.tables(rows)
    assert [(r["system"], r["lost"]) for r in a] == [("Ours (VIO), both corrections off", 0), ("Ours (VO)", 1)]
    assert [r["lost"] for r in d] == [0, 1, 1]


def test_known_yaw_gives_the_position_from_one_tag():
    world = {1: _tag(1, 0.6)}
    T_WC = np.eye(4)
    T_WC[:3, :3], T_WC[:3, 3] = CAM, (0.4, -0.3, 0.5)
    m = CameraModel(1280, 800, 950.0, 950.0, 639.5, 399.5, LENS)
    uv = m.project(T_WC, world[1])[0]
    c, C, n, d = tagfusion.tag_position([(1, uv)], world, K, LENS, T_WC[:3, :3])
    np.testing.assert_allclose(c, T_WC[:3, 3], atol=1e-3)
    # noise turns into far less sideways error than with a free rotation
    rng = np.random.default_rng(0)
    noisy = [uv + rng.normal(0, 0.5, uv.shape) for _ in range(100)]
    e = [np.linalg.norm(tagfusion.tag_position([(1, x)], world, K, LENS, T_WC[:3, :3])[0] - T_WC[:3, 3]) for x in noisy]
    assert 0.5 < np.sqrt(np.mean(np.square(e))) / np.sqrt(np.trace(C)) < 1.6


def test_yaw_is_corrected_only_on_consistent_disagreement():
    t = np.arange(0, 5, 0.02)
    rng = np.random.default_rng(0)
    run = lambda d, sigma=0.0: [y.observe(a, b, 0.0, sigma) for a, b in zip(t, np.radians(d))] and y
    y = tagfusion.YawTrust()
    assert not run(rng.normal(0, 2, len(t))).corrections  # noise about zero
    y = tagfusion.YawTrust()
    assert not run(np.where(np.arange(len(t)) % 10 == 0, 40.0, 0.2)).corrections  # flipped solutions
    y = tagfusion.YawTrust()
    assert not run(np.full(len(t), 8.0), sigma=0.1).corrections  # yaw too uncertain to count
    y = tagfusion.YawTrust()
    run(8 + rng.normal(0, 1, len(t)))
    assert len(y.corrections) == 1 and np.degrees(y.offset) == pytest.approx(8, abs=0.5)


def test_imu_filter_takes_positions_solved_with_its_own_rotation():
    """Still body, tags giving only a position: the filter holds the pose, and a turned start is
    pulled back because the solved position moves with the assumed rotation."""
    world = {1: _tag(1, 0.6)}
    m = CameraModel(1280, 800, 950.0, 950.0, 639.5, 399.5, LENS)
    T_WC = np.eye(4)
    T_WC[:3, :3], T_WC[:3, 3] = CAM, (0.4, -0.3, 0.5)
    uv = m.project(T_WC, world[1])[0]
    t = np.arange(0, 3, 0.005)
    imu = np.column_stack([np.round(t * 1e9), np.zeros((len(t), 3)), np.tile([0, 0, 9.80665], (len(t), 1))])
    # body = camera position, level

    def solve(R_WB):
        got = tagfusion.tag_position([(1, uv)], world, K, LENS, R_WB @ CAM)
        return None if got is None else (got[0], got[1])

    ms = [(x, solve, None) for x in np.arange(0.02, 3, 0.02)]
    noise = (1e-4, 1e-5, 1e-3, 1e-4)
    T0 = np.eye(4)
    T0[:3, 3] = T_WC[:3, 3]
    est, used = tagfusion.fuse_imu(imu, noise, ms, T0, 0.0)
    assert used == len(ms)
    np.testing.assert_allclose(est.p[-1], T0[:3, 3], atol=0.005)
    turned = T0.copy()
    turned[:3, :3] = tagfusion._Exp([0, 0, np.radians(1.0)])
    est, _ = tagfusion.fuse_imu(imu, noise, ms, turned, 0.0)
    assert abs(np.degrees(tagfusion._yaw(est.R[-1]))) < 1.01  # never made worse
    assert np.linalg.norm(est.p[-1] - T0[:3, 3]) < np.linalg.norm(solve(turned[:3, :3])[0] - T0[:3, 3]) + 0.005
