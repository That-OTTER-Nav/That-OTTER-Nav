import json

import numpy as np
import pytest
from vioconv import penncosyvio as pc

CALIB = """cam0:
  camera_model: pinhole
  distortion_coeffs: [-0.02, 0.03, -0.002, -0.0001]
  distortion_model: radtan
  intrinsics: [447.3, 446.8, 369.8, 232.0]
  resolution: [752, 480]
cam1:
  T_cn_cnm1:
  - [1.0, 0.0, 0.0, -0.11]
  - [0.0, 1.0, 0.0, 0.0]
  - [0.0, 0.0, 1.0, 0.0]
  - [0.0, 0.0, 0.0, 1.0]
  camera_model: pinhole
  distortion_coeffs: [-0.03, 0.04, -0.006, 0.005]
  distortion_model: radtan
  intrinsics: [446.6, 446.0, 376.7, 227.8]
  resolution: [752, 480]
"""


def _rot(axis, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    i, j = [(1, 2), (2, 0), (0, 1)][axis]
    R = np.eye(3)
    R[i, i] = R[j, j] = c
    R[i, j], R[j, i] = -s, s
    return R


def _to_R(q):
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


@pytest.mark.parametrize(
    "R",
    [
        np.eye(3),
        _rot(0, 170),
        _rot(1, -100),
        _rot(2, 179.9),
        _rot(0, 30) @ _rot(2, 120),
    ],
)
def test_quaternion_round_trips(R):
    q = pc.quat_wxyz(R)
    assert q[0] >= 0 and np.isclose(np.linalg.norm(q), 1)
    np.testing.assert_allclose(_to_R(q), R, atol=1e-9)


def test_ground_truth_moves_the_rig_pose_to_the_imu():
    # Rig body B at the world origin, unrotated: the IMU sits where T_B_imu puts it
    row = np.r_[2.5, np.eye(4)[:3].ravel()]
    gt = pc.ground_truth(row)[0]
    T_B_imu = np.linalg.inv(pc._se3(pc.T_VI_B))
    assert gt[0] == 2_500_000_000 + pc.T_OFFSET_NS
    np.testing.assert_allclose(gt[1:4], T_B_imu[:3, 3], atol=1e-12)
    np.testing.assert_allclose(_to_R(gt[4:]), T_B_imu[:3, :3], atol=1e-9)
    # The IMU is ~13 cm from the GoPro C2 (the site's translations)
    assert 0.12 < np.linalg.norm(gt[1:4]) < 0.14


def test_extrinsics_chain_through_the_rig():
    T_c1_c0 = np.eye(4)
    T_c1_c0[0, 3] = -0.11
    T_imu_c0, T_imu_c1 = pc.body_extrinsics(T_c1_c0)
    # A rig-frame point seen by the left camera and by the IMU agrees
    p_B = np.array([0.3, -0.2, 2.0, 1.0])
    p_c0 = pc._se3(pc.T_VL_B) @ p_B
    p_imu = pc._se3(pc.T_VI_B) @ p_B
    np.testing.assert_allclose(T_imu_c0 @ p_c0, p_imu, atol=1e-9)
    # The right camera is 11 cm along the left camera's +x
    np.testing.assert_allclose(
        np.linalg.inv(T_imu_c0) @ T_imu_c1[:, 3], [0.11, 0, 0, 1], atol=1e-12
    )


def _fake_sequence(root, n=4):
    seq = root / "visensor" / "af"
    for side in ("left", "right"):
        d = seq / f"{side}_cam_frames"
        d.mkdir(parents=True)
        (d / "timestamps.txt").write_text(
            "".join(f"{0.05 * k:.6f}\n" for k in range(n))
        )
        for k in range(n):
            (d / f"frame_{k + 1:04d}.png").write_bytes(b"png")
    imu = [
        [0.005 * (k + 1), 0.1, -9.8, 1.0, 0.01, 0.02, 0.03] for k in range(40 * (n - 1))
    ]
    np.savetxt(seq / "imu.txt", imu)
    gt = [np.r_[0.02 + k / 30, np.eye(4)[:3].ravel()] for k in range(6)]
    np.savetxt(root / "pose.txt", gt)
    (root / "calib.yaml").write_text(CALIB)
    return seq


def test_converts_to_the_asl_layout(tmp_path):
    seq = _fake_sequence(tmp_path)
    meta = pc.convert(
        seq,
        tmp_path / "pose.txt",
        tmp_path / "calib.yaml",
        tmp_path / "out",
        log=lambda *_: None,
    )
    mav = tmp_path / "out" / "mav0"
    rows = (mav / "cam0" / "data.csv").read_text().splitlines()
    assert rows[1] == f"{pc.T_OFFSET_NS},frame_0001.png"
    assert rows[2] == f"{pc.T_OFFSET_NS + 50_000_000},frame_0002.png"
    assert (mav / "cam1" / "data" / "frame_0004.png").read_bytes() == b"png"
    imu = (mav / "imu0" / "data.csv").read_text().splitlines()[1].split(",")
    assert imu[0] == str(pc.T_OFFSET_NS + 5_000_000)
    assert [float(v) for v in imu[1:]] == [
        0.01,
        0.02,
        0.03,
        0.1,
        -9.8,
        1.0,
    ]  # gyro first, then accel
    gt = (mav / "state_groundtruth_estimate0" / "data.csv").read_text().splitlines()
    assert len(gt) == 7 and gt[1].startswith(f"{pc.T_OFFSET_NS + 20_000_000},")
    cam0 = (mav / "cam0" / "sensor.yaml").read_text()
    assert (
        "distortion_model: radial-tangential" in cam0 and "intrinsics: [447.3" in cam0
    )
    assert meta["stereo"]["baseline_m"] == pytest.approx(0.11)
    assert meta["conversion"]["frames"]["stereo_pairs"] == 4
    assert (
        json.loads((tmp_path / "out" / "photonvision.json").read_text())["source"]
        == "penncosyvio"
    )


def test_missing_frame_is_an_error(tmp_path):
    seq = _fake_sequence(tmp_path)
    (seq / "right_cam_frames" / "frame_0003.png").unlink()
    with pytest.raises(RuntimeError, match="frame_0003"):
        pc.convert(
            seq,
            tmp_path / "pose.txt",
            tmp_path / "calib.yaml",
            tmp_path / "out",
            log=lambda *_: None,
        )


def _quat_matrix(q):
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def test_tag_layout_keeps_the_maps_corners_in_detector_order(tmp_path):
    # Two rows in the site's format: a wall tag facing -x and one turned about a tilted axis
    rows = [
        [37, 163.5, 102472.49, 36164.52, 152.4, -1, 0, 0, 1.5707963268],
        [
            96,
            163.5,
            64224.30,
            26203.95,
            128.65,
            -0.8403717387,
            -0.3832592731,
            0.3832592731,
            1.7438371802,
        ],
    ]
    f = tmp_path / "tags.txt"
    f.write_text("\n".join("\t".join(str(v) for v in r) for r in rows))
    layout, size = pc.tag_layout(f)
    assert size == pytest.approx(0.1635)
    nodes = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]], float)
    wpilib = np.array([[0, -1, -1], [0, 1, -1], [0, 1, 1], [0, -1, 1]], float)
    for r, tag in zip(rows, layout["tags"]):
        a = np.array(r[5:8]) / np.linalg.norm(r[5:8])
        k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        R = np.eye(3) + np.sin(r[8]) * k + (1 - np.cos(r[8])) * (k @ k)
        center = np.array(r[2:5]) * 1e-3
        map_corners = (R @ nodes.T).T * size / 2 + center
        t, q = tag["pose"]["translation"], tag["pose"]["rotation"]["quaternion"]
        Rw = _quat_matrix([q["W"], q["X"], q["Y"], q["Z"]])
        got = (Rw @ wpilib.T).T * size / 2 + [t["x"], t["y"], t["z"]]
        assert tag["ID"] == r[0]
        np.testing.assert_allclose(got, map_corners[::-1], atol=1e-9)


def test_tag_layout_refuses_duplicate_ids(tmp_path):
    f = tmp_path / "tags.txt"
    f.write_text("5 163.5 0 0 0 1 0 0 0\n5 163.5 1 0 0 1 0 0 0\n")
    with pytest.raises(ValueError):
        pc.tag_layout(f)
