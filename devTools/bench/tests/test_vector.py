import bz2
import struct

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from pvbench import vector


def record(data, **header):
    h = b"".join(struct.pack("<I", len(k) + 1 + len(v)) + k.encode() + b"=" + v for k, v in header.items())
    return struct.pack("<I", len(h)) + h + struct.pack("<I", len(data)) + data


def bag(path, pictures, claimed=None):
    out = b"#ROSBAG V2.0\n" + record(b" " * 10, op=b"\x03", chunk_count=struct.pack("<I", claimed or len(pictures)))
    for i, im in enumerate(pictures):
        message = struct.pack("<IIII", i, 5, 7 + i, 3) + b"cam" + struct.pack("<III", *im.shape, 5) + b"mono8"
        message += struct.pack("<BII", 0, im.shape[1], im.size) + im.tobytes()
        chunk = bz2.compress(record(b"about", op=b"\x07") + record(message, op=b"\x02"))
        out += record(chunk, op=b"\x05", compression=b"bz2") + record(b"\0" * 12, op=b"\x04")
    path.write_bytes(out)


def test_images_come_out_of_a_bag_as_they_went_in(tmp_path):
    pictures = [np.random.default_rng(i).integers(0, 255, (4, 6), np.uint8) for i in range(3)]
    bag(tmp_path / "a.bag", pictures)
    data = (tmp_path / "a.bag").read_bytes()
    got = [x for pos, n in vector.chunks(tmp_path / "a.bag") for x in vector.images(bz2.decompress(data[pos : pos + n]))]
    assert [t for t, _ in got] == [5_000_000_007, 5_000_000_008, 5_000_000_009]
    assert all((a == b).all() for (_, a), b in zip(got, pictures))


def test_an_incomplete_download_is_refused(tmp_path):
    bag(tmp_path / "a.bag", [np.zeros((4, 6), np.uint8)], claimed=2)
    with pytest.raises(ValueError, match="incomplete"):
        vector.chunks(tmp_path / "a.bag")


def drive(offset=0.0):
    """A truth at 10 Hz whose clock is off by `offset`, and the gyro of the same drive at 200 Hz."""
    ti = np.arange(0, 40, 0.005)
    gyro = np.column_stack([0 * ti, 0 * ti, np.cos(ti) + 0.81 * np.cos(2.7 * ti)])
    t = np.arange(1, 39, 0.1)
    p = np.column_stack([2 * t, np.sin(t), 0 * t])
    return t - offset, p, Rotation.from_euler("z", (np.sin(t) + 0.3 * np.sin(2.7 * t))[:, None]).as_quat(), ti, gyro


def test_the_gyro_shows_how_far_the_truths_clock_is_off():
    for offset in (0.0, 0.14, -0.05):
        t, _, q, ti, gyro = drive(offset)
        assert vector.clock_offset(t, q, ti, gyro) == pytest.approx(offset, abs=0.005)


def test_only_jumps_of_the_truth_are_left_out():
    t, p, *_ = drive()
    assert vector.steady(t, p).all()
    p[200:] += [0, 1.5, 0]
    bad = np.flatnonzero(~vector.steady(t, p))
    assert 199 in bad and 200 in bad and len(bad) <= 4


def write(path, t, p, q):
    path.write_text("#t\n" + "".join(f"{round(a * 1e9)},{b[0]},{b[1]},{b[2]},{c[3]},{c[0]},{c[1]},{c[2]}\n" for a, b, c in zip(t, p, q)))


def test_a_turned_and_shifted_copy_scores_zero(tmp_path):
    t, p, q, *_ = drive()
    gt = (t, p, q, np.ones(len(t), bool), 0.0)
    R = Rotation.from_euler("z", 0.7)
    for size, error in ((1.0, 0.0), (0.9, 1.0)):
        x = R.apply(p) * size + [3, 4, 5]
        f = tmp_path / "estimate.csv"
        write(f, t, x, (R * Rotation.from_quat(q)).as_quat())
        s = vector.score(f, gt)
        assert s["true_size"] == pytest.approx(1 / size, rel=1e-3)
        for k in ("ate_m", "ate_start_5s_m", "ate_start_30s_m", "rpe_0.1s_m", "rpe_1s_m"):
            assert (s[k] < 1e-6) == (error == 0.0), k


def test_a_bend_costs_more_when_only_the_start_is_aligned(tmp_path):
    t = np.arange(0, 40, 0.1)
    p = np.column_stack([2 * t, 0 * t, 0 * t])
    level = np.tile([0.0, 0, 0, 1], (len(t), 1))
    bent = p + np.column_stack([0 * t, 0.002 * t**2, 0 * t])
    write(tmp_path / "estimate.csv", t, bent, level)
    s = vector.score(tmp_path / "estimate.csv", (t, p, level, np.ones(len(t), bool), 0.0))
    assert s["ate_start_5s_m"] > s["ate_start_30s_m"] > s["ate_m"]
    assert s["rpe_1s_m"] == pytest.approx(10 * s["rpe_0.1s_m"], rel=0.05)


def test_the_truth_is_moved_from_the_lidar_to_the_imu():
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    T[:3, 3] = [0.1, 0, 0.2]  # the lidar, seen from the IMU
    imu = Rotation.from_euler("xyz", [0.1, 0.2, 0.3])
    p, q = vector.imu_poses((imu.apply(T[:3, 3]) + [1, 2, 3])[None], (imu * Rotation.from_matrix(T[:3, :3])).as_quat()[None], T)
    assert p[0] == pytest.approx([1, 2, 3])
    assert (Rotation.from_quat(q[0]) * imu.inv()).magnitude() < 1e-9
