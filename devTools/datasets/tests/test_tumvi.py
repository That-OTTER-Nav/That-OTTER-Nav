import io
import tarfile

import numpy as np
import pytest
import yaml
from vioconv import tumvi

CHAIN = """cam0:
  T_cam_imu:
  - [-1.0, 0.0, 0.0, 0.05]
  - [0.0, 0.0, -1.0, -0.05]
  - [0.0, -1.0, 0.0, -0.07]
  - [0.0, 0.0, 0.0, 1.0]
  camera_model: pinhole
  distortion_coeffs: [0.0035, 0.0007, -0.002, 0.0002]
  distortion_model: equidistant
  intrinsics: [190.98, 190.97, 254.93, 256.90]
  resolution: [512, 512]
  rostopic: /cam0/image_raw
cam1:
  T_cam_imu:
  - [-1.0, 0.0, 0.0, -0.05]
  - [0.0, 0.0, -1.0, -0.05]
  - [0.0, -1.0, 0.0, -0.07]
  - [0.0, 0.0, 0.0, 1.0]
  camera_model: pinhole
  distortion_coeffs: [0.0034, 0.0018, -0.0027, 0.0003]
  distortion_model: equidistant
  intrinsics: [190.44, 190.43, 252.60, 254.92]
  resolution: [512, 512]
  rostopic: /cam1/image_raw
"""
IMU_CFG = """rostopic: /imu0
update_rate: 200.0  # Hz
accelerometer_noise_density: 0.0028
accelerometer_random_walk:   0.00086
gyroscope_noise_density:     0.00016
gyroscope_random_walk:       0.000022
"""


def _fake_sequence(root, n=5):
    seq = root / "dataset-room1_512_16"
    mav = seq / "mav0"
    ts = [1520530308199447626 + k * 50_000_000 for k in range(n)]
    for c in ("cam0", "cam1"):
        (mav / c / "data").mkdir(parents=True)
        (mav / c / "data.csv").write_text(
            "#timestamp [ns],filename\n" + "".join(f"{t},{t}.png\n" for t in ts)
        )
        for t in ts:
            (mav / c / "data" / f"{t}.png").write_bytes(b"png")
    (mav / "imu0").mkdir()
    (mav / "imu0" / "data.csv").write_text(
        "#t\n"
        + "".join(
            f"{ts[0] + k * 5_000_000},0,0,0,0,0,9.81\n" for k in range(40 * (n - 1) + 1)
        )
    )
    (mav / "mocap0").mkdir()
    (mav / "mocap0" / "data.csv").write_text(
        "#t\n"
        + "".join(
            f"{ts[0] - 10_000_000 + k * 8_333_333},1,2,3,1,0,0,0\n" for k in range(30)
        )
    )
    (seq / "dso").mkdir()
    (seq / "dso" / "camchain.yaml").write_text(CHAIN)
    (seq / "dso" / "imu_config.yaml").write_text(IMU_CFG)
    return seq


def test_converts_with_sensor_yaml_from_the_camchain(tmp_path):
    seq = _fake_sequence(tmp_path)
    meta = tumvi.convert(seq, tmp_path / "out", log=lambda *_: None)
    mav = tmp_path / "out" / "mav0"
    cam0 = yaml.safe_load((mav / "cam0" / "sensor.yaml").read_text())
    T_BS = np.array(cam0["T_BS"]["data"]).reshape(4, 4)
    T_cam_imu = np.array(yaml.safe_load(CHAIN)["cam0"]["T_cam_imu"])
    np.testing.assert_allclose(T_BS @ T_cam_imu, np.eye(4), atol=1e-12)  # camera -> IMU
    assert cam0["distortion_model"] == "equidistant" and cam0["resolution"] == [
        512,
        512,
    ]
    imu = yaml.safe_load((mav / "imu0" / "sensor.yaml").read_text())
    assert (
        imu["gyroscope_noise_density"] == 0.00016
        and imu["accelerometer_random_walk"] == 0.00086
    )
    gt = (mav / "state_groundtruth_estimate0" / "data.csv").read_text()
    assert gt == (seq / "mav0" / "mocap0" / "data.csv").read_text()
    assert not (mav / "mocap0").exists()
    assert meta["sequence"] == "room1" and meta["source"] == "tum-vi"
    assert meta["stereo"]["baseline_m"] == pytest.approx(0.10)
    assert meta["conversion"]["gt_covers_frames"] == 1.0


def test_unpack_keeps_mav0_and_calibration_only(tmp_path):
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w") as t:
        for name in (
            "dataset-room1_512_16/mav0/cam0/data.csv",
            "dataset-room1_512_16/dso/camchain.yaml",
            "dataset-room1_512_16/dso/imu_config.yaml",
            "dataset-room1_512_16/dso/cam0/times.txt",
        ):
            info = tarfile.TarInfo(name)
            info.size = 1
            t.addfile(info, io.BytesIO(b"x"))
    (tmp_path / "s.tar").write_bytes(buf.getvalue())
    seq = tumvi.unpack(tmp_path / "s.tar", tmp_path / "raw")
    assert seq == tmp_path / "raw" / "dataset-room1_512_16"
    assert (seq / "mav0" / "cam0" / "data.csv").exists() and (
        seq / "dso" / "camchain.yaml"
    ).exists()
    assert not (seq / "dso" / "cam0").exists()


def test_unpack_refuses_paths_outside(tmp_path):
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w") as t:
        info = tarfile.TarInfo("dataset-x/mav0/../../../evil.txt")
        info.size = 1
        t.addfile(info, io.BytesIO(b"x"))
    (tmp_path / "s.tar").write_bytes(buf.getvalue())
    with pytest.raises(RuntimeError, match="unsafe"):
        tumvi.unpack(tmp_path / "s.tar", tmp_path / "raw")
