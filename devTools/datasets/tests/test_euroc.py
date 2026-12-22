import json
import zipfile

import numpy as np
import pytest

from vioconv import euroc

CAM_YAML = """%YAML:1.0
sensor_type: camera
comment: VI-Sensor cam{c}
T_BS:
  cols: 4
  rows: 4
  data: [1.0, 0.0, 0.0, {x}, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
rate_hz: 20
resolution: [752, 480]
camera_model: pinhole
intrinsics: [458.654, 457.296, 367.215, 248.375]
distortion_model: radial-tangential
distortion_coefficients: [-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05]
"""


def _fake_sequence(root, name="V1_01_easy", n=5):
    mav = root / name / "mav0"
    ts = [1403715273262142976 + k * 50_000_000 for k in range(n)]
    for c, x in (("cam0", -0.02), ("cam1", 0.09)):
        (mav / c / "data").mkdir(parents=True)
        (mav / c / "sensor.yaml").write_text(CAM_YAML.format(c=c[-1], x=x))
        (mav / c / "data.csv").write_text("#timestamp [ns],filename\n" + "".join(f"{t},{t}.png\n" for t in ts))
        for t in ts:
            (mav / c / "data" / f"{t}.png").write_bytes(b"png")
    (mav / "imu0").mkdir()
    imu = [ts[0] + k * 5_000_000 for k in range(4 * 10 * (n - 1) + 1)]
    (mav / "imu0" / "data.csv").write_text("#timestamp\n" + "".join(f"{t},0,0,0,0,0,9.81\n" for t in imu))
    (mav / "state_groundtruth_estimate0").mkdir()
    gt = [ts[1] + k * 5_000_000 for k in range(20)]
    (mav / "state_groundtruth_estimate0" / "data.csv").write_text(
        "#timestamp\n" + "".join(f"{t},1,2,3,1,0,0,0,0,0,0,0,0,0,0,0,0\n" for t in gt))
    return root / name


def test_convert_links_files_and_writes_metadata(tmp_path):
    seq = _fake_sequence(tmp_path / "raw")
    meta = euroc.convert(seq, tmp_path / "out", log=lambda *_: None)
    out = tmp_path / "out"
    assert (out / "mav0" / "cam1" / "data.csv").read_text() == (seq / "mav0" / "cam1" / "data.csv").read_text()
    assert len(list((out / "mav0" / "cam0" / "data").iterdir())) == 5
    m = json.loads((out / "photonvision.json").read_text())
    assert m == meta and m["source"] == "euroc" and m["cameras"]["gamma"] == 1.0
    assert m["stereo"]["baseline_m"] == pytest.approx(0.11)
    assert m["conversion"]["frames"]["stereo_pairs"] == 5
    assert m["conversion"]["camera_rate_hz"] == pytest.approx(20.0)
    assert m["conversion"]["imu_rate_hz"] == pytest.approx(200.0)
    assert 0 < m["conversion"]["gt_covers_frames"] < 1  # ground truth starts after the first frame


def test_missing_images_are_reported(tmp_path):
    seq = _fake_sequence(tmp_path / "raw")
    next((seq / "mav0" / "cam1" / "data").iterdir()).unlink()
    with pytest.raises(RuntimeError, match="missing"):
        euroc.convert(seq, tmp_path / "out", log=lambda *_: None)


def test_unpack_handles_nested_sequence_zips_and_rejects_traversal(tmp_path):
    seq = _fake_sequence(tmp_path / "src")
    inner = tmp_path / "V1_01_easy.zip"
    with zipfile.ZipFile(inner, "w") as z:
        for p in seq.rglob("*"):
            if p.is_file():
                z.write(p, p.relative_to(seq.parent))
    bundle = tmp_path / "bundle.zip"
    with zipfile.ZipFile(bundle, "w") as z:
        z.write(inner, "vicon_room1/V1_01_easy/V1_01_easy.zip")
    found = euroc.unpack(bundle, tmp_path / "raw", log=lambda *_: None)
    assert [p.name for p in found] == ["V1_01_easy"]
    bad = tmp_path / "bad.zip"
    with zipfile.ZipFile(bad, "w") as z:
        z.writestr("../evil.txt", "x")
    with pytest.raises(RuntimeError, match="unsafe"):
        euroc.unpack(bad, tmp_path / "raw2", log=lambda *_: None)


REAL = sorted((__import__("pathlib").Path(__file__).resolve().parents[1] / "data" / "euroc").rglob("V1_01_easy/mav0"))


@pytest.mark.skipif(not REAL, reason="EuRoC V1_01_easy not downloaded (python -m vioconv fetch euroc_vicon_room1)")
def test_real_v1_01_easy(tmp_path):
    meta = euroc.convert(REAL[0].parent, tmp_path / "v101", log=lambda *_: None)
    c = meta["conversion"]
    assert c["frames"]["stereo_pairs"] == 2912
    assert c["camera_rate_hz"] == pytest.approx(20.0, abs=0.05) and c["imu_rate_hz"] == pytest.approx(200.0, abs=0.5)
    assert c["gt_covers_frames"] > 0.95
    assert meta["stereo"]["baseline_m"] == pytest.approx(0.110, abs=0.002)
    assert meta["cameras"]["gamma"] == 1.0
