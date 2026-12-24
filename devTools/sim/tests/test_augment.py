import json

import numpy as np

from conftest import close_range_scenario
from frcsim import augment, fields, pipeline, validate


def _pretag(tmp_path, **over):
    cfg = close_range_scenario(field={"year": None}, render={"max_frames": 30}, **over)
    out = tmp_path / "src"
    pipeline.generate(cfg, out, log=lambda *_: None)
    (out / "sim" / "camera_poses.csv").unlink()  # behave like a real dataset: ground truth only
    return out


def test_insert_tags_validates_against_the_detector(tmp_path):
    src = _pretag(tmp_path, robot={"cameras": {"distortion": [-0.05, 0.01, 0, 0, 0]}})
    layout = tmp_path / "layout.json"
    layout.write_text(json.dumps(fields.field_layout_json(fields.load_field(2024))))
    before = (src / "mav0/cam0/data.csv").read_text()
    dst = tmp_path / "dst"
    augment.insert_tags(src, dst, layout, log=lambda *_: None)
    assert not (src / "field.json").exists()  # source untouched
    first = before.splitlines()[1].split(",")[1]
    assert (src / "mav0/cam0/data" / first).read_bytes() != (dst / "mav0/cam0/data" / first).read_bytes()
    rep = validate.validate(dst, log=lambda *_: None)
    assert rep["detections"] >= 20
    assert validate.passes(rep, mean_px=0.6, p95_px=1.2), rep["corner_error_px"]


def test_augment_imu_adds_vibration_and_keeps_source(tmp_path):
    src = _pretag(tmp_path, robot={"imu": {"preset": "ideal"}})
    a0 = np.loadtxt(src / "mav0/imu0/data.csv", delimiter=",", comments="#")
    dst = tmp_path / "dst"
    augment.augment_imu(src, dst, vibration="swerve", scale=1.0, seed=1, shock_rate_hz=1.0, log=lambda *_: None)
    a1 = np.loadtxt(dst / "mav0/imu0/data.csv", delimiter=",", comments="#")
    assert np.array_equal(a0, np.loadtxt(src / "mav0/imu0/data.csv", delimiter=",", comments="#"))
    assert a1.shape == a0.shape and np.array_equal(a1[:, 0], a0[:, 0])
    assert np.std(a1[:, 6] - a0[:, 6]) > 0.05
    meta = json.loads((dst / "photonvision.json").read_text())
    assert meta["augmentations"][0]["shocks"]


def test_augment_photometric_is_reproducible(tmp_path):
    src = _pretag(tmp_path)
    kw = dict(seed=3, gain=0.5, noise_e=20, flicker_depth=0.3, obstruction=0.1, log=lambda *_: None)
    augment.augment_photometric(src, tmp_path / "a", **kw)
    augment.augment_photometric(src, tmp_path / "b", **kw)
    f = (src / "mav0/cam0/data.csv").read_text().splitlines()[5].split(",")[1]
    a = (tmp_path / "a/mav0/cam0/data" / f).read_bytes()
    assert a == (tmp_path / "b/mav0/cam0/data" / f).read_bytes()
    assert a != (src / "mav0/cam0/data" / f).read_bytes()


def test_inserted_tags_blur_over_the_camera_under_tests_exposure(tmp_path):
    src = _pretag(tmp_path)
    layout = tmp_path / "layout.json"
    layout.write_text(json.dumps(fields.field_layout_json(fields.load_field(2024))))
    quiet = dict(log=lambda *_: None)
    augment.insert_tags(src, tmp_path / "sharp", layout, exposure_s=0.0, **quiet)
    augment.insert_tags(src, tmp_path / "blur", layout, exposure_s=0.03, sensor="ov9281", **quiet)
    meta = json.loads((tmp_path / "blur/photonvision.json").read_text())
    assert meta["augmentations"][-1]["tag_exposure_s"] == 0.03
    rows = [r for r in (src / "mav0/cam0/data.csv").read_text().splitlines() if r and not r.startswith("#")]
    import cv2

    sharp_grad = blur_grad = 0.0
    for r in rows[10:20]:
        f = r.split(",")[1]
        o = cv2.imread(str(src / "mav0/cam0/data" / f), 0).astype(float)
        a = cv2.imread(str(tmp_path / "sharp/mav0/cam0/data" / f), 0).astype(float)
        b = cv2.imread(str(tmp_path / "blur/mav0/cam0/data" / f), 0).astype(float)
        tag = cv2.dilate(((a != o) | (b != o)).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        # Gradient energy: a blurred edge keeps its summed |gradient| but loses energy
        sharp_grad += (cv2.Sobel(a, cv2.CV_64F, 1, 0) ** 2 + cv2.Sobel(a, cv2.CV_64F, 0, 1) ** 2)[tag].sum()
        blur_grad += (cv2.Sobel(b, cv2.CV_64F, 1, 0) ** 2 + cv2.Sobel(b, cv2.CV_64F, 0, 1) ** 2)[tag].sum()
    assert blur_grad < 0.85 * sharp_grad  # the moving robot smears the tags' edges
    rep = validate.validate(tmp_path / "blur", **quiet)
    assert rep["detections"] >= 10


def test_tag_exposure_refuses_rolling_shutters():
    import pytest

    assert augment.tag_exposure() == 1e-3
    with pytest.raises(ValueError):
        augment.tag_exposure(1e-3, sensor="ov5647_rolling")
