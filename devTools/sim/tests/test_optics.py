"""Camera optics and sensors: lens projections and their OpenCV fit, presets, the color chain (Bayer
mosaic, noise, demosaic, white balance, color matrix), and rendered datasets that validate."""

import json

import cv2
import numpy as np
import pytest

from frcsim import manifest, optics, pipeline, scenario, validate
from frcsim.camera import CameraModel
from frcsim.postprocess import SensorModel, bayer_index


@pytest.mark.parametrize("name", sorted(optics.load_presets()["lenses"]))
def test_lens_presets_fit_and_keep_their_field_of_view(name):
    lens = optics.Lens.from_config(optics.load_presets()["lenses"][name])
    w, h = 1280, 800
    f, dist, err = optics.fit_lens(lens, w, h)
    assert err <= optics.FIT_TOLERANCE_PX
    assert dist.size in (5, 8)
    m = CameraModel(w, h, f, f, (w - 1) / 2, (h - 1) / 2, dist)
    # A ray at hfov/2 lands on the sensor edge, and every ray lands where the projection says.
    for theta in np.radians(np.linspace(1, lens.hfov_deg / 2, 12)):
        uv, _ = m.project(np.eye(4), np.array([[np.sin(theta), 0.0, np.cos(theta)]]))
        assert uv[0, 0] - m.cx == pytest.approx(f * lens.radius(theta), abs=0.03)
    uv, _ = m.project(np.eye(4), np.array([[np.tan(np.radians(lens.hfov_deg / 2)), 0.0, 1.0]]))
    assert uv[0, 0] - m.cx == pytest.approx(w / 2, abs=0.03)


def test_wide_lenses_need_the_rational_model():
    _, dist50, _ = optics.fit_lens(optics.Lens("equidistant", 50, blend=0.3), 1280, 800)
    _, dist120, err = optics.fit_lens(optics.Lens("equidistant", 120), 1280, 800)
    assert dist50.size == 5 and dist120.size == 8 and err < 0.02


def test_sensor_yaml_round_trips_rational_distortion(tmp_path):
    f, dist, _ = optics.fit_lens(optics.Lens("equidistant", 120), 1280, 800)
    m = CameraModel(1280, 800, f, f, 639.5, 399.5, dist)
    p = tmp_path / "sensor.yaml"
    p.write_text(m.sensor_yaml(np.eye(4), 60, "test"), encoding="utf-8")
    back, _ = validate.read_sensor_yaml(p)
    assert np.allclose(back.distortion, dist)
    pts = np.array([[1.5, 0.8, 1.0], [-0.3, 0.2, 1.0], [0.0, -0.9, 1.0]])
    assert np.allclose(back.project(np.eye(4), pts)[0], m.project(np.eye(4), pts)[0])


def test_presets_sit_between_defaults_and_the_scenario(close_cfg):
    cfg = scenario.load(close_cfg(robot={"cameras": {"sensor": "ov2311", "lens": "wide_100"}}))
    cc = cfg["robot"]["cameras"]
    assert cc["resolution"] == [984, 800] and cc["color"] == "gray" and cc["lens"]["hfov_deg"] == 100
    cfg = scenario.load(close_cfg(robot={"cameras": {"sensor": "ov2311", "resolution": [800, 650],
                                                      "lens": {"preset": "wide_100", "blur_px": [0, 0]}}}))
    cc = cfg["robot"]["cameras"]
    assert cc["resolution"] == [800, 650] and cc["lens"]["blur_px"] == [0, 0] and cc["lens"]["projection"] == "equidistant"
    with pytest.raises(ValueError, match="either lens"):
        scenario.load(close_cfg(robot={"cameras": {"lens": "wide_100", "hfov_deg": 90}}))
    with pytest.raises(ValueError, match="unknown camera sensor"):
        scenario.load(close_cfg(robot={"cameras": {"sensor": "nope"}}))


@pytest.mark.parametrize("sensor,size", [("ar0234", [1280, 800]), ("ov2311", [984, 800]), ("ov9281", [1280, 800]),
                                         ("lifecam_hd3000", [1280, 720])])
def test_output_is_at_most_1280x800_with_the_full_view(close_cfg, sensor, size):
    """Whatever the sensor offers, on either camera; scaling keeps the lens's field of view."""
    cams = {"sensor": sensor, "lens": "wide_100", "cam1": {"sensor": "ar0234", "lens": "standard_70"}}
    rig = scenario.build(scenario.load(close_cfg(robot={"cameras": cams}))).rig
    assert [rig.model(0).width, rig.model(0).height] == size
    assert (rig.model(1).width, rig.model(1).height) == (1280, 800)
    lens = optics.Lens.from_config(optics.load_presets()["lenses"]["wide_100"])
    assert size[0] / 2 / rig.model(0).fx == pytest.approx(lens.radius(np.radians(50)))


def _sensor(close_cfg, cams):
    sim = scenario.build(scenario.load(close_cfg(robot={"cameras": cams}, conditions={"flicker": {"depth": 0.0}})))
    return SensorModel(sim, manifest.build(sim), 0), sim


@pytest.mark.parametrize("cfa", ["RGGB", "BGGR", "GRBG", "GBRG"])
def test_color_chain_keeps_colors_for_every_bayer_order(close_cfg, cfa):
    sm, sim = _sensor(close_cfg, {"sensor": "ov9782", "cfa": cfa, "lens": "pinhole", "noise": {"read_noise_e": 0.0}})
    h, w = sim.rig.cam.height, sim.rig.cam.width
    img = np.zeros((h, w, 3), np.float32)
    img[:, : w // 3] = (0.02, 0.02, 0.5)  # BGR red
    img[:, w // 3: 2 * w // 3] = (0.02, 0.4, 0.02)  # green
    img[:, 2 * w // 3:] = (0.3, 0.3, 0.3)  # gray
    out = sm.process(img / sm.gain, 0, sim.frame_times[0]).astype(float)
    red, green, gray = (out[h // 2 - 50: h // 2 + 50, x - 50: x + 50].reshape(-1, 3).mean(0) for x in (w // 6, w // 2, 5 * w // 6))
    assert red[2] > 3 * red[1] and red[2] > 3 * red[0]
    assert green[1] > 3 * green[2] and green[1] > 3 * green[0]
    assert np.ptp(gray) < 0.03 * gray.mean()  # white balance + color matrix keep a neutral neutral
    assert bayer_index(cfa, 2, 2).ravel().tolist() == [{"B": 0, "G": 1, "R": 2}[c] for c in cfa]


def test_mono_sensor_writes_one_channel_and_color_writes_bgr(close_cfg):
    mono, sim = _sensor(close_cfg, {"sensor": "ov9281", "lens": "pinhole"})
    color, _ = _sensor(close_cfg, {"sensor": "ov9782", "lens": "pinhole"})
    img = np.full((sim.rig.cam.height, sim.rig.cam.width, 3), 0.2, np.float32)
    assert mono.process(img, 0, 0.0).ndim == 2
    assert color.process(img, 0, 0.0).shape[2] == 3
    # Same light, same exposure: the color sensor is darker by its green sensitivity.
    assert color.process(img, 0, 0.0).mean() < mono.process(img, 0, 0.0).mean()


@pytest.mark.parametrize("sensor,lens,near", [("ov9281", "standard_70", False), ("ov9782", "standard_70", False),
                                              ("ov9281", "fisheye_120", True), ("ov9782", "fisheye_120", True)])
def test_rendered_optics_validate(tmp_path, close_cfg, sensor, lens, near):
    over = {"robot": {"cameras": {"sensor": sensor, "lens": lens}}, "render": {"backend": "opencv", "max_frames": 6}}
    if near:  # wide lenses make tags small: drive closer
        over["robot"]["motion"] = {"segments": [{"waypoints": [[1.9, 5.0], [1.5, 5.5], [1.35, 5.8]]}]}
    out = tmp_path / "ds"
    pipeline.generate(close_cfg(**over), out, log=lambda *_: None)
    meta = json.loads((out / "photonvision.json").read_text())
    assert meta["cameras"]["sensor"] == sensor and meta["cameras"]["lens"]["preset"] == lens
    img = cv2.imread(str(next((out / "mav0" / "cam0" / "data").iterdir())), cv2.IMREAD_UNCHANGED)
    assert img.ndim == (3 if meta["cameras"]["color"] == "color" else 2)
    rep = validate.validate(out, log=lambda *_: None)
    assert rep["detections"] >= 12
    for cam in rep["cams"].values():
        assert cam["missed_decodable_tag_views"] == 0 and cam["spurious_detections"] == 0
    assert validate.passes(rep, mean_px=0.3, p95_px=0.5), rep["corner_error_px"]


def test_gamma_moves_blurred_corners_and_linearized_validation_does_not(tmp_path, close_cfg):
    """Blur in linear light, then a gamma curve: the 50% crossing of an edge moves toward the dark
    side, so a tag's corners land inward by about the blur size. Real cameras do this too; the
    default (linearized) validation measures geometry instead."""
    out = tmp_path / "ds"
    pipeline.generate(close_cfg(robot={"cameras": {"sensor": "ov9281", "lens": {"preset": "pinhole", "blur_px": [0.9, 0.9]}}},
                                render={"backend": "opencv", "max_frames": 6}), out, log=lambda *_: None)
    lin = validate.validate(out, log=lambda *_: None)
    raw = validate.validate(out, as_recorded=True, log=lambda *_: None)
    assert lin["linearized_gamma"] == 2.2 and raw["linearized_gamma"] == 1.0
    assert lin["corner_error_px"]["mean"] < 0.25
    assert raw["corner_error_px"]["mean"] > 0.6


@pytest.mark.isaac
def test_isaac_color_wide_lens_validates(tmp_path, close_cfg):
    from frcsim.render.isaac_backend import find_isaac_python

    if not find_isaac_python():
        pytest.skip("Isaac Sim not found")
    out = tmp_path / "ds"
    pipeline.generate(close_cfg(robot={"cameras": {"sensor": "ov9782", "lens": "wide_100"},
                                       "motion": {"segments": [{"waypoints": [[1.9, 5.0], [1.5, 5.5], [1.35, 5.8]]}]}},
                                render={"backend": "isaac", "max_frames": 4}), out, log=lambda *_: None)
    assert cv2.imread(str(next((out / "mav0" / "cam0" / "data").iterdir())), cv2.IMREAD_UNCHANGED).ndim == 3
    rep = validate.validate(out, log=lambda *_: None)
    assert rep["detections"] >= 6
    for cam in rep["cams"].values():
        assert cam["spurious_detections"] == 0
    assert validate.passes(rep), rep["corner_error_px"]
