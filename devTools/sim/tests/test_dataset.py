import hashlib
import json

import numpy as np
import pytest
import yaml

from conftest import close_range_scenario
from frcsim import pipeline, scenario, validate


def _digest(root):
    h = hashlib.sha256()
    for p in sorted(root.rglob("*")):
        if p.is_file():
            h.update(p.relative_to(root).as_posix().encode())
            h.update(p.read_bytes())
    return h.hexdigest()


def test_layout_matches_format_md(tmp_path):
    out = tmp_path / "ds"
    pipeline.generate(close_range_scenario(), out, log=lambda *_: None)
    mav = out / "mav0"
    for d in ("cam0", "cam1", "imu0", "state_groundtruth_estimate0", "odometry0"):
        assert (mav / d / "data.csv").exists(), d
    meta = json.loads((out / "photonvision.json").read_text())
    assert meta["format"] == "photonvision-vio-dataset" and meta["seed"] == 7 and meta["field_year"] == 2024
    # Camera index: what EurocStereoReplay reads (timestamp,filename; files exist; same stamps).
    rows = [[ln.split(",") for ln in (mav / c / "data.csv").read_text().splitlines()[1:]] for c in ("cam0", "cam1")]
    assert [r[0] for r in rows[0]] == [r[0] for r in rows[1]]  # hardware-triggered pair
    for c, rr in zip(("cam0", "cam1"), rows):
        for ts, fn in rr:
            assert fn == f"{ts}.png" and (mav / c / "data" / fn).exists()
    s = yaml.safe_load((mav / "cam0" / "sensor.yaml").read_text())
    assert s["camera_model"] == "pinhole" and s["resolution"] == [1280, 800]
    assert len(s["intrinsics"]) == 4 and len(s["T_BS"]["data"]) == 16
    gt = np.loadtxt(mav / "state_groundtruth_estimate0" / "data.csv", delimiter=",", comments="#")
    assert gt.shape[1] == 17 and np.allclose(np.diff(gt[:, 0]), 5e6, atol=1)  # 200 Hz
    assert np.allclose(np.linalg.norm(gt[:, 4:8], axis=1), 1, atol=1e-6)
    imu_rows = np.loadtxt(mav / "imu0" / "data.csv", delimiter=",", comments="#")
    assert imu_rows.shape[1] == 7 and np.all(np.diff(imu_rows[:, 0]) > 0)


def test_same_seed_same_bytes_different_seed_differs(tmp_path):
    cfg = close_range_scenario(robot={"imu": {"preset": "pigeon2"}}, render={"max_frames": 4},
                               disturbances={"vibration": {"scale": 1.0}})
    a, b, c = tmp_path / "a", tmp_path / "b", tmp_path / "c"
    pipeline.generate(cfg, a, log=lambda *_: None)
    pipeline.generate(cfg, b, log=lambda *_: None)
    pipeline.generate(cfg, c, seed=8, log=lambda *_: None)
    assert _digest(a) == _digest(b)
    assert (a / "mav0/imu0/data.csv").read_bytes() != (c / "mav0/imu0/data.csv").read_bytes()


@pytest.mark.parametrize("distortion", [[0, 0, 0, 0, 0], [-0.12, 0.03, 0.0005, -0.0004, 0.0]])
def test_rendered_tags_match_ground_truth_projection(tmp_path, distortion):
    """End to end on the CPU renderer: detected corners match projections (sub-pixel), with and
    without lens distortion (exercises the padded render + remap path)."""
    cfg = close_range_scenario(robot={"cameras": {"distortion": distortion, "noise": {"read_noise_e": 2.0}}})
    out = tmp_path / "ds"
    pipeline.generate(cfg, out, log=lambda *_: None)
    rep = validate.validate(out, log=lambda *_: None)
    assert rep["detections"] >= 20
    for cam in rep["cams"].values():
        assert cam["missed_decodable_tag_views"] <= 0.1 * cam["decodable_tag_views"]
        assert np.all(np.abs(cam["mean_signed_error_px"]) < 0.15)  # no systematic offset
    # The detector fits straight lines to tag edges, which lens distortion bends, so distorted
    # images carry extra (unbiased) corner error; test_distortion_map_is_exact checks the remap.
    limits = (0.4, 0.8) if not any(distortion) else (0.65, 1.2)
    assert validate.passes(rep, *limits), rep["corner_error_px"]


def test_distortion_map_is_exact():
    """A spot rendered at a ray's undistorted pixel in the padded image lands where OpenCV's
    projectPoints puts that ray in the distorted output."""
    import cv2

    from frcsim.camera import CameraModel
    from frcsim.postprocess import DistortionMap

    m = CameraModel.from_hfov(1280, 800, 70, [-0.12, 0.03, 0.0005, -0.0004, 0.001])
    pad, margin = m.padded_for_distortion()
    dmap = DistortionMap(m, pad)
    rng = np.random.default_rng(0)
    for _ in range(12):
        x, y = rng.uniform(-0.6, 0.6), rng.uniform(-0.4, 0.4)
        target, _ = cv2.projectPoints(np.array([[x, y, 1.0]]), np.zeros(3), np.zeros(3), m.K, m.distortion)
        ux, uy = pad.fx * x + pad.cx, pad.fy * y + pad.cy
        yy, xx = np.mgrid[0:pad.height, 0:pad.width]
        img = np.exp(-((xx - ux) ** 2 + (yy - uy) ** 2) / (2 * 2.0**2)).astype(np.float32)
        out = dmap.apply(img)
        w = out / out.sum()
        oy, ox = np.mgrid[0:m.height, 0:m.width]
        c = np.array([(w * ox).sum(), (w * oy).sum()])
        assert np.linalg.norm(c - target.ravel()) < 0.05, (c, target.ravel())


def test_validation_catches_a_calibration_error(tmp_path):
    out = tmp_path / "ds"
    pipeline.generate(close_range_scenario(render={"max_frames": 10}), out, log=lambda *_: None)
    p = out / "mav0" / "cam0" / "sensor.yaml"
    s = p.read_text()
    fx = yaml.safe_load(s)["intrinsics"][0]
    p.write_text(s.replace(f"intrinsics: [{fx:.12g}", f"intrinsics: [{fx * 1.02:.12g}"))
    (out / "sim" / "camera_poses.csv").unlink()  # force the ground-truth path too
    rep = validate.validate(out, cams=(0,), log=lambda *_: None)
    assert not validate.passes(rep)


def test_ground_truth_interpolation_agrees_with_exact_poses(tmp_path):
    out = tmp_path / "ds"
    pipeline.generate(close_range_scenario(render={"max_frames": 15}), out, log=lambda *_: None)
    t = np.array([int(ln.split(",")[0]) for ln in (out / "mav0/cam0/data.csv").read_text().splitlines()[1:]])
    exact, _ = validate.camera_poses(out, 0, t)
    (out / "sim" / "camera_poses.csv").rename(out / "sim" / "x.csv")
    interp, src = validate.camera_poses(out, 0, t)
    assert src.startswith("ground")
    assert np.allclose(exact[:, :3, 3], interp[:, :3, 3], atol=1e-4)
    assert np.allclose(exact[:, :3, :3], interp[:, :3, :3], atol=1e-4)


def test_camera_poses_between_frame_times(tmp_path):
    # Simulated datasets list exact poses at frame times only; the ends of an exposure fall between.
    out = tmp_path / "ds"
    cfg = close_range_scenario(render={"max_frames": 15})
    pipeline.generate(cfg, out, log=lambda *_: None)
    sim = scenario.build(scenario.load(cfg))
    t = np.array([int(ln.split(",")[0]) for ln in (out / "mav0/cam0/data.csv").read_text().splitlines()[1:]])
    for cam in (0, 1):
        assert validate.camera_poses(out, cam, t)[1] == "exact"
        for dt in (-500_000, 500_000, 7_000_000):
            got, src = validate.camera_poses(out, cam, t + dt)
            assert src.startswith("ground")
            assert np.allclose(got, sim.T_world_cam(cam, (t + dt) * 1e-9), atol=1e-4)
        mixed, src = validate.camera_poses(out, cam, np.append(t, t[-1] + 500_000))
        assert src.startswith("ground") and len(mixed) == len(t) + 1


@pytest.mark.blender
def test_blender_render_validates(tmp_path):
    """GPU render of a few close-range frames (skipped without Blender)."""
    from frcsim.render.blender_backend import find_blender

    if not find_blender():
        pytest.skip("Blender not installed")
    cfg = close_range_scenario(render={"backend": "blender", "samples": 16, "max_frames": 6},
                               conditions={"clutter": 4, "crowd_density": 0.2})
    out = tmp_path / "ds"
    pipeline.generate(cfg, out, log=lambda *_: None)
    rep = validate.validate(out, log=lambda *_: None)
    assert rep["detections"] >= 6
    for cam in rep["cams"].values():
        assert cam["spurious_detections"] == 0
        assert np.all(np.abs(cam["mean_signed_error_px"]) < 0.2)
    assert validate.passes(rep), rep["corner_error_px"]


@pytest.mark.isaac
def test_isaac_shows_tags_behind_clear_panels(tmp_path, monkeypatch):
    """A clear sheet in front of a tag (2024 stage, 2022 terminals) must not hide it: RTX's default
    bounce limit drew everything behind one black."""
    from frcsim import manifest
    from frcsim.render.isaac_backend import find_isaac_python

    if not find_isaac_python():
        pytest.skip("Isaac Sim not installed")
    build = manifest.build

    def with_sheets(*args, **kw):
        man = build(*args, **kw)
        for t in man["tags"]:
            if t["id"] in (7, 8):
                T = np.array(t["T"]).reshape(4, 4)
                T[:3, 3] += 0.02 * T[:3, 0]
                man["objects"].append({"type": "box", "name": f"sheet{t['id']}", "T": T.reshape(-1).tolist(), "size": [0.006, 0.5, 0.5],
                                       "color": [0.9, 0.92, 0.95], "material": "glass"})
        return man

    monkeypatch.setattr(manifest, "build", with_sheets)
    out = tmp_path / "ds"
    pipeline.generate(close_range_scenario(render={"backend": "isaac", "max_frames": 3}), out, log=lambda *_: None)
    assert validate.validate(out, log=lambda *_: None)["detections"] >= 6


@pytest.mark.isaac
def test_isaac_render_validates(tmp_path):
    """RTX render of a few close-range frames through Isaac Sim (skipped without it)."""
    from frcsim.render.isaac_backend import find_isaac_python

    if not find_isaac_python():
        pytest.skip("Isaac Sim not installed")
    cfg = close_range_scenario(render={"backend": "isaac", "max_frames": 6},
                               conditions={"clutter": 4, "crowd_density": 0.2})
    out = tmp_path / "ds"
    pipeline.generate(cfg, out, log=lambda *_: None)
    rep = validate.validate(out, log=lambda *_: None)
    assert rep["detections"] >= 6
    for cam in rep["cams"].values():
        assert cam["spurious_detections"] == 0
        assert np.all(np.abs(cam["mean_signed_error_px"]) < 0.2)
    assert validate.passes(rep), rep["corner_error_px"]


def test_rolling_shutter_bands_follow_the_rows_times():
    """Isaac has no rolling shutter: a rolling camera renders in row bands, band b at its rows'
    time, readout * ((b + 0.5) / bands - 0.5) after the frame's center."""
    from frcsim import manifest as mf
    from frcsim import scenario

    cfg = close_range_scenario(robot={"cameras": {"shutter": {"type": "rolling", "readout_ms": 10.0}}})
    sim = scenario.build(scenario.load(cfg))
    man = mf.build(sim, {})
    k = len(sim.frame_times) // 2
    mid = min(man["frames"][k]["sub"], key=lambda s: abs(s["dt"]))
    bands = mid["bands"][0]
    assert len(bands) == mf.ROLLING_BANDS and man["shutters"][0]["bands"] == mf.ROLLING_BANDS
    t = sim.frame_times[k] + 0.010 * ((np.arange(mf.ROLLING_BANDS) + 0.5) / mf.ROLLING_BANDS - 0.5)
    want = sim.T_world_cam(0, t)
    for b, T in enumerate(bands):
        assert np.allclose(np.asarray(T).reshape(4, 4), want[b], atol=1e-6)
