"""Mid-match camera faults: lens dust that lands during the run, and camera dropouts."""

import json

import cv2
import numpy as np

from frcsim import camfaults, pipeline, scenario, validate


def _frames(out, cam):
    return [int(ln.split(",")[0]) for ln in (out / "mav0" / cam / "data.csv").read_text().splitlines() if ln and ln[0] != "#"]


def test_random_dropouts_are_seeded_and_monocular(close_cfg):
    cfg = close_cfg(disturbances={"random_dropouts": {"rate_hz": 2.0, "duration_s": [0.1, 0.4]}})
    a = camfaults.dropouts(scenario.build(scenario.load(cfg)))
    b = camfaults.dropouts(scenario.build(scenario.load(cfg)))
    assert a == b and len(a) >= 2
    for g in a:
        for o in a:
            if o is not g and o["cam"] != g["cam"]:
                assert not (o["t0_s"] < g["t1_s"] and g["t0_s"] < o["t1_s"]), "both cameras dark at once"
    c = camfaults.dropouts(scenario.build(scenario.load(cfg, seed=99)))
    assert c != a


def test_dropout_removes_frames_from_one_camera(tmp_path, close_cfg):
    sim = scenario.build(scenario.load(close_cfg()))
    t0, t1 = sim.frame_times[3], sim.frame_times[7]
    out = tmp_path / "ds"
    pipeline.generate(close_cfg(render={"backend": "opencv"},
                                disturbances={"dropouts": [{"cam": "cam1", "t0_s": float(t0), "t1_s": float(t1)}]}),
                      out, log=lambda *_: None)
    f0, f1 = _frames(out, "cam0"), _frames(out, "cam1")
    assert len(f0) == len(sim.frame_times) and len(f1) == len(f0) - 4
    lost = sorted(set(f0) - set(f1))
    assert lost == [int(round(t * 1e9)) for t in sim.frame_times[3:7]]
    assert not (out / "mav0" / "cam1" / "data" / f"{lost[0]}.png").exists()
    meta = json.loads((out / "photonvision.json").read_text())
    assert meta["camera_dropouts"] == [{"cam": "cam1", "t0_ns": int(round(t0 * 1e9)), "t1_ns": int(round(t1 * 1e9))}]
    assert validate.passes(validate.validate(out, log=lambda *_: None))


def test_dust_lands_mid_run(tmp_path, close_cfg):
    sim = scenario.build(scenario.load(close_cfg()))
    t_on = float(sim.frame_times[5])
    xy = [300.0, 600.0]
    out = tmp_path / "ds"
    pipeline.generate(close_cfg(render={"backend": "opencv"}, conditions={"flicker": {"depth": 0.0}},
                                disturbances={"dust": [{"cam": "cam0", "t_s": t_on, "radius_px": 40, "opacity": 0.8, "xy_px": xy}]}),
                      out, log=lambda *_: None)
    f = _frames(out, "cam0")

    def patch(cam, t):
        img = cv2.imread(str(out / "mav0" / cam / "data" / f"{t}.png"), cv2.IMREAD_GRAYSCALE).astype(float)
        return img[580:620, 280:320].mean(), img[100:140, 1000:1040].mean()

    before, after = patch("cam0", f[4]), patch("cam0", f[6])
    assert (after[0] / before[0]) ** 2.2 < 0.55  # dimmed under the speck (linear light)
    assert abs(after[1] - before[1]) < 0.1 * before[1]  # elsewhere unchanged
    other = patch("cam1", f[6])
    assert abs(other[0] - patch("cam1", f[4])[0]) < 0.1 * other[0]  # the other lens is clean
    meta = json.loads((out / "photonvision.json").read_text())
    assert meta["lens_dust"][0]["cam"] == "cam0" and meta["lens_dust"][0]["t_ns"] == int(round(t_on * 1e9))
