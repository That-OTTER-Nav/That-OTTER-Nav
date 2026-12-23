import json

import numpy as np
import pytest

from frcsim import robots, scenario


def test_axes_map_cad_up_and_forward_to_the_robot_frame():
    R = robots.axes("+y", "+z")  # most CAD: Y up
    assert np.allclose(R @ [0, 0, 1], [1, 0, 0]) and np.allclose(R @ [0, 1, 0], [0, 0, 1])
    assert np.isclose(np.linalg.det(R), 1.0)
    R = robots.axes("+z", "-x")
    assert np.allclose(R @ [-1, 0, 0], [1, 0, 0]) and np.allclose(R @ [0, 0, 1], [0, 0, 1])
    with pytest.raises(ValueError):
        robots.axes("+z", "-z")


def test_catalog_entries_are_complete():
    cat = robots.catalog()
    assert robots.enabled() and all(cat[k]["enabled"] for k in robots.enabled())
    for k, e in cat.items():
        assert len(e["size_m"]) == 3 and 0.5 < e["size_m"][0] < 1.5, k
        robots.axes(e["up"], e["forward"])
        for m in e.get("mechanisms") or []:
            assert m["type"] in ("pivot", "slide") and len(m["axis"]) == 3 and len(m["range"]) == 2, k


def test_joint_track_stays_in_range_and_moves_smoothly():
    t = np.arange(0, 20, 1 / 30)
    q = robots.joint_track(2, 7, t)
    assert q.shape == (len(t), 2) and q.min() >= 0 and q.max() <= 1
    assert np.abs(np.diff(q, axis=0)).max() < 0.15  # no jumps between frames
    assert np.ptp(q[:, 0]) > 0.1  # it moves
    assert np.allclose(q, robots.joint_track(2, 7, t))  # deterministic


def test_joint_motion_pivots_about_its_pivot_and_slides_along_its_axis():
    pivot = {"type": "pivot", "axis": [0, 1, 0], "range": [-90, 0], "pivot": [0.3, 0.0, 0.5]}
    M = robots.joint_motion(pivot, 0.0)  # -90 deg about +y
    assert np.allclose(M @ [0.3, 0.0, 0.5, 1], [0.3, 0.0, 0.5, 1])  # the pivot stays put
    assert np.allclose(M @ [0.8, 0.0, 0.5, 1], [0.3, 0.0, 1.0, 1])  # forward end swings up
    assert np.allclose(robots.joint_motion(pivot, 1.0), np.eye(4))
    slide = {"type": "slide", "axis": [0, 0, 1], "range": [0, 0.7]}
    assert np.allclose(robots.joint_motion(slide, 0.5)[:3, 3], [0, 0, 0.35])


@pytest.fixture
def fake_robot(tmp_path, monkeypatch):
    """A prepared robot without CAD: robot.usd placeholder and robot.place.json."""
    import cv2

    root = tmp_path / "robots"
    d = root / "kitbot_2026"
    d.mkdir(parents=True)
    (d / "robot.usd").write_text("#usda 1.0\n")
    place = {"key": "x", "name": "kitbot_2026", "usd": str(d / "robot.usd"), "default_prim": "/R", "T_robot_cad": np.eye(4).tolist(),
             "size_m": [0.9, 0.9, 0.6], "frame": [[-0.35, -0.35, 0], [0.35, 0.35, 0.3]], "bumpers": [],
             "bumper_box": [[-0.45, -0.45, 0.02], [0.45, 0.45, 0.15]], "bumpers_drawn": True, "polycarbonate": [],
             "mechanisms": [{"joint": "arm", "paths": ["/R/arm"], "type": "pivot", "axis": [0, 1, 0], "range": [-90, 0],
                             "pivot": [0, 0, 0.4]}],
             "sticker_spots": [{"center": [0.35, 0, 0.35], "normal": [1, 0, 0], "width": 0.3, "height": 0.2, "path": "/R/p"}]}
    (d / "robot.place.json").write_text(json.dumps(place))
    logos = tmp_path / "logos"
    logos.mkdir()
    cv2.imwrite(str(logos / "a.png"), np.full((40, 120, 3), 30, np.uint8))
    monkeypatch.setenv("FRCSIM_ROBOT_CAD", str(root))
    monkeypatch.setenv("FRCSIM_STICKER_LOGOS", str(logos))
    monkeypatch.setattr(robots, "prepare", lambda name, log=print: place)
    return place


def test_instance_draws_bumper_numbers_stickers_and_panels(fake_robot):
    inst = robots.instance("kitbot_2026", "blue", np.random.default_rng(3))
    assert inst["model"] == "kitbot_2026" and inst["alliance"] == "blue" and inst["fabric"] == list(robots.FABRIC["blue"])
    assert len(inst["numbers"]) == 4 and 1 <= inst["team"] < 10000
    assert robots.STICKERS_PER_ROBOT[0] <= len(inst["stickers"]) or len(inst["stickers"]) == 1 + len(inst["panels"])
    for s in inst["stickers"]:
        T = np.asarray(s["T"])
        w = np.linalg.norm(T[:3, 0])
        assert robots.STICKER_WIDTH_M[0] * 0.5 <= w <= robots.STICKER_WIDTH_M[1] and T[2, 3] > robots.BUMPER_HEIGHT[1]
    for n in inst["numbers"]:  # on the bumper's outside face, at its mid-height
        T = np.asarray(n["T"])
        assert np.isclose(T[2, 3], 0.085) and np.isclose(np.abs(T[:2, 3]).max(), 0.452)
    assert inst["joints"] == ["arm"]
    again = robots.instance("kitbot_2026", "blue", np.random.default_rng(3))
    assert again["team"] == inst["team"] and again["stickers"] == inst["stickers"]


def test_missing_model_falls_back_to_a_box(tmp_path, monkeypatch):
    monkeypatch.setenv("FRCSIM_ROBOT_CAD", str(tmp_path))
    assert robots.instance("kitbot_2026", "red", np.random.default_rng(0), log=lambda *a: None) == {"model": "kitbot_2026", "missing": True}


def test_scenario_robots_get_catalog_models_and_sizes():
    cfg = scenario.load("scenarios/teleop_2025_welded_reef.yaml")
    sim = scenario.build(cfg)
    cat = robots.catalog()
    assert sim.occluders and all(o.model in robots.enabled() for o in sim.occluders)
    for o in sim.occluders:
        assert list(o.size) == cat[o.model]["size_m"] and o.alliance in ("red", "blue")
    over = {"disturbances": {"occluders": {"random_robots": 2, "robots": [], "trace_robots": []}}}
    cfg2 = scenario.load("scenarios/teleop_2025_welded_reef.yaml", overrides=over)
    assert [o.model for o in scenario.build(cfg2).occluders] == [o.model for o in scenario.build(cfg2).occluders]


def test_mixed_stereo_pair_has_a_mono_and_a_color_camera(tmp_path, close_cfg):
    """cam1_sensor: the OV9281 (mono) beside its color twin, the OV9782; same geometry."""
    import cv2

    from frcsim import pipeline

    cfg = close_cfg(render={"backend": "opencv", "max_frames": 3},
                    robot={"cameras": {"sensor": "ov9281", "cam1_sensor": "ov9782"}})
    out = tmp_path / "mixed"
    pipeline.generate(cfg, out, log=lambda *_: None)
    f0 = sorted((out / "mav0" / "cam0" / "data").glob("*.png"))[0]
    f1 = sorted((out / "mav0" / "cam1" / "data").glob("*.png"))[0]
    a = cv2.imread(str(f0), cv2.IMREAD_UNCHANGED)
    b = cv2.imread(str(f1), cv2.IMREAD_UNCHANGED)
    assert a.ndim == 2 and b.ndim == 3 and a.shape == b.shape[:2]
    meta = json.loads((out / "photonvision.json").read_text())
    cams = meta.get("cameras") or meta["simulation"]["cameras"]
    assert cams["sensor"] == "ov9281" and cams["color"] == "gray" and cams["cam1"]["sensor"] == "ov9782"
    assert cams["cam1"]["color"] == "color"


def test_camera_pool_entries_are_real_presets():
    from frcsim import optics, variations

    pre = optics.load_presets()
    assert 0 < variations.MATCHED_PAIR_SHARE < 1
    for sensor, lens in variations.CAMERA_POOL:
        assert sensor in pre["sensors"] and lens in pre["lenses"]


def test_heterogeneous_pair_has_its_own_geometry(tmp_path, close_cfg):
    """A LifeCam HD-3000 (720p color, rolling) beside an OV9281 (800p mono, global): each camera
    keeps its resolution, intrinsics and shutter, through the manifest to sensor.yaml."""
    import cv2
    import yaml

    from frcsim import manifest as mf
    from frcsim import pipeline, scenario

    cfg = close_cfg(render={"backend": "opencv", "max_frames": 2},
                    robot={"cameras": {"sensor": "ov9281", "lens": "standard_70",
                                       "cam1": {"sensor": "lifecam_hd3000", "lens": "lifecam"}}})
    sim = scenario.build(scenario.load(cfg))
    assert (sim.rig.model(0).width, sim.rig.model(0).height) == (1280, 800)
    assert (sim.rig.model(1).width, sim.rig.model(1).height) == (1280, 720)
    assert sim.rig.model(0).fx != sim.rig.model(1).fx
    man = mf.build(sim, {})
    assert man["shutters"][1]["rolling"] and not man["shutters"][0]["rolling"]
    sub = man["frames"][0]["sub"][0]
    assert sub["bands"][0] is None and len(sub["bands"][1]) == mf.ROLLING_BANDS
    out = tmp_path / "hetero"
    pipeline.generate(cfg, out, log=lambda *_: None)
    for i, (w, h, ndim) in enumerate([(1280, 800, 2), (1280, 720, 3)]):
        img = cv2.imread(str(sorted((out / "mav0" / f"cam{i}" / "data").glob("*.png"))[0]), cv2.IMREAD_UNCHANGED)
        assert img.shape[:2] == (h, w) and img.ndim == ndim
        sy = yaml.safe_load((out / "mav0" / f"cam{i}" / "sensor.yaml").read_text())
        assert sy["resolution"] == [w, h]
    meta = json.loads((out / "photonvision.json").read_text())["cameras"]
    assert meta["cam1"]["sensor"] == "lifecam_hd3000" and meta["cam1"]["shutter"]["type"] == "rolling"
