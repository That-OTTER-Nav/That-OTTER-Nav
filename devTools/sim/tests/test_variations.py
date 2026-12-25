"""Library variations: deterministic, physically valid, sourced; trace mirroring; lossless video."""

import copy
import json
import shutil
from pathlib import Path

import numpy as np
import pytest

from frcsim import scenario as sc
from frcsim import variations as V
from frcsim.motion import TeleopTrace

SCEN = Path(__file__).resolve().parents[1] / "scenarios"
TRACES = SCEN / "traces"


@pytest.fixture(scope="module")
def pool(tmp_path_factory):
    """A small pool: the repo's licensed auto trace for the ego robot, plus synthetic laps along
    the field's long edges (clear of the stage in any mirror) for the other robots."""
    d = tmp_path_factory.mktemp("pool")
    f = "rar1741_2024_columbus_q57_auto.csv"
    shutil.copy(TRACES / f, d / f)
    a = np.loadtxt(TRACES / f, delimiter=",", comments="#")
    traces = [{"file": f, "collection": "test", "license": "MIT", "phase": "auto", "distance_m": 20.0,
               "length_s": float(a[-1, 0]), "log": f, "t0": 0.0, "t1": float(a[-1, 0])}]
    t = np.arange(0, 40.0, 0.02)
    laps = [(1.2, 1.0), (7.0, 1.0), (1.2, 9.5), (7.0, 9.5), (2.4, 1.0), (5.8, 1.0), (2.4, 9.5), (5.8, 9.5)]
    for i, (y, x0) in enumerate(laps):
        x = x0 + 4.0 * (1 - np.cos(2 * np.pi * t / 20.0)) / 2  # stays on its own half
        yaw = np.where(np.sin(2 * np.pi * t / 20.0) >= 0, 0.0, np.pi)
        name = f"lap{i}.csv"
        np.savetxt(d / name, np.column_stack([t, x, np.full_like(t, y), yaw]), delimiter=",", fmt="%.4f",
                   header="synthetic lap\nColumns: t [s], x [m], y [m], yaw [rad]")
        for ph in ("auto", "teleop"):
            traces.append({"file": name, "collection": "test", "license": "none", "phase": ph,
                           "length_s": 40.0, "log": name, "t0": 0.0, "t1": 40.0, "distance_m": 16.0})
    periods = [{"collection": "test", "log": "x", "phase": ph, "t0": 0, "t1": 15, "speed_p95": v, "accel_p95": a}
               for ph in ("auto", "teleop") for v, a in [(2.5, 6.0), (3.4, 8.0), (1.5, 4.0)]]
    (d / "index.json").write_text(json.dumps({"traces": traces, "periods": periods}), encoding="utf-8")
    return V.TracePool(d / "index.json")


@pytest.mark.parametrize("name", ["spike_2024", "auto_trace_2024"])
def test_variation_deterministic_valid_and_sourced(pool, name):
    f = SCEN / f"{name}.yaml"
    s1, o1, i1 = V.variation(f, 3, pool)
    s2, o2, i2 = V.variation(f, 3, pool)
    assert (s1, o1) == (s2, o2)
    s3, o3, _ = V.variation(f, 4, pool)
    assert s3 != s1 and o3 != o1
    sim = sc.build(sc.load(f, seed=s1, overrides=o1))
    assert sc.clearance_problems(sim) == []
    assert len(sim.occluders) == V.OTHER_ROBOTS
    for key in ("imu", "other_robots", "impacts", "vibration_scale", "camera_mount", "lighting"):
        assert i1[key]["source"]
    assert ("ego_trace" in i1) == (sc.load(f)["robot"]["motion"]["type"] == "trace")


def test_variations_spread_over_real_values(pool):
    """Across variations the sampled values cover the pool, not a tuned subset."""
    f = SCEN / "spike_2024.yaml"
    speeds = {V.variation(f, k, pool)[2]["motion_limits"]["value"]["max_speed"] for k in range(24)}
    assert speeds == {2.5, 3.4, 1.5}
    devices = {V.variation(f, k, pool)[2]["imu"]["value"] for k in range(10)}
    assert len(devices) >= 3


def test_library_is_global_shutter_and_at_most_1280x800(pool):
    from frcsim.optics import camera_for

    pool = copy.deepcopy(pool)
    for t in pool.traces:
        t["distance_m"] = 1e3  # any trace will do: only the cameras matter here
    drawn = set()
    for f in sorted(SCEN.glob("*.yaml")):
        cfg = sc.load(f)
        if cfg.get("library") is False:
            continue
        for k in range(12):
            over, _ = V._draw(cfg, k, pool, V._rng(cfg, k), 5.0)
            cams = sc.load(f, overrides=over)["robot"]["cameras"]
            drawn.add((cams.get("cam1") or {}).get("sensor"))
            for i in (0, 1):
                c = camera_for(cams, i)
                assert c["shutter"]["type"] == "global" and not c["shutter"]["readout_ms"], (f.stem, k, i)
                assert c["resolution"][0] <= 1280 and c["resolution"][1] <= 800, (f.stem, k, i)
    assert {"lifecam_hd3000", "ar0234", "ov2311"} <= drawn  # still a mix of cameras


def test_trace_mirror():
    f = TRACES / "rar1741_2024_columbus_q57_auto.csv"
    L, W = 16.541, 8.211
    a = TeleopTrace.from_csv(f, smooth_s=0.0)
    b = TeleopTrace.from_csv(f, mirror="x", field_size=(L, W), smooth_s=0.0)
    c = TeleopTrace.from_csv(f, mirror="xy", field_size=(L, W), smooth_s=0.0)
    t = np.linspace(a.start_time + 1, a.end_time - 1, 50)
    pa, pb, pc = a.eval(t), b.eval(t), c.eval(t)
    np.testing.assert_allclose(pb.xy[:, 0], L - pa.xy[:, 0], atol=1e-6)
    np.testing.assert_allclose(pb.xy[:, 1], pa.xy[:, 1], atol=1e-6)
    np.testing.assert_allclose(pc.xy, [L, W] - pa.xy, atol=1e-6)
    # Mirrored heading: cos flips, sin stays (x mirror); both flip (180 deg rotation).
    np.testing.assert_allclose(np.cos(pb.yaw), -np.cos(pa.yaw), atol=1e-6)
    np.testing.assert_allclose(np.sin(pb.yaw), np.sin(pa.yaw), atol=1e-6)
    np.testing.assert_allclose(np.cos(pc.yaw), -np.cos(pa.yaw), atol=1e-6)


@pytest.mark.skipif(shutil.which("ffmpeg") is None, reason="ffmpeg not on PATH")
def test_video_pack_roundtrip(tmp_path):
    import cv2

    from frcsim import videostore

    rng = np.random.default_rng(0)
    cam = tmp_path / "mav0" / "cam0"
    (cam / "data").mkdir(parents=True)
    imgs = {}
    rows = ["#timestamp [ns],filename"]
    for k in range(7):
        t = 1_000_000_000 + k * 16_666_667
        img = rng.integers(0, 256, (48, 64), dtype=np.uint8)
        cv2.imwrite(str(cam / "data" / f"{t}.png"), img)
        imgs[f"{t}.png"] = img
        rows.append(f"{t},{t}.png")
    (cam / "data.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
    rep = videostore.pack(tmp_path, 60.0)
    assert rep["cam0"]["frames"] == 7 and not (cam / "data").exists()
    assert videostore.unpack(tmp_path) == 7
    for name, img in imgs.items():
        np.testing.assert_array_equal(cv2.imread(str(cam / "data" / name), cv2.IMREAD_UNCHANGED), img)


@pytest.mark.skipif(shutil.which("ffmpeg") is None, reason="ffmpeg not on PATH")
@pytest.mark.parametrize("color", [False, True])
def test_video_pack_seek_exact(tmp_path, color):
    """Mono and color both pack to lossless H.264 in data.mp4 (VLC draws FFV1's bgr0 with shifted
    channels); bit-exact, random access through imread returns the right frame, and unpack
    restores the PNGs with their original channel count."""
    import cv2

    from frcsim import videostore

    rng = np.random.default_rng(1)
    cam = tmp_path / "mav0" / "cam0"
    (cam / "data").mkdir(parents=True)
    imgs, rows = {}, ["#timestamp [ns],filename"]
    for k in range(12):
        t = 2_000_000_000 + k * 16_666_667
        img = rng.integers(0, 256, (48, 64, 3) if color else (48, 64), dtype=np.uint8)
        cv2.imwrite(str(cam / "data" / f"{t}.png"), img)
        imgs[f"{t}.png"] = img
        rows.append(f"{t},{t}.png")
    (cam / "data.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
    rep = videostore.pack(tmp_path, 60.0)
    assert rep["cam0"]["file"] == "data.mp4"
    names = list(imgs)
    for name in [names[9], names[2], names[11], names[0], names[5]]:  # out of order: forces seeks
        np.testing.assert_array_equal(videostore.imread(cam / "data" / name), imgs[name])
    videostore._READERS.clear()
    assert videostore.unpack(tmp_path) == 12
    for name, img in imgs.items():
        np.testing.assert_array_equal(cv2.imread(str(cam / "data" / name), cv2.IMREAD_UNCHANGED), img)


@pytest.mark.parametrize("name", ["auto_2022_rapidreact_tank", "auto_2023_chargedup_tank", "auto_2025_welded_coral"])
def test_a_varied_path_never_teleports(pool, name, monkeypatch):
    """Each segment starts where the last one ended, whatever the waypoint jitter."""
    # The pool's synthetic laps cross solid structure on some fields; other robots don't matter here.
    monkeypatch.setattr(V, "_place_others", lambda *a, **k: [])
    f = SCEN / f"{name}.yaml"
    for v in range(3):
        seed, over, _ = V.variation(f, v, pool)
        sim = sc.build(sc.load(f, seed=seed, overrides=over))
        t = np.arange(sim.t0, sim.t1, 0.005)
        e = sim.trajectory.planar.eval(t)
        step = np.diff(e.xy, axis=0) - (e.vxy[1:] + e.vxy[:-1]) / 2 * 0.005
        assert np.linalg.norm(step, axis=1).max() < 0.01
