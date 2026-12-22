"""Tags on real surfaces of a stereo dataset (plan item 4.4): placement from stereo depth, checked
against the simulator's true geometry, then insertion with stereo occlusion and validation."""

import json

import numpy as np
import pytest

from frcsim import augment, geometry as geo, pipeline, realtags, validate


def _nearest_face(p, boxes):
    best = (np.inf, None)
    for o in boxes:
        T = np.array(o["T"]).reshape(4, 4)
        s = np.array(o["size"]) / 2
        q = T[:3, :3].T @ (p - T[:3, 3])
        for ax in range(3):
            for sg in (-1, 1):
                out = sum(max(abs(q[a]) - s[a], 0) ** 2 for a in range(3) if a != ax)
                d = np.sqrt((q[ax] - sg * s[ax]) ** 2 + out)
                if d < best[0]:
                    n = np.zeros(3)
                    n[ax] = sg
                    best = (d, T[:3, :3] @ n)
    return best


def test_fit_plane_recovers_a_tilted_plane():
    rng = np.random.default_rng(0)
    n_true = np.array([0.2, -0.1, -1.0])
    n_true /= np.linalg.norm(n_true)
    u, v = np.meshgrid(np.linspace(-0.3, 0.3, 61), np.linspace(-0.3, 0.3, 61))
    a, b = np.cross(n_true, [1, 0, 0]), None
    a /= np.linalg.norm(a)
    b = np.cross(n_true, a)
    P = np.array([2.0, 0.1, 3.0]) + u[..., None] * a + v[..., None] * b
    P = P + rng.normal(0, 0.002, P.shape)
    P[::7, ::5] += n_true * 0.2  # outliers (another object's edge)
    c, n, rms = realtags._fit_plane(P, 30, 30, 30)
    assert np.degrees(np.arccos(abs(n @ n_true))) < 1.0 and rms < 0.004 and n @ c < 0


@pytest.mark.isaac
def test_tags_land_on_real_surfaces_and_validate(tmp_path, close_cfg):
    from frcsim.render.isaac_backend import find_isaac_python

    if not find_isaac_python():
        pytest.skip("Isaac Sim not found")
    src = tmp_path / "notag"
    cfg = close_cfg(field={"year": 2024, "tags": False}, render={"backend": "isaac", "max_frames": 30},
                    robot={"motion": {"segments": [{"waypoints": [[2.8, 1.6], [2.6, 3.5], [2.8, 5.5]]}],
                                      "heading": {"fixed_deg": 165}}, "cameras": {"fps": 10}},
                    conditions={"clutter": 4})
    pipeline.generate(cfg, src, log=lambda *_: None)
    layout = realtags.place_tags(src, n_tags=6, stride=4, log=lambda *_: None)
    assert len(layout["tags"]) >= 4
    boxes = [o for o in json.loads((src / "sim" / "manifest.json").read_text())["objects"] if o["type"] == "box"]
    for t in layout["tags"]:
        tr, q = t["pose"]["translation"], t["pose"]["rotation"]["quaternion"]
        p = np.array([tr["x"], tr["y"], tr["z"]])
        d, n = _nearest_face(p, boxes)
        R = geo.quat_to_matrix([q["W"], q["X"], q["Y"], q["Z"]])
        assert d < 0.01, f"tag {t['ID']} {d * 1000:.1f} mm off the surface"
        assert np.degrees(np.arccos(min(1.0, abs(R[:, 0] @ n)))) < 12
    lay = realtags.write_layout(layout, tmp_path / "layout.json")
    dst = tmp_path / "tagged"
    augment.insert_tags(src, dst, lay, occlusion=True, log=lambda *_: None)
    rep = validate.validate(dst, log=lambda *_: None)
    assert rep["detections"] >= 10
    for cam in rep["cams"].values():
        assert cam["spurious_detections"] == 0
    assert validate.passes(rep), rep["corner_error_px"]


def test_fit_plane_rejects_a_footprint_hanging_over_an_edge():
    # A board 2.5 cm in front of a wall covers 80% of the window: a robust fit finds the board, but
    # a tag there would hang off its edge.
    rng = np.random.default_rng(1)
    u, v = np.meshgrid(np.linspace(-0.2, 0.2, 61), np.linspace(-0.2, 0.2, 61))
    z = np.where(u < 0.12, 2.0, 2.025) + rng.normal(0, 0.002, u.shape)
    P = np.stack([u, v, z], -1)
    board = realtags._fit_plane(P, 30, 30, 30)
    assert board[2] < 0.004 and abs(board[0][2] - 2.0) < 0.002          # finds the board
    assert realtags._fit_plane(P, 30, 30, 30, min_inliers=0.95)[2] == 1.0
    flat = np.stack([u, v, np.full_like(u, 2.0)], -1)
    assert realtags._fit_plane(flat, 30, 30, 30, min_inliers=0.95)[2] < 0.001
