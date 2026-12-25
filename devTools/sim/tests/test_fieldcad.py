"""FIRST field CAD: alignment fit, drawing materials, the CAD-mode manifest, and (with Isaac Sim and
the converted CAD present) a rendered CAD field that validates."""

import json

import numpy as np
import pytest

from frcsim import fieldcad, fields, manifest, pipeline, scenario, validate


def _rot(axis, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    i, j = [(1, 2), (2, 0), (0, 1)][axis]
    R = np.eye(3)
    R[i, i] = R[j, j] = c
    R[i, j], R[j, i] = -s, s
    return R


def test_fit_recovers_a_rigid_transform_from_cad_axes():
    field = fields.load_field(2024)
    Q = np.array([t.pose[:3, 3] for t in field.tags])
    ids = [t.id for t in field.tags]
    # CAD frame: Y up, origin at field center, units still meters here.
    R_true = _rot(0, 90) @ _rot(2, 7)
    t_true = np.array([8.27, 4.1, 0.0])
    P = (Q - t_true) @ R_true  # inverse of q = R p + t
    rng = np.random.default_rng(0)
    P = P + rng.normal(0, 0.0005, P.shape)
    order = rng.permutation(len(P))
    R, t, assign, res = fieldcad.fit(P[order], Q, [ids[i] for i in order], ids)
    assert np.allclose(R, R_true, atol=1e-3)
    assert np.allclose(t, t_true, atol=2e-3)
    assert [ids[a] for a in assign] == [ids[i] for i in order]
    assert res.max() < 0.003


def test_fit_breaks_a_symmetric_tie_with_the_cad_labels():
    # A point-symmetric layout fits equally well rotated 180 degrees about z; the labels decide.
    Q = np.array([[1.0, 1.0, 0.5], [2.0, 3.0, 1.0], [5.0, 2.0, 0.4]])
    Q = np.vstack([Q, Q * [-1, -1, 1]])
    ids = list(range(1, 7))
    for labels in (ids, [4, 5, 6, 1, 2, 3]):
        R, t, assign, res = fieldcad.fit(Q.copy(), Q, labels, ids)
        assert [ids[a] for a in assign] == labels
        assert res.max() < 1e-6


PAGE = (
    "    NOTES\n"
    "                                        MATERIAL/FINISH:          WHOLE WITHOUT THE WRITTEN\n"
    "                                        3/8\" Polycarbonate,       PERMISSION OF FIRST IS   C GE-24105\n"
    "                                        Clear                     PROHIBITED.\n"
)


def test_drawing_materials_are_read_from_the_title_block():
    other = PAGE.replace("GE-24105", "GE-24004").replace('3/8" Polycarbonate,  ', '1/2" Black HDPE      ')
    got = fieldcad.parse_drawing_materials(PAGE + "\f" + other + "\f no title block here")
    assert got == {"GE24105": "polycarbonate", "GE24004": "hdpe_black"}


def test_cad_manifest_replaces_procedural_field(monkeypatch, close_cfg):
    T = np.eye(4)
    T[:3, :3] *= 0.0254
    fake = {"usd": "C:/fake/field.usd", "default_prim": "/Field", "T_field_cad": T.tolist(), "hide": ["/Field/tag1"],
            "materials": {"/Field/body": "polycarbonate"}, "rms_m": 0.001, "max_m": 0.002}
    monkeypatch.setattr(fieldcad, "load", lambda year, variant=None, log=print: fake)
    plain = manifest.build(scenario.build(scenario.load(close_cfg(conditions={"clutter": 6}))))
    cad = manifest.build(scenario.build(scenario.load(close_cfg(conditions={"clutter": 6}, field={"cad": True}))))
    names = {o["name"] for o in cad["objects"]}
    assert cad["field"]["cad"]["usd"] == fake["usd"] and cad["field"]["cad"]["materials"] == fake["materials"]
    assert "wall_blue" in {o["name"] for o in plain["objects"]} and not {"wall_blue", "poly_north"} & names
    assert any(n.startswith("clutter") for n in {o["name"] for o in plain["objects"]})
    assert not any(n.startswith("clutter") for n in names)
    field = fields.load_field(2024)
    for t in field.tags:
        panel = next(o for o in cad["objects"] if o["name"] == f"tag{t.id}_panel")
        P = np.array(panel["T"]).reshape(4, 4)
        back = np.linalg.inv(t.pose) @ P[:, 3]  # panel center in the tag frame: behind the face
        assert back[0] < 0 and np.allclose(back[1:3], 0, atol=1e-9)
        assert np.allclose(P[:3, :3], t.pose[:3, :3])
    assert cad["tags"] == plain["tags"]


def test_cad_field_needs_a_path_tracer(tmp_path, close_cfg):
    # Isaac references the CAD; Blender imports the cadbake'd copy. The OpenCV backend can't draw it.
    with pytest.raises(ValueError, match="only with --backend isaac or blender"):
        pipeline.generate(close_cfg(field={"cad": True}, render={"backend": "opencv"}), tmp_path / "ds", log=lambda *_: None)


@pytest.mark.isaac
@pytest.mark.parametrize("year", [2024, 2025])
def test_isaac_cad_field_validates(tmp_path, close_cfg, year):
    from frcsim.render.isaac_backend import find_isaac_python

    if not find_isaac_python():
        pytest.skip("Isaac Sim not found")
    if not (fieldcad.year_dir(year) / "field.usd").exists():
        pytest.skip(f"{year} field CAD not converted (frcsim field convert {year})")
    over = {"render": {"backend": "isaac", "max_frames": 4},
            "field": {"year": year, "variant": "welded" if year >= 2025 else None, "cad": True}}
    if year == 2025:  # in front of the blue reef
        over["robot"] = {"motion": {"segments": [{"waypoints": [[1.8, 3.8], [2.2, 4.0], [2.4, 4.2]]}],
                                    "heading": {"fixed_deg": 0}}}
    out = tmp_path / "ds"
    pipeline.generate(close_cfg(**over), out, log=lambda *_: None)
    rep = validate.validate(out, log=lambda *_: None)
    assert rep["detections"] >= 6
    for cam in rep["cams"].values():
        assert cam["spurious_detections"] == 0
    assert validate.passes(rep), rep["corner_error_px"]


@pytest.mark.skipif(not (fieldcad.year_dir(2022) / "field.usd").exists(), reason="2022 field CAD not converted")
def test_tagless_2022_cad_aligns_by_landmarks_with_blue_at_x0():
    """2022 had no AprilTags: the CAD is placed by WPILib's unofficial tags on its elements, and the
    point-symmetric fit is resolved by the alliance-named hangar parts (blue's end at x = 0)."""
    import numpy as np

    a = fieldcad.align(2022, log=lambda *x: None)
    assert a["ok"] and a["max_m"] <= fieldcad.MAX_LANDMARK_M
    T = np.array(a["T_field_cad"])
    spec = fields.load_field(2022)
    # The blue hangar (GE22150_blue parts, CAD x about -6 m) lands at the low-x end.
    blue = T @ np.array([-6.0 / 0.0254, 0.0, -2.6 / 0.0254, 1.0])
    assert blue[0] < spec.length / 2
