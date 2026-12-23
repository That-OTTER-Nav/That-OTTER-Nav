"""Field appearance from FIRST's photos and drawings: carpet texture, drawing materials, CAD colors."""

import numpy as np
import pytest

from frcsim import appearance, carpet, fieldcad


def test_carpet_matches_photo_contrast_at_every_scale():
    a = carpet.albedo(seed=3, n=2048)
    assert a.mean() == pytest.approx(carpet.MEAN_ALBEDO, rel=1e-3)
    got = carpet.contrast_by_scale(a)
    for mm, want in carpet.TARGET_CONTRAST.items():
        if mm <= 128:  # larger scales need a bigger patch than this test makes
            assert got[mm] == pytest.approx(want, rel=0.12), (mm, got[mm], want)
    # tileable: opposite edges continue each other as smoothly as neighbors inside do
    inside = np.abs(np.diff(a[:, :2], axis=1)).mean()
    across = np.abs(a[:, 0] - a[:, -1]).mean()
    assert across < 1.3 * inside


def test_carpet_texture_round_trips_through_srgb(tmp_path):
    import cv2

    info = carpet.write(tmp_path / "c.png", seed=1)
    img = cv2.imread(info["path"], cv2.IMREAD_UNCHANGED)
    assert img.dtype == np.uint8 and img.ndim == 2 and info["tile_m"] == pytest.approx(4.096)
    v = img.astype(np.float64) / 255
    lin = np.where(v <= 0.04045, v / 12.92, ((v + 0.055) / 1.055) ** 2.4)
    assert lin.mean() == pytest.approx(carpet.MEAN_ALBEDO, rel=0.03)


@pytest.mark.parametrize("cell,cls", [
    ('0.5" HDPE, Black Matte  Finish', "hdpe_black"),
    ("1/4\" HDPE, NATURAL", "hdpe_natural"),
    ('0.25" HDPE, Red Matte Finish', "alliance_red"),
    ('0.25" HDPE, Blue Matte  Finish', "alliance_blue"),
    ('1/2" HDPE Matte Finish', "hdpe"),
    ("1-7/ 16\" 6061 COMPETITION ALUMI NUM ROUND STOCK", "aluminum"),  # 2026 OCR
    ("0.188IN PLATE, LOW CARBON STE EL", "steel"),
    ("DRIVER STATION ACRYLIC CLEAR", "polycarbonate"),
    ("TRENCH FIXED RISER ASSY", None),
    ("6061 ALUMINUM WITH POLYCARBONATE WINDOW", None),  # ambiguous: left to the CAD's color
])
def test_drawing_material_classes(cell, cls):
    assert fieldcad.material_class(cell) == cls
    assert cls is None or cls in appearance.CLASSES


def test_scanned_title_block():
    page = "\n".join([
        " " * 60 + "NAME           DATE",
        " " * 40 + "   3/16\" 3003                          TITLE",
        " " * 40 + "  ALUMI NUM                                 ",
        " " * 40 + "IAMOND PLATE   3/16\" 3003 ALUMINUM DIAMOND PLATE",
        " " * 40 + "SIZEC  I DWG NO.  FE-0001 4-01        I RN .",
    ])
    part, cell = fieldcad._scanned_title_block(page)
    assert part == "FE00014" and fieldcad.material_class(cell) == "aluminum"
    assert fieldcad.parse_drawing_cells(page)["FE00014"] == cell


def test_cad_colors_map_to_known_classes():
    for hexc, cls in appearance.CAD_COLOR_CLASSES.items():
        assert len(hexc) == 6 and cls in appearance.CLASSES
        # A color alone never makes a part clear: CAD1EE is SolidWorks' default, on the 2023 grid's
        # aluminum poles among others. Drawings and name rules say what is polycarbonate.
        assert appearance.CLASSES[cls][3] == 1.0
    for cls, (c, rough, metal, opac) in appearance.CLASSES.items():
        assert all(0 <= x <= 0.95 for x in c) and 0 <= rough <= 1 and 0 <= metal <= 1 and 0 < opac <= 1


# Game pieces in FIRST's field CAD: part number -> the class its season's rules must give it. Pieces
# without a class keep their CAD color, which test_cad_game_pieces_have_their_color checks.
PIECE_CLASSES = {2022: {"GE22497": "cargo_red", "GE22498": "cargo_blue"},
                 2024: {"GE24500": "note_orange", "GE24501": "note_orange"},
                 2025: {"GE25501": "algae_teal"}, 2026: {"GE26900Fuel": "fuel_yellow"}}


@pytest.mark.parametrize("year", sorted(PIECE_CLASSES))
def test_game_piece_rules_name_every_part_number(year):
    import re

    rules = appearance.rules(year)["name"]
    for part, want in PIECE_CLASSES[year].items():
        got = next((cls for rx, cls in rules if re.search(rx, f"tn__{part}_2_nD")), None)
        assert got == want, (part, got)


def _hue(rgb):
    import colorsys

    h, s, v = colorsys.rgb_to_hsv(*rgb)
    return h * 360, s


# (part name, sorted size [m] or None, hue range [deg] or None for white/neutral, at least this many)
PIECES = {
    2022: [("GE22497", None, (0, 15), 8), ("GE22498", None, (205, 235), 8)],
    2023: [("GE23700", None, (40, 60), 10), ("GE23701", None, (240, 310), 10)],
    2024: [("GE2450", (0.051, 0.356, 0.356), (0, 25), 11)],  # 11 notes start on the floor
    2025: [("GE25501", None, (160, 185), 6), ("GE25500", None, None, 6)],
    2026: [("GE26900", None, (30, 60), 10)],
}


@pytest.mark.parametrize("year", sorted(PIECES))
def test_cad_game_pieces_have_their_color(year):
    """The color each game piece in the real CAD renders with, found by part name and, where the
    shape is distinctive, by size alone: a piece under a part number no rule names fails here."""
    import re

    pytest.importorskip("pxr")
    from pathlib import Path

    from pxr import Usd, UsdGeom, UsdShade

    if not (fieldcad.year_dir(year) / "field.usd").exists():
        pytest.skip(f"no {year} field CAD")
    cad = fieldcad.load(year, None)
    if not Path(cad["usd"]).exists():
        pytest.skip(f"no {year} field CAD")
    mats, look = appearance.cad_materials(year, cad, log=lambda *_: None), appearance.manifest_entry(year)
    stage = Usd.Stage.Open(str(cad["usd"]))
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=True)

    def color(prim):
        path = str(prim.GetPath())
        while path:  # the deepest classed ancestor wins, as in the renderers
            if path in mats:
                return look["classes"][mats[path]][0]
            path = path.rsplit("/", 1)[0]
        hexc = re.match(r"Color_([0-9A-Fa-f]{6})", UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0].GetPrim().GetName()).group(1).upper()
        cls = look["color_classes"].get(hexc)
        return look["classes"][cls][0] if cls else [int(hexc[i:i + 2], 16) / 255 for i in (0, 2, 4)]

    count = dict.fromkeys((p[0] for p in PIECES[year]), 0)
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        path = str(prim.GetPath())
        for part, size, hue, _ in PIECES[year]:
            hit = part in path
            if not hit and size:
                got = np.sort(np.abs(np.array(bbox.ComputeWorldBound(prim).ComputeAlignedRange().GetSize()))) * mpu
                hit = np.allclose(got, size, atol=0.004)
            if hit:
                count[part] += 1
                h, s = _hue(color(prim))
                ok = s < 0.15 if hue is None else hue[0] <= h <= hue[1] and s > 0.4
                assert ok, (path, color(prim))
    for part, _, _, least in PIECES[year]:
        assert count[part] >= least, (part, count[part])


def test_2022_cargo_is_staged_and_colored_as_in_the_game_manual():
    """Manual 6.1.1 and Figure 6-1: 6 red and 6 blue on a 25 ft 6 in circle around the hub, in this
    order, and two more of each at that alliance's terminal."""
    pytest.importorskip("pxr")
    from pxr import Usd, UsdGeom

    if not (fieldcad.year_dir(2022) / "field.usd").exists():
        pytest.skip("no 2022 field CAD")
    cad = fieldcad.load(2022, None)
    mats, T = appearance.cad_materials(2022, cad, log=lambda *_: None), np.array(cad["T_field_cad"])
    stage, xf = Usd.Stage.Open(str(cad["usd"])), UsdGeom.XformCache()
    center = np.array([27.0, 13.5]) * 0.3048
    ring, terminal = [], []
    for path, cls in mats.items():
        if not cls.startswith("cargo_"):
            continue
        for p in Usd.PrimRange(stage.GetPrimAtPath(path), Usd.TraverseInstanceProxies()):
            if p.IsA(UsdGeom.Mesh):
                v = np.array(UsdGeom.Mesh(p).GetPointsAttr().Get())
                w = (np.c_[v, np.ones(len(v))] @ np.array(xf.GetLocalToWorldTransform(p)) @ T.T)[:, :3]
                assert np.ptp(w, axis=0) == pytest.approx([9.5 * 0.0254] * 3, abs=0.004)
                d = (w.max(0) + w.min(0))[:2] / 2 - center
                r, angle = np.hypot(*d), np.degrees(np.arctan2(d[1], d[0])) % 360
                (ring if r < 5 else terminal).append((angle, r, cls[6]))
    assert [r for _, r, _ in ring] == pytest.approx([12.75 * 0.3048] * 12, abs=0.01)
    assert "".join(c for *_, c in sorted(ring)) == "brrbrbrbbrbr"  # counterclockwise from the red wall
    # the blue alliance wall is at x = 0
    assert sorted((c, 90 < a < 270) for a, _, c in terminal) == [("b", True)] * 2 + [("r", False)] * 2
