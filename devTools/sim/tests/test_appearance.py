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
