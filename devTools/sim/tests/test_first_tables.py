"""The shipped field layouts must match FIRST's official drawings (tests/first_tag_tables.py)."""

import numpy as np
import pytest
from first_tag_tables import FAMILY, TABLES

from frcsim import fields

IN = 0.0254


def _wrap(d):
    return (d + 180) % 360 - 180


@pytest.mark.parametrize("key", sorted(TABLES, key=str))
def test_layout_matches_first_drawing(key):
    year, variant = key
    spec = fields.load_field(year, variant)
    tags = {t.id: t for t in spec.tags}
    rows = TABLES[key]
    assert sorted(tags) == [r[0] for r in rows], "tag IDs differ from FIRST's table"
    for r in rows:
        T = tags[r[0]].pose
        n = 3 if len(r) == 3 else 4
        # FIRST prints two decimals of an inch: 0.005 in = 0.13 mm; allow 1 mm.
        np.testing.assert_allclose(T[: n - 1, 3], np.array(r[1:n]) * IN, atol=1e-3, err_msg=f"tag {r[0]} position")
        if len(r) >= 5:
            face = T[:3, 0]  # +x points out of the printed face
            yaw = np.degrees(np.arctan2(face[1], face[0]))
            assert abs(_wrap(yaw - r[4])) < 0.1, f"tag {r[0]} z-rotation {yaw:.2f} vs {r[4]}"
            # FIRST's y-rotation is right-handed about +y: +30 tips the face 30 degrees down.
            tilt = -(r[5] if len(r) == 6 else 0.0)
            assert np.degrees(np.arcsin(np.clip(face[2], -1, 1))) == pytest.approx(tilt, abs=0.1), f"tag {r[0]} tilt"


@pytest.mark.parametrize("year", sorted(FAMILY))
def test_family_and_size_match_first(year):
    family, size_in = FAMILY[year]
    spec = fields.load_field(year, "welded" if year >= 2025 else None)
    assert spec.family == family
    assert spec.tag_size == pytest.approx(size_in * IN)
