import json

import numpy as np
import pytest
from pvbench import tagdet

pytest.importorskip("robotpy_apriltag")
pytest.importorskip("napa_vision")


def _rendered(tag_id=7, at=100, ppc=16):
    """A tag36h11 on white; its black square spans whole pixels [at + ppc, at + 9 ppc), so its
    corners sit at at + ppc - 0.5 and at + 9 ppc - 0.5 in OpenCV's convention."""
    from frcsim import fields

    tag = fields.tag_image("tag36h11", tag_id, px_per_cell=ppc)
    img = np.full((480, 640), 255, np.uint8)
    img[at : at + tag.shape[0], at : at + tag.shape[1]] = tag
    lo, hi = at + ppc - 0.5, at + 9 * ppc - 0.5
    return img, lo, hi


@pytest.mark.parametrize("name", tagdet.DETECTORS)
def test_every_detector_reports_opencv_corners(name):
    img, lo, hi = _rendered()
    det = tagdet.make(name)
    got = det.detect(img)
    assert [g[0] for g in got] == [7]
    for x, y in got[0][1]:
        assert abs(x - (lo if x < (lo + hi) / 2 else hi)) < 0.3
        assert abs(y - (lo if y < (lo + hi) / 2 else hi)) < 0.3


@pytest.mark.parametrize("quarter_turns", range(4))
@pytest.mark.parametrize("angle_deg", [0, 17])
def test_detectors_agree_on_corner_order(quarter_turns, angle_deg):
    # NAPA's own order differs from WPILib's (NAPA_TO_WPILIB); after the adapter, the same corner
    # index is the same corner, at every rotation
    import cv2
    from frcsim import fields

    tag = np.rot90(fields.tag_image("tag36h11", 7, px_per_cell=16), quarter_turns)
    img = np.full((480, 640), 255, np.uint8)
    img[100 : 100 + tag.shape[0], 100 : 100 + tag.shape[1]] = tag
    if angle_deg:
        M = cv2.getRotationMatrix2D((320, 240), angle_deg, 1.0)
        img = cv2.warpAffine(img, M, (640, 480), borderValue=255)
    pv = tagdet.make("photonvision").detect(img)[0][1]
    napa = tagdet.make("napa").detect(img)[0][1]
    assert np.max(np.linalg.norm(pv - napa, axis=1)) < 0.5


def test_corner_truth_from_metadata():
    assert tagdet.corner_truth({"source": "frcsim-opencv"}) == "exact"
    assert (
        tagdet.corner_truth(
            {"source": "euroc", "augmentations": [{"step": "inserted 8 tag36h11 tags"}]}
        )
        == "exact"
    )
    assert tagdet.corner_truth({"source": "penncosyvio"}) == "map"


def test_table_has_a_row_per_detector():
    res = {
        "dataset": "x/as",
        "corner_truth": "map",
        "detectors": {
            "napa": {
                "tag_views": 3,
                "false_ids": 0,
                "recall_decodable": None,
                "recall_verified": 1.0,
                "corner_err_px": None,
                "stereo_edge_err_mm": None,
                "stereo_edge_err_mm_common": None,
                "ms_per_image": {"median": 0.3},
            }
        },
    }
    md = tagdet.table([json.loads(json.dumps(res))])
    assert "| as | napa | 3 | 1.000 | 0 | - | - | - | 0.30 |" in md
