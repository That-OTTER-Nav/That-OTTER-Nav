"""Tests for run_sweep.py's parsing of vioReplay output and its tables."""

import run_sweep

EUROC_OUT = """frames 3660, PnP failures 4, rejected updates 44, 27.1 ms/frame
BA   19.0 ms/frame, 0 window restarts; per frame 137 stereo factors, 12.8 new landmarks, 1.3 retired
ATE  rmse 0.1223 m, mean 0.0895, median 0.0662, max 0.4393 (3638 poses)
RPE  1 s: 0.0494 m rmse, 0.229 deg rmse, drift 7.04 %
"""
KITTI_OUT = """frames 4541, PnP failures 0, rejected updates 0, 12.1 ms/frame
ATE  rmse 15.9049 m, mean 13.9213, median 11.1193, max 35.5138 (4541 poses)
RPE  1 s: 0.1997 m rmse, 0.632 deg rmse, drift 1.82 %
KITTI drift (100-800 m): 1.77 %, 0.66 deg/100 m (3283 segments)
"""


def test_parses_euroc_output():
    r = run_sweep.parse(EUROC_OUT)
    assert r["frames"] == 3660 and r["pnp_failures"] == 4 and r["rejected"] == 44
    assert r["ms_frame"] == 27.1  # the frame time, not the BA line's
    assert r["ba_restarts"] == 0
    assert r["ate"] == 0.1223 and r["rpe_m"] == 0.0494 and r["rpe_deg"] == 0.229
    assert r["drift"] == 7.04
    assert "kitti_t" not in r


def test_parses_kitti_output():
    r = run_sweep.parse(KITTI_OUT)
    assert r["kitti_t"] == 1.77 and r["kitti_r"] == 0.66 and r["drift"] == 1.82
    assert "ba_restarts" not in r


def test_tables_mark_failures():
    results = {
        "MH_01_easy": {
            "vo": {"exit": 0, "ate": 0.143, "drift": 2.79},
            "vio": {"exit": 1},
        },
        "kitti_00": {"pnp": {"exit": 0, "kitti_t": 1.77, "kitti_r": 0.66, "ate": 15.9}},
    }
    md = run_sweep.tables(results)
    assert "| MH_01_easy | 0.143 | 2.79 | fail |" in md
    assert "| 00 | 1.77 | 0.66 | 15.9 | fail |" in md


def test_tables_have_a_section_per_dataset():
    results = {
        "V1_01_easy": {"vo": {"exit": 0, "ate": 0.1, "drift": 1.0}},
        "tumvi_room1": {"vio": {"exit": 0, "ate": 0.05, "drift": 0.5}},
        "penn_af": {"vo": {"exit": 0, "ate": 6.5, "drift": 4.4}},
    }
    md = run_sweep.tables(results)
    assert "## EuRoC" in md and "## TUM-VI" in md and "## PennCOSYVIO" in md
    assert "| room1 | fail | – | 0.050 | 0.50 |" in md
    assert "| af | 6.500 | 4.40 |" in md
    assert (
        md.index("## TUM-VI")
        < md.index("| room1")
        < md.index("## PennCOSYVIO")
        < md.index("| af")
    )
