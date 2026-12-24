import re
import sys
from pathlib import Path

import pytest

BENCH = Path(__file__).parents[1]
sys.path.insert(0, str(BENCH))
import ablation  # noqa: E402

REPORT = """frames 400, PnP failures 12
ATE  rmse 0.0159 m, unaligned rmse 0.0680 m
16.5 ms/frame
"""


def test_parse_reads_what_is_there():
    r = ablation.parse(REPORT)
    assert (r["ate"], r["frames"], r["failures"], r["ms"]) == (0.0159, 400, 12, 16.5)
    assert "pitch" not in r


def test_extras_become_replay_arguments():
    arms = ablation.with_extras(["baseline"], ["x:clahe=1,--map-reuse", "y:"])
    assert arms == {"baseline": [], "x": ["--vo", "clahe=1", "--map-reuse"], "y": []}
    with pytest.raises(KeyError):
        ablation.with_extras(["no-such-arm"], [])


def test_arms_name_real_options():
    """A renamed VoConfig field would otherwise only show up as a failed study."""
    header = BENCH.parents[1] / "vio-core/src/main/native/include/vio/StereoConfig.h"
    fields = set(
        re.findall(r"^  (?:bool|int|double) (\w+) =", header.read_text("utf-8"), re.M)
    )
    for name, args in ablation.ARMS.items():
        used = {a.split("=")[0] for a in args if not a.startswith("--")}
        assert used <= fields, name


def test_balanced_is_the_default():
    """The defaults in the header are what ABLATION.md measured as "balanced"."""
    header = BENCH.parents[1] / "vio-core/src/main/native/include/vio/StereoConfig.h"
    declared = dict(
        re.findall(
            r"^  (?:bool|int|double) (\w+) = ([\w.]+);", header.read_text("utf-8"), re.M
        )
    )
    number = {"true": 1.0, "false": 0.0}
    args = [a for a in ablation.ARMS["balanced"] if not a.startswith("--")]
    for key, value in (a.split("=") for a in args):
        default = declared[key]
        assert float(value) == number.get(default) or value == default, key


def test_leave_one_out_removes_only_that_part():
    full = set(ablation.ARMS["balanced"])
    for name, part in {
        "balanced-reuse": "--map-reuse",
        "balanced-cal": "stereo_autocal=1",
        "balanced-grid": "grid_detection=1",
    }.items():
        assert full - set(ablation.ARMS[name]) == {part}


def test_table_ratio_is_the_geometric_mean():
    seqs = ["euroc/MH_01_easy", "tumvi/room2"]
    ok = {"frames": 100, "failures": 5}
    results = {
        (seqs[0], "vio", "a"): {"ate": 0.1, **ok},
        (seqs[1], "vio", "a"): {"ate": 0.1, **ok},
        (seqs[0], "vio", "b"): {"ate": 0.05, **ok},
        (seqs[1], "vio", "b"): {"ate": 0.2, **ok},
    }
    row = ablation.table(results, seqs, ["a", "b", "c"], "vio").splitlines()
    assert row[3] == "| b | 0.050 | 0.200 | 1.00 | 1/1 | 0.20 | 5.0 |"
    assert row[4] == "| c | incomplete |"
