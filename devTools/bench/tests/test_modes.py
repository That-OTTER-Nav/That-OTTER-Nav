"""vio-core's replay runner as pvbench modes, with a stand-in for the executable."""

import sys
from types import SimpleNamespace

import pytest

from pvbench import modes

FAKE = """
import sys, pathlib
a = sys.argv
out = pathlib.Path(a[a.index("--out-dir") + 1])
(out / "estimate.csv").write_text("#timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z\\n0,0,0,0,1,0,0,0\\n")
(out / "args.txt").write_text(" ".join(a[1:]))
"""


@pytest.mark.parametrize("mode", ["vio_a", "vio_b", "vio_a_tags", "vio_b_tags"])
def test_vio_modes_run_without_ground_truth(mode, tmp_path, monkeypatch):
    script = tmp_path / "fake.py"
    script.write_text(FAKE)
    registry = modes.load_registry()
    spec = registry[mode]["command"]
    assert "--gt-start" not in spec  # no robot knows the ground truth
    assert ("--tags" in spec) == mode.endswith("_tags")
    # Run the script through this Python instead of the executable
    monkeypatch.setenv("VIO_REPLAY", str(script))
    registry[mode] = {"command": [sys.executable, *spec]}
    out = tmp_path / "out"
    cost = modes.run(mode, SimpleNamespace(root=tmp_path / "data", name="d"), out, registry)
    assert cost["returncode"] == 0
    assert (out / "estimate.csv").exists()
    assert (out / "args.txt").read_text().split()[0] == str(tmp_path / "data")
