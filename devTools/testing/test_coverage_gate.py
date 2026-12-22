"""Tests for coverage_gate.py. Run: python -m pytest devTools/testing/test_coverage_gate.py"""

import importlib.util
import json
import os

_spec = importlib.util.spec_from_file_location(
    "coverage_gate",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "coverage_gate.py"),
)
gate = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gate)

REPORT = """<?xml version="1.0" encoding="UTF-8"?>
<report name="{name}">
  <package name="p"><counter type="LINE" missed="1" covered="1"/></package>
  <counter type="INSTRUCTION" missed="10" covered="90"/>
  <counter type="BRANCH" missed="{bm}" covered="{bc}"/>
  <counter type="LINE" missed="{lm}" covered="{lc}"/>
</report>
"""


def write_report(root, module, lc, lm, bc, bm, common=True):
    sub = "build/customJacocoReportDir/test" if common else "build/reports/jacoco/test"
    d = os.path.join(root, module, *sub.split("/"))
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "jacocoTestReport.xml"), "w") as f:
        f.write(REPORT.format(name=module, lc=lc, lm=lm, bc=bc, bm=bm))


def test_reads_top_level_counters_only(tmp_path):
    write_report(tmp_path, "photon-core", 30, 70, 1, 3)
    write_report(tmp_path, "photon-lib", 50, 50, 0, 0, common=False)
    m = gate.measure(str(tmp_path))
    assert m["photon-core"] == {"LINE": 30.0, "BRANCH": 25.0}
    assert m["photon-lib"] == {"LINE": 50.0, "BRANCH": 0.0}
    assert "photon-server" not in m


def test_compare_flags_drops_beyond_tolerance():
    base = {"a": {"LINE": 50.0, "BRANCH": 40.0}}
    assert gate.compare(base, {"a": {"LINE": 49.9, "BRANCH": 40.0}}, 0.25)[0] == []
    fails, _, _ = gate.compare(base, {"a": {"LINE": 49.0, "BRANCH": 40.0}}, 0.25)
    assert len(fails) == 1 and "line" in fails[0]
    fails, _, _ = gate.compare(base, {"a": {"LINE": 50.0, "BRANCH": 30.0}}, 0.25)
    assert len(fails) == 1 and "branch" in fails[0]


def test_missing_module_fails_and_new_module_warns():
    fails, warns, _ = gate.compare({"a": {"LINE": 1.0}}, {"b": {"LINE": 1.0}})
    assert fails == ["a: no coverage report (baseline expects one)"]
    assert len(warns) == 1 and warns[0].startswith("b:")


def test_improvement_is_reported():
    _, _, imp = gate.compare({"a": {"LINE": 10.0}}, {"a": {"LINE": 20.0}})
    assert len(imp) == 1


def test_update_then_check_round_trip(tmp_path):
    write_report(tmp_path, "photon-core", 30, 70, 1, 3)
    baseline = tmp_path / "baseline.json"
    assert (
        gate.main(["--root", str(tmp_path), "--baseline", str(baseline), "--update"])
        == 0
    )
    assert json.loads(baseline.read_text())["photon-core"]["LINE"] == 30.0
    assert gate.main(["--root", str(tmp_path), "--baseline", str(baseline)]) == 0
    # Lose coverage: the gate fails.
    write_report(tmp_path, "photon-core", 20, 80, 1, 3)
    assert gate.main(["--root", str(tmp_path), "--baseline", str(baseline)]) == 1


def test_update_refuses_without_reports(tmp_path):
    assert (
        gate.main(
            [
                "--root",
                str(tmp_path),
                "--baseline",
                str(tmp_path / "b.json"),
                "--update",
            ]
        )
        == 2
    )
