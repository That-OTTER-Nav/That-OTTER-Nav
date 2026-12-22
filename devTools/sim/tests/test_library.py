from pathlib import Path

import numpy as np
import pytest

from frcsim import fields, scenario

SCENARIOS = sorted((Path(__file__).resolve().parent.parent / "scenarios").glob("*.yaml"))


def test_library_covers_every_field_year():
    covered = set()
    for f in SCENARIOS:
        c = scenario.load(f)["field"]
        covered.add((c["year"], c.get("variant")))
    for year, variant in fields.available_fields():
        assert (year, variant) in covered or (variant is None and any(y == year for y, _ in covered)), (year, variant)
    assert (None, None) in covered  # a pre-tag field for VO-only runs


@pytest.mark.parametrize("path", SCENARIOS, ids=lambda p: p.stem)
def test_scenario_builds_and_stays_clear(path):
    sim = scenario.build(scenario.load(path))
    f = sim.field
    t = np.linspace(sim.t0, sim.t1, 2000)
    xy = sim.trajectory.planar.eval(t).xy
    margin = 0.45  # half a robot frame
    assert np.all((xy[:, 0] > margin) & (xy[:, 0] < f.length - margin)), path.stem
    assert np.all((xy[:, 1] > margin) & (xy[:, 1] < f.width - margin)), path.stem
    # Keep the chassis center away from tag-bearing structures in the field interior.
    for tag in f.tags:
        p = tag.pose[:2, 3]
        on_wall = min(p[0], f.length - p[0], p[1], f.width - p[1]) < 0.3
        if not on_wall:
            d = np.min(np.linalg.norm(xy - p, axis=1))
            assert d > 0.7, f"{path.stem}: passes {d:.2f} m from tag {tag.id}"
    assert len(sim.frame_times) > 100
    assert sim.cfg["seed"] == scenario.load(path)["seed"]
