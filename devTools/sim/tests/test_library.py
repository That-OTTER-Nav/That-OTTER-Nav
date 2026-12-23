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
        if variant == "andymark":
            continue  # no AndyMark field CAD is published; the library renders the welded CAD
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


def test_library_overlaps_render_with_post_processing(tmp_path, monkeypatch):
    """The next dataset renders while the previous one is post-processed, one finishing at a time,
    and every dataset still gets its variation record and log line."""
    import json
    import threading
    import time
    from types import SimpleNamespace

    from frcsim import cli, pipeline, variations

    events, lock = [], threading.Lock()
    finishing = []

    def note(what):
        with lock:
            events.append((what, time.monotonic()))

    def fake_generate(f, out, seed=None, backend=None, overrides=None, defer_post=False, **kw):
        name = Path(f).stem
        note(f"render {name}")
        out.mkdir(parents=True, exist_ok=True)
        (out / "sim").mkdir(exist_ok=True)
        (out / "photonvision.json").write_text("{}", encoding="utf-8")
        assert defer_post

        def complete():
            with lock:
                finishing.append(name)
                assert len(finishing) == 1, "two datasets finishing at once"
            note(f"post-start {name}")
            time.sleep(0.3)
            note(f"post-end {name}")
            with lock:
                finishing.remove(name)
            return {"frames": 3}
        return complete

    monkeypatch.setattr(pipeline, "generate", fake_generate)
    monkeypatch.setattr(variations, "TracePool", lambda path: None)
    monkeypatch.setattr(variations, "variation", lambda f, k, pool: (k, {}, {"k": k}))
    files = SCENARIOS[:3]
    args = SimpleNamespace(pool="x", out=str(tmp_path), first=0, variations=1, min_free_gb=0.0, video=False,
                           backend="none")
    assert cli._library_variations(args, files) == 0
    t = dict(events)
    names = [p.stem for p in files]
    for a, b in zip(names, names[1:]):
        assert t[f"render {b}"] < t[f"post-end {a}"], f"{b} did not render while {a} was post-processed"
    log = [json.loads(ln) for ln in (tmp_path / "library_log.jsonl").read_text(encoding="utf-8").splitlines()]
    assert sorted(r["scenario"] for r in log) == sorted(scenario.load(f)["name"] for f in files)
    assert all(r["ok"] for r in log)
    for f in files:
        name = scenario.load(f)["name"]
        assert (tmp_path / name / "v00" / "sim" / "variation.json").exists()
