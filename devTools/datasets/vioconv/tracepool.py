"""A pool of real match traces and per-period motion limits for the simulator's scenario
variations (devTools/sim, `frcsim library --variations`).

Only explicitly licensed collections (Collection.use == "example") feed the pool, so the traces
may travel with the rendered datasets. For every enabled period of every log, the pool records
the period's speed and acceleration percentiles (what a scripted path's limits are drawn from)
and cuts windows of the requested lengths whose fused pose stays on the field, written as trace
CSVs with their source and license in the header. Windows where the robot barely moves are kept
(many robots sit still in auto): the index records each window's distance, so a consumer can ask
for driving windows only.

    python -m vioconv tracepool --out D:/frc-sim-library/traces --lengths 16 31
"""

from __future__ import annotations

import json
import shutil
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .frclogs import COLLECTIONS, channels
from .motionstats import FIELD_POSE, dejump, enabled_periods, export_trace, kinematics
from .wpilog import WpiLog

FIELD_2024 = (16.541, 8.211)  # m; every pooled collection is from the 2024 or 2023 season
MARGIN = 0.45                  # half a robot frame


def _license_line(col):
    lic = next((p for p in col.path.glob("LICENSE*")), None)
    holder = ""
    if lic is not None:
        for line in lic.read_text(encoding="utf-8", errors="replace").splitlines():
            if line.lower().startswith("copyright"):
                holder = line.strip()
                break
    return lic, holder


def _periods(args):
    name, path = args
    try:
        ch = channels(path)
        per = enabled_periods(ch)
        if not per:
            return []
        log = WpiLog(path)
        key = next((k for k in FIELD_POSE if k in log.entries), None)
        x = log.read([key])[key] if key else None
        out = []
        for t0, t1, phase in per:
            g, sp, ac, wr = kinematics(ch, t0, t1)
            moving = sp > 0.1
            rec = {"collection": name, "log": str(path), "phase": phase, "t0": t0, "t1": t1,
                   "speed_p95": float(np.percentile(sp[moving], 95)) if moving.sum() > 25 else None,
                   "accel_p95": float(np.percentile(ac[moving], 95)) if moving.sum() > 25 else None,
                   "yaw_rate_p95": float(np.percentile(np.abs(wr[moving]), 95)) if moving.sum() > 25 else None,
                   "pose_key": key}
            if x is not None:
                m = (x.t >= t0) & (x.t <= t1)
                if m.sum() > 50:
                    v = x.v[m, :3]
                    _, nj = dejump(x.t[m], v)
                    rec["on_field"] = bool(np.all((v[:, 0] > MARGIN) & (v[:, 0] < FIELD_2024[0] - MARGIN)
                                                  & (v[:, 1] > MARGIN) & (v[:, 1] < FIELD_2024[1] - MARGIN)))
                    rec["jumps_per_s"] = nj / max(t1 - t0, 1e-6)
                    rec["_t"], rec["_xy"] = x.t[m].tolist(), v[:, :2].tolist()
            out.append(rec)
        return out
    except Exception:  # a corrupt log must not stop the pool
        return []


def _windows(rec, length, step=5.0, max_jump_rate=0.3):
    """On-field windows of `length` seconds within one enabled period."""
    if not rec.get("_t") or rec.get("jumps_per_s", 9) > max_jump_rate:
        return []
    t = np.asarray(rec["_t"])
    xy = np.asarray(rec["_xy"])
    inside = ((xy[:, 0] > MARGIN) & (xy[:, 0] < FIELD_2024[0] - MARGIN)
              & (xy[:, 1] > MARGIN) & (xy[:, 1] < FIELD_2024[1] - MARGIN))
    out = []
    for a in np.arange(rec["t0"], rec["t1"] - length + 1e-6, step):
        m = (t >= a) & (t <= a + length)
        if m.sum() < 0.5 * length * 50 or not inside[m].all():
            continue
        d = float(np.sum(np.linalg.norm(np.diff(xy[m], axis=0), axis=1)))
        out.append((float(a), float(a + length), d))
    return out


def build(out: Path, lengths=(16.0, 31.0), workers=6, per_period=3, progress=print) -> dict:
    out = Path(out)
    jobs = [(c.name, p) for c in COLLECTIONS.values() if c.use == "example"
            for p in c.logs() if p.stat().st_size > 3e6]
    with ProcessPoolExecutor(workers) as ex:
        periods = [r for rs in ex.map(_periods, jobs) for r in rs]
    progress(f"{len(periods)} enabled periods from {len(jobs)} licensed logs")
    (out / "licenses").mkdir(parents=True, exist_ok=True)
    index = {"source": "devTools/datasets vioconv tracepool", "field_m": FIELD_2024,
             "periods": [{k: v for k, v in r.items() if not k.startswith("_")} for r in periods],
             "traces": []}
    rng = np.random.default_rng(0)
    for r in periods:
        col = COLLECTIONS[r["collection"]]
        lic, holder = _license_line(col)
        lic_name = f"{col.repo.replace('/', '-')}.LICENSE"
        if lic is not None and not (out / "licenses" / lic_name).exists():
            shutil.copy(lic, out / "licenses" / lic_name)
        for length in lengths:
            if r["phase"] == "auto" and length > (r["t1"] - r["t0"]) + 1e-6:
                continue
            wins = _windows(r, length)
            if not wins:
                continue
            for a, b, d in [wins[i] for i in rng.permutation(len(wins))[:per_period]]:
                rel = Path(r["log"]).relative_to(col.path).as_posix()
                stem = f"{col.name}_{Path(r['log']).stem}_{r['phase']}_{a:.0f}_{length:.0f}s"
                header = (f"Real match trace from FRC robot logs: {col.repo} ({col.license}), {rel},\n"
                          f"{r['phase']} window {a:.1f}-{b:.1f} s of the log.\n"
                          f"{holder + '. ' if holder else ''}License: licenses/{lic_name}")
                info = export_trace(r["log"], a, b, out / f"{stem}.csv", header)
                index["traces"].append({"file": f"{stem}.csv", "collection": col.name, "license": col.license,
                                        "phase": r["phase"], "length_s": length, "distance_m": d,
                                        "log": rel, "t0": a, "t1": b, "max_blend_m": info["max_m"]})
    (out / "index.json").write_text(json.dumps(index, indent=1), encoding="utf-8")
    n = {(t["phase"], t["length_s"]) for t in index["traces"]}
    for ph, L in sorted(n):
        progress(f"  {ph} {L:.0f} s: {sum(1 for t in index['traces'] if t['phase'] == ph and t['length_s'] == L)} traces")
    return index
