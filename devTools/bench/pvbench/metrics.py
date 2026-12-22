"""All metrics of one run: accuracy (traj.py), tag reacquisition, cost.

Tag reacquisition. An event is the first frame at which any camera has a tag in view
(dataset.visibility) after at least GAP_S without one, and the start of the dataset when it begins
without tags in view. The reacquisition time is how long after the event the estimate's field-frame
error falls under TRANS_M and YAW_DEG and stays there for HOLD_S. It is 0 when the estimate was
already that good (it never lost the field), and unresolved when that does not happen before the
next gap or the end. The error at the event measures what the gap cost.
"""

from __future__ import annotations

import numpy as np

from . import traj as T

GAP_S = 0.5
TRANS_M = 0.15
YAW_DEG = 3.0
HOLD_S = 0.2


def tag_events(vis: dict) -> tuple[np.ndarray, np.ndarray, list]:
    """Union of the cameras' frames: (times, any tag in view), and events [(t_event, t_next_gap_start)]."""
    t = np.unique(np.concatenate([v[0] for v in vis.values()]))
    seen = np.zeros(len(t), bool)
    for tc, n in vis.values():
        idx = np.searchsorted(t, tc)
        seen[idx] |= n > 0
    events = []
    last_seen = None
    for i in np.nonzero(seen)[0]:
        if last_seen is None:  # the first fix (from the start of the dataset)
            events.append(i)
        elif t[i] - t[last_seen] >= GAP_S:
            events.append(i)
        last_seen = i
    out = []
    for k, i in enumerate(events):
        # the window ends where the tags go away again for a whole gap, or at the next event
        j_end = events[k + 1] if k + 1 < len(events) else len(t)
        out.append((float(t[i]), float(t[j_end - 1]) if j_end > i else float(t[i])))
    return t, seen, out


def reacquisition(est: T.Trajectory, gt: T.Trajectory, vis: dict) -> dict:
    t, seen, events = tag_events(vis)
    e, g = T.associate(est, gt)
    if len(e.t) < 3:
        return {"events": len(events), "times_s": [], "unresolved": len(events)}
    dp = np.linalg.norm(e.p - g.p, axis=1)
    dy = np.degrees(np.abs(np.angle(np.exp(1j * (T.yaw_of(e.R) - T.yaw_of(g.R))))))
    good = (dp < TRANS_M) & (dy < YAW_DEG)
    rec = []
    for t_ev, t_end in events:
        i0 = np.searchsorted(e.t, t_ev)
        if i0 >= len(e.t):
            rec.append({"t": t_ev, "time_s": None, "error_at_event_m": None})
            continue
        err0 = float(dp[i0])
        found = None
        i = i0
        while i < len(e.t) and e.t[i] <= max(t_end, t_ev) + 1e-9:
            if good[i]:
                j = i
                while j + 1 < len(e.t) and good[j + 1] and e.t[j + 1] - e.t[i] < HOLD_S:
                    j += 1
                if e.t[j] - e.t[i] >= HOLD_S - 1e-9 or (j + 1 < len(e.t) and good[j + 1]):
                    found = float(e.t[i] - t_ev)
                    break
                i = j + 1
            else:
                i += 1
        rec.append({"t": t_ev, "time_s": max(found, 0.0) if found is not None else None, "error_at_event_m": err0})
    times = [r["time_s"] for r in rec if r["time_s"] is not None]
    return {"events": len(rec), "unresolved": sum(r["time_s"] is None for r in rec),
            "median_s": float(np.median(times)) if times else None, "max_s": float(max(times)) if times else None,
            "tags_in_view_fraction": float(seen.mean()) if len(seen) else 0.0,
            "thresholds": {"gap_s": GAP_S, "trans_m": TRANS_M, "yaw_deg": YAW_DEG, "hold_s": HOLD_S},
            "detail": rec}


def latency(path) -> dict | None:
    """timing.csv: "#timestamp [ns],latency_ms" per processed frame."""
    try:
        a = np.loadtxt(path, delimiter=",", comments="#", ndmin=2)
    except OSError:
        return None
    if a.size == 0:
        return None
    ms = a[:, 1]
    return {"frames": int(len(ms)), "p50_ms": float(np.median(ms)), "p95_ms": float(np.percentile(ms, 95)),
            "max_ms": float(ms.max())}


def evaluate(est: T.Trajectory, ds, cost: dict, timing_path=None) -> dict:
    out = {"dataset": ds.name, "duration_s": ds.duration_s, "cost": cost}
    if cost.get("cpu_s") is not None and ds.duration_s > 0:
        cost["cpu_cores"] = cost["cpu_s"] / ds.duration_s  # cores busy, in real time
    if cost.get("wall_s") is not None and ds.duration_s > 0:
        cost["realtime_factor"] = ds.duration_s / cost["wall_s"]
    lat = latency(timing_path) if timing_path else None
    if lat:
        out["latency"] = lat
    if ds.gt is None:
        out["note"] = "no ground truth: accuracy not evaluated"
        return out
    e, _ = T.associate(est, ds.gt)
    out["coverage"] = float(len(e.t) / max(1, len(est.t))) if len(est.t) else 0.0
    out["estimate_span_s"] = float(e.t[-1] - e.t[0]) if len(e.t) > 1 else 0.0
    out["ate"] = T.ate(est, ds.gt)
    out["rpe"] = T.rpe(est, ds.gt)
    out["drift"] = T.drift(est, ds.gt)
    vis = ds.visibility()
    if vis:
        out["reacquisition"] = reacquisition(est, ds.gt, vis)
    return out
