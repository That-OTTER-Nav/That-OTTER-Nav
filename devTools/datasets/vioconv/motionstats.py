"""Driving statistics and replayable traces from FRC robot logs.

From the logged robot pose while enabled: speed, acceleration and yaw-rate distributions for
autonomous and teleop, time spent stopped, and how often a swerve robot turns while it translates.
These set the scripted-motion limits and scenario choices in the simulator.

`export_trace` cuts a window of an enabled period into the simulator's trace CSV (t, x, y, yaw).
Fused pose estimates jump when vision corrects them; `dejump` removes those steps (a jump is a
sample-to-sample move no robot can make) so the trace stays smooth. Traces may be committed only
from collections with an explicit license (Collection.use == "example").
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from .frclogs import COLLECTIONS, Channels, channels, held

DT = 0.02
MAX_SPEED = 7.0   # m/s; faster sample-to-sample moves are pose corrections, not motion
MAX_YAW_RATE = 25.0  # rad/s


def dejump(t, pose):
    """Remove pose-estimate corrections: steps implying > MAX_SPEED or > MAX_YAW_RATE are
    subtracted from everything after them."""
    p = pose.copy()
    p[:, 2] = np.unwrap(p[:, 2])
    d = np.diff(p, axis=0)
    dt = np.maximum(np.diff(t), 1e-3)
    bad_xy = np.linalg.norm(d[:, :2], axis=1) / dt > MAX_SPEED
    bad_th = np.abs(d[:, 2]) / dt > MAX_YAW_RATE
    # Subtract only the excess over the step expected from the nearest good steps (interpolated
    # across runs of jumps), so the robot's own motion during a jump sample is kept.
    bad = bad_xy | bad_th
    excess = d.copy()
    if (~bad).sum() >= 2:
        i = np.arange(len(d))
        for k in range(3):
            excess[:, k] = d[:, k] - np.interp(i, i[~bad], d[~bad, k] / dt[~bad]) * dt
    corr = np.zeros_like(d)
    corr[bad_xy, :2] = excess[bad_xy, :2]
    corr[bad_th, 2] = excess[bad_th, 2]
    p[1:] -= np.cumsum(corr, axis=0)
    return p, int(bad_xy.sum() + bad_th.sum())


def resample(t, pose, t0, t1, dt=DT):
    g = np.arange(t0, t1, dt)
    i = np.clip(np.searchsorted(t, g, side="right") - 1, 0, len(t) - 1)  # sample-and-hold (deduplicated logs)
    return g, pose[i]


def smooth(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    return np.stack([np.convolve(np.pad(c, (n, n), mode="edge"), k, mode="same")[n:-n] for c in x.T], 1)


def enabled_periods(ch: Channels, min_s=5.0):
    """(t0, t1, phase) for each enabled stretch; phase 'auto' or 'teleop'."""
    if ch.enabled is None or ch.pose is None:
        return []
    t = ch.pose.t
    en = held(ch.enabled, t) > 0.5
    au = held(ch.auto, t) > 0.5 if ch.auto is not None else np.zeros(len(t), bool)
    out = []
    for phase, m in (("auto", en & au), ("teleop", en & ~au)):
        d = np.diff(np.r_[0, m.astype(int), 0])
        for a, b in zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)):
            if t[b - 1] - t[a] >= min_s:
                out.append((float(t[a]), float(t[b - 1]), phase))
    return sorted(out)


def kinematics(ch: Channels, t0, t1, window_s=0.5):
    """Speed, acceleration magnitude, yaw rate on a 50 Hz grid within [t0, t1]: pose linearly
    interpolated onto the grid, then Savitzky-Golay derivatives (cubic, window_s). The window is wide because logged
    timestamps jitter by several ms, which second derivatives amplify; the result is the
    profile-level acceleration that a motion planner limits."""
    from scipy.signal import savgol_filter

    p, _ = dejump(ch.pose.t, ch.pose.v)
    g = np.arange(t0, t1, DT)
    q = np.stack([np.interp(g, ch.pose.t, p[:, k]) for k in range(3)], 1)
    w = max(5, int(round(window_s / DT)) | 1)
    v = savgol_filter(q, w, 3, deriv=1, delta=DT, axis=0, mode="interp")
    a = savgol_filter(q, w, 3, deriv=2, delta=DT, axis=0, mode="interp")
    return g, np.linalg.norm(v[:, :2], axis=1), np.linalg.norm(a[:, :2], axis=1), v[:, 2]


def match_stats(name: str, max_logs=None, progress=print) -> dict:
    col = COLLECTIONS[name]
    acc = {"auto": [], "teleop": []}
    nlogs = 0
    for p in [p for p in col.logs() if p.stat().st_size > 1e6][:max_logs]:
        try:
            ch = channels(p)
        except Exception as e:
            progress and progress(f"  skip {p.name}: {e}")
            continue
        per = enabled_periods(ch)
        if not per:
            continue
        nlogs += 1
        for t0, t1, phase in per:
            acc[phase].append(kinematics(ch, t0, t1))
    out = {"collection": name, "logs": nlogs}
    for phase, rows in acc.items():
        if not rows:
            continue
        sp = np.concatenate([r[1] for r in rows])
        ac = np.concatenate([r[2] for r in rows])
        wr = np.abs(np.concatenate([r[3] for r in rows]))
        moving = sp > 0.1
        pct = lambda x: {f"p{q}": float(np.percentile(x, q)) for q in (50, 90, 99)} | {"max": float(x.max())}
        out[phase] = {
            "periods": len(rows), "seconds": float(len(sp) * DT),
            "stopped_fraction": float(1 - moving.mean()),
            "speed_m_s": pct(sp[moving]) if moving.any() else None,
            "accel_m_s2": pct(ac[moving]) if moving.any() else None,
            "yaw_rate_rad_s": pct(wr[moving]) if moving.any() else None,
            "turning_while_moving_fraction": float(np.mean(wr[moving] > np.radians(30))) if moving.any() else None,
        }
    return out


def align_rigid(src, dst):
    """Rotation + translation (2D) that best maps src xy onto dst xy, applied to src (x, y, yaw)."""
    a, b = src[:, :2], dst[:, :2]
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    r = (u @ vt).T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = (u @ vt).T
    out = src.copy()
    out[:, :2] = (a - ca) @ r.T + cb
    out[:, 2] = src[:, 2] + np.arctan2(r[1, 0], r[0, 0])
    return out


FIELD_POSE = ["/RealOutputs/Odometry/Robot", "/RealOutputs/Odometry/PoseEstimation", "/RealOutputs/SwerveDrive/Pose"]


def export_trace(path, t0, t1, out_csv, header: str, blend_s=0.7, key=None):
    """Write t, x, y, yaw (rad) at 50 Hz for [t0, t1] of a log, from the fused field-frame pose.

    Vision corrections make the fused pose jump. Wheel odometry alone drifts meters over a match,
    so the jumps can't simply be removed; instead each correction is spread out: the trace is the
    jump-free odometry plus a Gaussian-smoothed (sigma blend_s) copy of the corrections. The result
    is continuous, stays in field coordinates, and differs from the fused pose only around jumps."""
    from scipy.ndimage import gaussian_filter1d

    from .wpilog import WpiLog

    log = WpiLog(path)
    key = key or next((k for k in FIELD_POSE if k in log.entries), None)
    if key is None:
        raise ValueError(f"{path}: no field-frame pose ({FIELD_POSE})")
    x = log.read([key])[key]
    pad = 4 * blend_s
    m = (x.t >= t0 - pad) & (x.t <= t1 + pad)
    t, pose = x.t[m], x.v[m, :3]
    raw = pose.copy()
    raw[:, 2] = np.unwrap(raw[:, 2])
    p, njumps = dejump(t, pose)
    g = np.arange(t0 - pad, t1 + pad, DT)
    pi = np.stack([np.interp(g, t, p[:, k]) for k in range(3)], 1)
    ri = np.stack([np.interp(g, t, raw[:, k]) for k in range(3)], 1)
    q = pi + gaussian_filter1d(ri - pi, blend_s / DT, axis=0, mode="nearest")
    keep = (g >= t0) & (g < t1)
    g, q, ri = g[keep], q[keep], ri[keep]
    a = np.column_stack([g - g[0], q])
    Path(out_csv).parent.mkdir(parents=True, exist_ok=True)
    err = np.linalg.norm(ri[:, :2] - q[:, :2], axis=1)
    hdr = header.rstrip("\n") + (f"\nPose: {key}; {njumps} vision corrections spread over sigma {blend_s} s "
                                 f"(difference to the fused pose: median {np.median(err):.3f} m, max {err.max():.2f} m)"
                                 "\nColumns: t [s], x [m], y [m], yaw [rad]")
    np.savetxt(out_csv, a, delimiter=",", fmt=["%.3f", "%.4f", "%.4f", "%.5f"], header=hdr, comments="# ")
    return {"rows": len(a), "corrections": njumps, "median_m": float(np.median(err)), "max_m": float(err.max()),
            "x": [float(q[:, 0].min()), float(q[:, 0].max())], "y": [float(q[:, 1].min()), float(q[:, 1].max())]}
