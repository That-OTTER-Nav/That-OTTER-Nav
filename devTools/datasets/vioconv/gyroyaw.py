"""How wrong an FRC robot's gyro yaw gets during a match, measured against AprilTags in real logs.

Per match: tag yaw - gyro yaw at frames where the robot barely turns (so latency doesn't matter),
medians over 5 s, then a robust fit  offset + drift * time + scale * (yaw turned so far).
Time alone is not enough: a gyro that is 1 % off per turn looks like 0.1 deg/s of drift in a match
with many turns one way.

- hits: yaw before and after each horizontal acceleration peak over 2 g, against the same
  difference at random moments, which is what the tags' own noise gives;
- start heading: the heading the robot code set (wheel odometry) minus the tags, in the first
  4 s of auto. It includes camera mounting error, so it is an upper bound.

Only logs with raw tag poses and their capture times qualify: WHS-FRC-3467 2026 (Pigeon 2, two or
more tags within 4 m) and frc2204 2024 (ADIS16470, tags within 3 m).
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor

import numpy as np

from . import frclogs
from .wpilog import WpiLog

SOURCES = ("whs3467_2026", "frc2204_2024")
STILL = 0.15  # rad/s
HIT_G = 2.0


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def _at(series, t):
    """Index of the value in force at t (logs hold a value until it changes), -1 before the first."""
    return np.searchsorted(series.t, t + 1e-9, side="right") - 1


def _tags(name, log):
    """(capture time, yaw, tags, distance) rows and the wheel-odometry pose series, or None."""
    if name == "whs3467_2026":
        b = "/RealOutputs/PoseEstimator/Vision/"
        keys = [b + k for k in ("ObservationPose", "TimestampSeconds", "SeenTagIds", "AvgTagDistanceMeters")]
        odom = "/RealOutputs/Odometry/OdometryPose"
        yaw_of = lambda v: v[:, 2]
    else:
        b = "/AprilTagVision/Inst0/"
        keys = [b + k + "/0" for k in ("estimatedPose", "captureTimestamp", "tagIDs", "averageTagDistance")]
        odom = "/RealOutputs/Odometry/Drive"
        yaw_of = lambda v: np.radians(v[:, 5])
    s = log.read([*keys, odom])
    if any(k not in s or len(s[k].t) < 5 for k in keys):
        return None
    pose, cap, ids, dist = (s[k] for k in keys)
    i, j, k = _at(pose, cap.t), _at(ids, cap.t), _at(dist, cap.t)
    ok = (i >= 0) & (j >= 0) & (k >= 0)
    n = np.array([len(np.atleast_1d(ids.v[q])) for q in j])
    return np.column_stack([cap.v, yaw_of(np.asarray(pose.v)[i]), n, dist.v[k]])[ok], s.get(odom)


def match(args):
    """One log's figures, or None when it isn't a match with enough tags."""
    name, path = args
    ch = frclogs.channels(path)
    if ch.yaw is None or ch.enabled is None:
        return None
    got = _tags(name, WpiLog(path))
    if got is None:
        return None
    v, odom = got
    en = ch.enabled.v > 0
    on = ch.enabled.t[np.flatnonzero(np.diff(np.r_[0, en.astype(int)]) == 1)]
    off = ch.enabled.t[np.flatnonzero(np.diff(en.astype(int)) == -1) + 1]
    if not len(on) or not len(off) or not 60 < off[-1] - on[0] < 400:
        return None
    s, e = on[0], off[-1]
    t = v[:, 0]
    gyro = lambda q: np.interp(q, ch.yaw.t, ch.yaw.v)
    rate = np.abs(gyro(t + 0.1) - gyro(t - 0.1)) / 0.2
    good = (v[:, 2] >= 2) & (v[:, 3] < 4) if name == "whs3467_2026" else v[:, 3] < 3
    m = good & (rate < STILL) & (t > s - 20) & (t < e + 3)
    if m.sum() < 20:
        return None
    o = np.argsort(t[m])
    x = t[m][o]
    r = np.degrees(np.unwrap(_wrap(v[m, 1][o] - gyro(x))))
    turned = np.degrees(gyro(x))
    f = fit(x - s, r, turned)
    if not f:
        return None
    out = {"imu": frclogs.COLLECTIONS[name].imu, "log": path.name, **f, **_start(v, good, rate, s, odom)}
    drift, scale, y0 = out.pop("_line")
    out.update(hits(ch.accel, x, r - drift * (x - s) - scale * (turned - y0), s, e))
    return out


def fit(x, r, yaw):
    """Drift (deg/s) and scale error (%) of tag - gyro yaw R (deg) at times X (s), gyro at YAW (deg)."""
    b = np.floor(x / 5)
    X = np.array([[np.median(a[b == u]) for a in (x, yaw, r)] for u in np.unique(b) if (b == u).sum() >= 3])
    if len(X) < 8 or np.ptp(X[:, 0]) < 80:
        return {}
    A = np.column_stack([X[:, 0], X[:, 1] - X[0, 1], np.ones(len(X))])
    w = np.ones(len(X))
    for _ in range(10):  # Huber
        c = np.linalg.lstsq(A * w[:, None], X[:, 2] * w, rcond=None)[0]
        w = 1 / np.sqrt(np.maximum(1, np.abs(X[:, 2] - A @ c) / 0.7))
    out = {"drift_dps": float(c[0]), "end_deg": float(np.median(X[-3:, 2]) - np.median(X[:3, 2])),
           "_line": (float(c[0]), float(c[1]), float(X[0, 1]))}
    if np.ptp(X[:, 1]) > 540:  # needs turning to tell scale from drift
        out["scale_pct"] = float(100 * c[1])
    return out


def _start(v, good, rate, s, odom):
    k = good & (v[:, 0] > s + 0.2) & (v[:, 0] < s + 4) & (rate < 0.3)
    if odom is None or k.sum() < 3:
        return {}
    h = np.degrees(np.median(_wrap(np.interp(v[k, 0], odom.t, np.unwrap(odom.v[:, 2])) - v[k, 1])))
    return {"start_deg": float(h)} if abs(h) < 20 else {}  # beyond: the code never set a field heading


def _step(x, r, t):
    """Change of the median of R across time T, 6 s on each side, or None without enough tags."""
    b, f = (x > t - 6) & (x < t - 0.2), (x > t + 0.3) & (x < t + 6)
    return float(np.median(r[f]) - np.median(r[b])) if b.sum() >= 4 and f.sum() >= 4 else None


def hits(accel, x, r, s, e):
    """Yaw steps at acceleration peaks between S and E and at quiet random moments, and the
    largest reading (g). R has the match's drift and scale taken out."""
    if accel is None:
        return {}
    a = np.hypot(accel.v[:, 0], accel.v[:, 1]) / frclogs.G
    peaks = []
    for t in accel.t[(a > HIT_G) & (accel.t > s) & (accel.t < e)]:
        if not peaks or t > peaks[-1] + 3:
            peaks.append(t)
    rng = np.random.default_rng(0)
    quiet = [t for t in rng.uniform(s, e, 60) if not peaks or np.min(np.abs(np.array(peaks) - t)) >= 6]
    steps = lambda ts: [y for y in (_step(x, r, t) for t in ts) if y is not None]
    return {"hit_steps_deg": steps(peaks), "quiet_steps_deg": steps(quiet), "max_g": float(np.nanmax(a))}


def _stats(v):
    v = np.abs(np.array(v, float))
    return {"n": len(v), "median": float(np.median(v)), "p90": float(np.percentile(v, 90)), "max": float(v.max())} if len(v) else {"n": 0}


def summarize(matches):
    """Matches grouped by device, and those whose scale is off by over 0.5 % on their own."""
    groups = {}
    for m in matches:
        g = m["imu"] + (", scale off" if abs(m.get("scale_pct") or 0) > 0.5 and m["imu"] == "pigeon2" else "")
        groups.setdefault(g, []).append(m)
    out = {}
    for g, ms in groups.items():
        pick = lambda k: [m[k] for m in ms if k in m]
        flat = lambda k: [y for m in ms for y in m.get(k, [])]
        rms = lambda v: float(np.sqrt(np.mean(np.square(v)))) if v else None
        out[g] = {"matches": len(ms), "drift_dps": _stats(pick("drift_dps")), "scale_pct": _stats(pick("scale_pct")),
                  "start_to_end_deg": _stats(pick("end_deg")), "start_heading_deg": _stats(pick("start_deg")),
                  "hit_step_rms_deg": rms(flat("hit_steps_deg")), "hits": len(flat("hit_steps_deg")),
                  "quiet_step_rms_deg": rms(flat("quiet_steps_deg")), "max_logged_g": max(pick("max_g"), default=None)}
    return out


def run(jobs=5):
    work = [(n, p) for n in SOURCES for p in frclogs.COLLECTIONS[n].logs()]
    with ProcessPoolExecutor(jobs) as ex:
        return [m for m in ex.map(match, work) if m]
