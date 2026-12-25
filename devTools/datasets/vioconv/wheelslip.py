"""How far an FRC robot's wheel odometry drifts during a match, measured against AprilTags in logs.

Between two tag poses WINDOW seconds apart, the displacement the wheels report (turned into the
field frame with the match's median tag - odometry heading) is compared with the one the tags give.
Tag poses on a moving robot are 10-30 cm off, mostly from time stamps, so short windows measure the
tags; the windows here are long enough for slip to dominate, and `noise_m` is the same figure for a
robot that hardly moved. A constant lag per match is taken out first.

`drift` takes any poses, so a simulated run can be measured the same way with its ground truth.
Logs that qualify are gyroyaw's: WHS-FRC-3467 2026 (a field with bumps) and frc2204 2024 (flat),
both swerve.
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor

import numpy as np

from . import frclogs
from .gyroyaw import SOURCES, _at, _tags
from .wpilog import WpiLog

WINDOWS_S = (5.0, 10.0, 20.0)
LAGS_S = np.arange(-0.3, 0.11, 0.04)
RESET_M = 0.4  # one odometry step longer than this is a pose reset


def _positions(name, log):
    b = "/RealOutputs/PoseEstimator/Vision/" if name == "whs3467_2026" else "/AprilTagVision/Inst0/"
    keys = [b + "ObservationPose", b + "TimestampSeconds"] if name == "whs3467_2026" else [
        b + "estimatedPose/0", b + "captureTimestamp/0"]
    s = log.read(keys)
    pose, cap = (s[k] for k in keys)
    return cap.v, np.asarray(pose.v)[np.maximum(_at(pose, cap.t), 0)][:, :2]


def drift(t, xy, yaw, odom_t, odom, windows=WINDOWS_S):
    """{window: rows of (distance driven, error m)} of ODOM rows (x, y, yaw) against poses at T."""
    oy = np.unwrap(odom[:, 2])
    turn = np.angle(np.exp(1j * (yaw - np.interp(t, odom_t, oy))))
    c = np.angle(np.mean(np.exp(1j * turn)))
    c += np.median(np.angle(np.exp(1j * (turn - c))))
    z = (np.interp(t, odom_t, odom[:, 0]) + 1j * np.interp(t, odom_t, odom[:, 1])) * np.exp(1j * c)
    q = xy[:, 0] + 1j * xy[:, 1]
    step = np.hypot(*np.diff(odom[:, :2], axis=0).T)
    s = np.interp(t, odom_t, np.r_[0, np.cumsum(step)])
    resets = odom_t[1:][step > RESET_M]
    out = {}
    for w in windows:
        i = np.flatnonzero(t + w <= t[-1])
        j = np.searchsorted(t, t[i] + w)
        before = lambda k: np.searchsorted(resets, t[k], side="right")
        ok = (np.abs(t[j] - t[i] - w) < 0.25) & (before(i) == before(j))
        i, j = i[ok], j[ok]
        out[w] = np.column_stack([s[j] - s[i], np.abs((q[j] - q[i]) - (z[j] - z[i]))])
    return out


def match(args):
    name, path = args
    ch = frclogs.channels(path)
    log = WpiLog(path)
    got = _tags(name, log) if ch.enabled is not None else None
    if got is None or got[1] is None:
        return None
    v, od = got
    cap, xy = _positions(name, log)
    if len(xy) != len(v):
        return None
    on = _at(ch.enabled, v[:, 0])
    good = (on >= 0) & (np.asarray(ch.enabled.v)[np.maximum(on, 0)] > 0)
    good &= (v[:, 2] >= 2) & (v[:, 3] < 4) if name == "whs3467_2026" else v[:, 3] < 3
    o = np.argsort(v[good, 0])
    t, xy, yaw = v[good, 0][o], xy[good][o], v[good, 1][o]
    if len(t) < 60:
        return None
    odom = np.asarray(od.v)[:, :3]
    fit = lambda lag: np.median(np.r_[drift(t + lag, xy, yaw, od.t, odom, (1.0,))[1.0][:, 1], 9.0])
    lag = float(min(LAGS_S, key=fit))
    return {"team": name, "log": path.name, "lag_s": lag, "drift": drift(t + lag, xy, yaw, od.t, odom)}


def summarize(rows):
    """{window: figures} over a list of `drift` results."""
    out = {}
    for w in WINDOWS_S:
        a = np.vstack([r[w] for r in rows] or [np.zeros((0, 2))])
        still, m = a[:, 0] < 0.3, a[:, 0] > 0.5 * w  # moving: over 0.5 m/s on average
        if m.sum() < 20:
            continue
        e = a[m, 1]
        out[w] = {"n": int(m.sum()), "path_m": float(np.median(a[m, 0])), "median_m": float(np.median(e)),
                  "p90_m": float(np.percentile(e, 90)), "per_meter": float(np.median(e / a[m, 0])),
                  "noise_m": float(np.median(a[still, 1])) if still.sum() > 5 else None}
    return out


def run(jobs=8):
    work = [(n, p) for n in SOURCES for p in frclogs.COLLECTIONS[n].logs()]
    with ProcessPoolExecutor(jobs) as ex:
        return [m for m in ex.map(match, work) if m]
