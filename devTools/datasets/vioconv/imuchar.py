"""Characterize FRC IMUs from robot logs (PLAN.md Phase 4 step 3: the device models synthetic IMU
data is run through).

Most FRC logs record the fused yaw only (navX, Pigeon 2, ADIS16470 integrated angle), at 50 Hz or
from a 250 Hz odometry thread; some add pitch/roll and a 2- or 3-axis accelerometer at 50 Hz. From
stretches where the robot sits still (disabled, yaw and accelerometer quiet) this measures:

  - residual gyro bias after the device's own calibration: the heading drift slope of each still
    stretch. Its RMS across power-ups is the turn-on bias sigma the simulator draws.
  - heading white noise and quantization: detrended yaw residual, smallest yaw step.
  - Allan deviation of the yaw rate (from the angle), pooled over every stretch of a collection,
    fitted with the standard terms: white angle noise Q, angle random walk N (gyro noise density),
    bias instability B, rate random walk K.
  - update rate actually delivered: how often consecutive samples differ while the robot moves.
  - accelerometer (when logged): leveled by the mount rotation estimated from its mean reading
    while still (see mount_rotation; gravity-free outputs are left alone), then per-axis noise, Allan deviation (velocity random walk), and the
    vibration RMS while driving, in the band the log can see (below its Nyquist).

Limits: a 50 Hz log sees noise only below 25 Hz, after the device's own filtering, so short-tau
Allan values describe what the coprocessor receives, not the raw sensor. Devices that re-zero
their bias when still (navX auto-calibration) hide long-tau drift while still; the fitted B and K
are lower bounds for them.
"""

from __future__ import annotations

import json
import warnings
from dataclasses import asdict, dataclass, field

import numpy as np
from scipy.optimize import nnls

from .frclogs import COLLECTIONS, Channels, channels, held

MIN_STILL_S = 20.0
TRIM_S = 2.0
TAUS = np.logspace(np.log10(0.02), np.log10(60.0), 40)


@dataclass
class Still:
    t0: float
    t1: float
    drift_dps: float        # heading drift slope, deg/s
    resid_deg: float        # detrended yaw residual std
    step_deg: float         # smallest nonzero yaw step
    accel_mean: list | None = None  # m/s^2 per axis
    accel_std: list | None = None


@dataclass
class LogResult:
    log: str
    yaw_key: str
    yaw_rate_hz: float
    update_hz: float | None
    stills: list = field(default_factory=list)
    vib: dict | None = None
    avar: list = field(default_factory=list)       # (log10 tau, avar * n, n) over still stretches
    avar_acc: list = field(default_factory=list)   # (axis, log10 tau, avar * n, n)
    mount: dict | None = None                      # accelerometer mounting, see mount_rotation


def uniform(t, v, dt):
    """Sample-and-hold resampling on a uniform grid (logs drop repeated values)."""
    g = np.arange(t[0], t[-1], dt)
    i = np.clip(np.searchsorted(t, g, side="right") - 1, 0, len(t) - 1)
    return g, v[i]


def still_mask(ch: Channels, g, dt, yaw_u):
    """Robot still: disabled (when known), yaw range over 1 s under 0.05 deg, accelerometer quiet."""
    w = max(1, int(round(1.0 / dt)))
    from scipy.ndimage import maximum_filter1d, minimum_filter1d

    rng = maximum_filter1d(yaw_u, w) - minimum_filter1d(yaw_u, w)
    m = rng < np.radians(0.05)
    if ch.enabled is not None:
        m &= held(ch.enabled, g) < 0.5
    if ch.accel is not None:
        a = ch.accel.v
        mag = np.nanmax(np.abs(a - np.nanmedian(a, 0)), 1)
        ai = np.clip(np.searchsorted(ch.accel.t, g) - 1, 0, len(mag) - 1)
        m &= maximum_filter1d(np.nan_to_num(mag[ai]), w) < 0.05 * 9.81
    return m


def segments(mask, g, min_s=MIN_STILL_S, trim_s=TRIM_S):
    d = np.diff(np.r_[0, mask.astype(int), 0])
    starts, ends = np.flatnonzero(d == 1), np.flatnonzero(d == -1)
    out = []
    for a, b in zip(starts, ends):
        t0, t1 = g[a] + trim_s, g[b - 1] - trim_s
        if t1 - t0 >= min_s:
            out.append((t0, t1))
    return out


def avar_from_angle(theta, dt, taus=TAUS):
    """Overlapping Allan variance of the rate, computed from the integrated angle. Returns
    (tau, avar, n_terms) for the taus that fit in the record."""
    n = len(theta)
    out = []
    for tau in taus:
        m = int(round(tau / dt))
        if m < 1 or 2 * m >= n // 2:
            continue
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        out.append((m * dt, np.mean(d ** 2) / (2 * (m * dt) ** 2), len(d)))
    return out


def fit_allan(tau, av, w=None):
    """NNLS fit of sigma^2(tau) = 3Q^2/tau^2 + N^2/tau + (2 ln2/pi) B^2 + K^2 tau/3 (rad/s units)."""
    tau, av = np.asarray(tau), np.asarray(av)
    ok = av > 0
    tau, av = tau[ok], av[ok]
    w = None if w is None else np.asarray(w)[ok]
    A = np.stack([1 / tau ** 2, 1 / tau, np.ones_like(tau), tau], 1)
    # Fit in relative terms: each point weighted by 1/avar so all decades count.
    W = 1 / np.asarray(av) if w is None else w
    c, _ = nnls(A * W[:, None], np.asarray(av) * W)
    return {
        "angle_white_rad": float(np.sqrt(c[0] / 3)),
        "arw_rad_s_rthz": float(np.sqrt(c[1])),           # = gyro_noise_density
        "bias_instability_rad_s": float(np.sqrt(c[2] * np.pi / (2 * np.log(2)))),
        "rrw_rad_s2_rthz": float(np.sqrt(3 * c[3])),        # = gyro_random_walk
    }


def update_rate(ch: Channels, rate):
    """Distinct-value rate while enabled and turning: how often the device delivers a new yaw."""
    t, v = ch.yaw.t, ch.yaw.v
    dv = np.abs(np.diff(v))
    # Turning faster than 10 deg/s over 0.2 s: every fresh device sample then differs from the last.
    k = max(2, int(round(0.2 * rate)))
    turn = np.abs(v[k:] - v[:-k]) > np.radians(10.0) * k / rate
    moving = np.r_[turn, np.zeros(len(dv) - len(turn), bool)]
    if ch.enabled is not None:
        moving &= held(ch.enabled, t[1:]) > 0.5
    sel = moving & (np.diff(t) < 3 / rate)
    if sel.sum() < 200:
        return None
    return float(rate * np.mean(dv[sel] > 1e-9))


def vibration(ch: Channels, stills):
    """Accelerometer high-passed (> 2 Hz) RMS while enabled and moving vs while still."""
    if ch.accel is None:
        return None
    t, a = ch.accel.t, ch.accel.v
    dt = float(np.median(np.diff(t)))
    g, au = uniform(t, a, dt)
    from scipy.signal import butter, sosfiltfilt

    sos = butter(2, 2.0, "highpass", fs=1 / dt, output="sos")
    hp = np.stack([sosfiltfilt(sos, np.nan_to_num(au[:, k])) if np.isfinite(au[:, k]).any() else np.full(len(g), np.nan)
                   for k in range(3)], 1)
    en = held(ch.enabled, g) > 0.5 if ch.enabled is not None else np.ones(len(g), bool)
    yaw_rate = np.abs(np.gradient(np.interp(g, ch.yaw.t, ch.yaw.v), dt)) if ch.yaw is not None else np.zeros(len(g))
    moving = en & (yaw_rate > 0.05)
    out = {"rate_hz": 1 / dt, "axes": [k for k in range(3) if np.isfinite(au[:, k]).any()]}
    if moving.sum() > 100:
        out["moving_rms"] = [float(np.sqrt(np.nanmean(hp[moving, k] ** 2))) for k in range(3)]
        out["moving_p99_abs"] = [float(np.nanpercentile(np.abs(hp[moving, k]), 99)) for k in range(3)]
        out["moving_s"] = float(moving.sum() * dt)
    return out


def mount_rotation(mean):
    """Rotation that levels an accelerometer, from its mean reading while still.

    A raw accelerometer reads +g along world up when still; a tilted mount spreads that over its
    axes. Returns (R, info) with R mapping sensor axes to a level frame (gravity on +z). If all
    three axes are logged and the mean is far below g, the device already removed gravity (e.g.
    navX world-frame linear acceleration): R is identity. With z not logged (2-axis logs), z is
    taken as +sqrt(g^2 - x^2 - y^2), i.e. mounted upright with a small tilt."""
    from .frclogs import G

    m = np.asarray(mean, float).copy()
    info = {"mean_m_s2": [None if not np.isfinite(v) else float(v) for v in m]}
    if np.isfinite(m).all() and np.linalg.norm(m) < 0.3 * G:
        info.update(gravity_removed=True, tilt_deg=None)
        return np.eye(3), info
    assumed_z = not np.isfinite(m[2])
    if assumed_z:
        xy = np.hypot(m[0], m[1])
        if xy >= G:
            info.update(gravity_removed=None, tilt_deg=None)
            return np.eye(3), info
        m[2] = np.sqrt(G ** 2 - xy ** 2)
    u = m / np.linalg.norm(m)
    z = np.array([0.0, 0.0, 1.0])
    v, c = np.cross(u, z), float(u @ z)
    if np.linalg.norm(v) < 1e-12:
        R = np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    else:
        K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R = np.eye(3) + K + K @ K / (1 + c)
    info.update(gravity_removed=False, tilt_deg=float(np.degrees(np.arccos(np.clip(c, -1, 1)))),
                assumed_z=bool(assumed_z), gravity_m_s2=float(np.linalg.norm(m)))
    return R, info


def level(accel, R, z_fill=None):
    """Apply R to (n, 3) readings; a missing (NaN) z is filled with z_fill before rotating and the
    leveled z stays NaN, since its time variation was never logged."""
    a = np.asarray(accel, float).copy()
    missing_z = ~np.isfinite(a[:, 2]).any()
    if missing_z:
        a[:, 2] = z_fill if z_fill is not None else 0.0
    out = a @ R.T
    if missing_z:
        out[:, 2] = np.nan
    return out


def analyze_log(path) -> LogResult | None:
    ch = channels(path)
    if ch.yaw is None or len(ch.yaw.t) < 500:
        return None
    dt = float(np.median(np.diff(ch.yaw.t)))
    rate = 1 / dt
    g, yu = uniform(ch.yaw.t, ch.yaw.v, dt)
    res = LogResult(str(path), ch.yaw.key, rate, update_rate(ch, rate))
    segs = segments(still_mask(ch, g, dt, yu), g)
    raw_accel = None
    if ch.accel is not None and segs:
        # Level the accelerometer by its mean reading while still (mount tilt), before the noise,
        # Allan and vibration measurements, so they are in a level frame (gravity on +z).
        raw_accel = ch.accel.v
        sel = np.zeros(len(ch.accel.t), bool)
        for t0, t1 in segs:
            sel |= (ch.accel.t >= t0) & (ch.accel.t <= t1)
        if sel.sum() > 50:
            R, res.mount = mount_rotation(np.nanmean(raw_accel[sel], 0))
            zf = None
            if res.mount.get("assumed_z"):
                m = np.nanmean(raw_accel[sel], 0)
                zf = float(np.sqrt(max(res.mount["gravity_m_s2"] ** 2 - m[0] ** 2 - m[1] ** 2, 0.0)))
            ch.accel.v = level(raw_accel, R, zf)
    for t0, t1 in segs:
        s = (g >= t0) & (g <= t1)
        tt, th = g[s], yu[s]
        p = np.polyfit(tt - tt[0], th, 1)
        r = th - np.polyval(p, tt - tt[0])
        steps = np.abs(np.diff(th))
        steps = steps[steps > 1e-9]
        st = Still(t0, t1, float(np.degrees(p[0])), float(np.degrees(r.std())),
                   float(np.degrees(np.percentile(steps, 5))) if len(steps) > 10 else float("nan"))
        if ch.accel is not None:
            w = (ch.accel.t >= t0) & (ch.accel.t <= t1)
            if w.sum() > 50:
                st.accel_mean = np.nanmean(raw_accel[w], 0).tolist()  # as logged (mount tilt included)
                st.accel_std = np.nanstd(ch.accel.v[w], 0).tolist()   # leveled
        res.stills.append(st)
        for tau, av, n in avar_from_angle(th, dt):
            res.avar.append((round(float(np.log10(tau)), 2), av * n, n))
        if ch.accel is not None:
            da = float(np.median(np.diff(ch.accel.t)))
            ga, au = uniform(ch.accel.t, ch.accel.v, da)
            sa = (ga >= t0) & (ga <= t1)
            for ax in range(3):
                x = au[sa, ax]
                if len(x) < 100 or not np.isfinite(x).all():
                    continue
                vel = np.cumsum(x - x.mean()) * da  # Allan variance of accel from integrated velocity
                for tau, av, n in avar_from_angle(vel, da):
                    res.avar_acc.append((ax, round(float(np.log10(tau)), 2), av * n, n))
    res.vib = vibration(ch, res.stills)
    return res


def _safe(path):
    warnings.simplefilter("ignore", RuntimeWarning)  # all-NaN axes (2-axis accelerometers)
    try:
        return analyze_log(path), None
    except Exception as e:  # a corrupt or truncated log should not stop the run
        return None, f"{type(e).__name__}: {e}"


def characterize(name: str, max_logs: int | None = None, progress=print, workers: int = 6) -> dict:
    """Run every log of a collection; returns the summary (with per-log results)."""
    from concurrent.futures import ProcessPoolExecutor

    col = COLLECTIONS[name]
    logs = [p for p in col.logs() if p.stat().st_size > 1e6][:max_logs]
    per_log, pooled, pooled_acc = [], {}, {}
    with ProcessPoolExecutor(workers) as ex:
        for i, (p, (r, err)) in enumerate(zip(logs, ex.map(_safe, logs))):
            if err and progress:
                progress(f"  skip {p.name}: {err}")
            if r is None:
                continue
            per_log.append(r)
            for k, a, n in r.avar:
                x = pooled.get(k, (0.0, 0))
                pooled[k] = (x[0] + a, x[1] + n)
            for ax, k, a, n in r.avar_acc:
                x = pooled_acc.get((ax, k), (0.0, 0))
                pooled_acc[(ax, k)] = (x[0] + a, x[1] + n)
            if progress and (i % 20 == 0 or i == len(logs) - 1):
                progress(f"  {i + 1}/{len(logs)} {p.name}: {len(r.stills)} still stretches")
    return summarize(col, per_log, pooled, pooled_acc)


def summarize(col, per_log, pooled, pooled_acc) -> dict:
    stills = [s for r in per_log for s in r.stills]
    out = {"collection": col.name, "repo": col.repo, "license": col.license, "use": col.use,
           "device": col.imu, "device_source": col.imu_source, "logs": len(per_log),
           "still_stretches": len(stills), "still_s": float(sum(s.t1 - s.t0 for s in stills))}
    rates = [r.yaw_rate_hz for r in per_log]
    ups = [r.update_hz for r in per_log if r.update_hz]
    out["yaw_log_rate_hz"] = float(np.median(rates)) if rates else None
    out["yaw_update_hz"] = float(np.median(ups)) if ups else None
    if stills:
        drift = np.array([s.drift_dps for s in stills])
        out["drift_dps_rms"] = float(np.sqrt(np.mean(drift ** 2)))
        out["drift_dps_p50_abs"] = float(np.median(np.abs(drift)))
        out["drift_dps_p95_abs"] = float(np.percentile(np.abs(drift), 95))
        out["resid_deg_median"] = float(np.median([s.resid_deg for s in stills]))
        steps = [s.step_deg for s in stills if np.isfinite(s.step_deg)]
        out["yaw_step_deg_median"] = float(np.median(steps)) if steps else None
    if pooled:
        ks = sorted(pooled)
        tau = 10 ** np.array(ks)
        av = np.array([pooled[k][0] / pooled[k][1] for k in ks])
        out["allan_yaw"] = {"tau_s": tau.tolist(), "adev_rad_s": np.sqrt(av).tolist()}
        out["allan_yaw_fit"] = fit_allan(tau, av)
    if pooled_acc:
        out["allan_accel"] = {}
        out["allan_accel_fit"] = {}
        for ax in sorted({k[0] for k in pooled_acc}):
            ks = sorted(k[1] for k in pooled_acc if k[0] == ax)
            tau = 10 ** np.array(ks)
            av = np.array([pooled_acc[(ax, k)][0] / pooled_acc[(ax, k)][1] for k in ks])
            out["allan_accel"]["xyz"[ax]] = {"tau_s": tau.tolist(), "adev_m_s2": np.sqrt(av).tolist()}
            f = fit_allan(tau, av)
            out["allan_accel_fit"]["xyz"[ax]] = {"vrw_m_s2_rthz": f["arw_rad_s_rthz"],
                                                 "bias_instability_m_s2": f["bias_instability_rad_s"],
                                                 "arw_m_s3_rthz": f["rrw_rad_s2_rthz"],
                                                 "white_vel_m_s": f["angle_white_rad"]}
        acc_std = [s.accel_std for s in stills if s.accel_std]
        if acc_std:
            out["accel_still_std_m_s2"] = np.nanmedian(np.array(acc_std, float), 0).tolist()
    vib = [r.vib for r in per_log if r.vib and "moving_rms" in r.vib]
    if vib:
        out["vibration"] = {
            "rate_hz": float(np.median([v["rate_hz"] for v in vib])),
            "band_hz": [2.0, float(np.median([v["rate_hz"] for v in vib])) / 2],
            "moving_rms_m_s2": np.nanmedian(np.array([v["moving_rms"] for v in vib], float), 0).tolist(),
            "moving_p99_m_s2": np.nanmedian(np.array([v["moving_p99_abs"] for v in vib], float), 0).tolist(),
            "moving_s": float(sum(v["moving_s"] for v in vib)),
        }
    mounts = [r.mount for r in per_log if r.mount]
    if mounts:
        tilts = [m["tilt_deg"] for m in mounts if m.get("tilt_deg") is not None]
        out["accel_mount"] = {
            "logs": len(mounts),
            "gravity_removed_logs": sum(1 for m in mounts if m.get("gravity_removed")),
            "tilt_deg_median": float(np.median(tilts)) if tilts else None,
            "tilt_deg_max": float(np.max(tilts)) if tilts else None,
            "z_assumed": any(m.get("assumed_z") for m in mounts),
        }
    out["per_log"] = [{"log": r.log, "yaw_rate_hz": r.yaw_rate_hz, "update_hz": r.update_hz, "mount": r.mount,
                       "stills": [asdict(s) for s in r.stills]} for r in per_log]
    return out


def dumps(summary) -> str:
    return json.dumps(summary, indent=1, default=float)
