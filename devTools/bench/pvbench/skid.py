"""Wheel skid compensation for a swerve drive, and what it is worth in WPILib's pose estimator.

    python -m pvbench.skid extract CACHE                      # module data of team 3467's 2026 matches
    python -m pvbench.skid logs CACHE                         # odometry with and without it, against tags
    python -m pvbench.skid fuse CACHE LIBRARY RESULTS [--mild] [--csv FILE]  # with tags and VIO, simulated drives
    python -m pvbench.skid split CACHE LIBRARY RESULTS        # the same drives by time without a tag, and by path

Two methods. Both take the turning out of each module's motion; what is left must be the same for all.

- `orbit`, by Orbit 1690 (Software Sessions part II, 2024): if the fastest module is much faster than
  the slowest, the fast ones are spinning; leave them out.
- `friction`, ours, what photon-lib's SwerveSlipCompensator does: a driven wheel that slips turns too
  fast, so slower modules count for more; and tires cannot speed the robot up or slow it down by more
  than friction allows, so neither can the estimate, even if every wheel spins.

Either can also have the odometry trusted less for a moment after a skid.

`fuse` has no recording with wheels and VIO together, so it builds the wheels: the drive's true
motion, plus how far each real module was off in the matches at similar speed and turning, plus slip
that all modules share, which no such rule can see. SLIP sets both to give the drift `logs` measures.
RESULTS is a pvbench.simlib output with the systems `vio_tags_shipped` and the tag detections.
Results and caveats: SKID.md.
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from . import simlib, tagfusion  # also puts devTools/sim on the path

DT = 0.02  # robot loop
MODULES = 0.385 / np.sqrt(2) * np.array([[1, 1], [1, -1], [-1, 1], [-1, -1]])  # 3467's, fitted to its logs
RATIO, GAP_MPS, FLOOR_MPS = 1.5, 0.3, 0.1
FRICTION, SPREAD_MPS = 1.1, 0.4  # chosen on two of the five events, see SKID.md
G = 9.80665
DOUBT_S, DOUBT = 0.25, 1 / 3  # after a skid, vision deviations are divided by 3 for this long
WINDOW_S = 5.0
TUNED_ON = ("mawor", "hopper")  # events
PIECE = 25  # loops per piece of real module error
SLIP = {"measured": (0.8, 0.6), "mild": (0.4, 0.3)}  # shared slip, share of the real module error
LATENCY_S = 0.05  # assumed, from image to robot
VIO_STD = np.array([0.03, 0.03, 0.01])  # assumed


def translation(moves, turns):
    """Module displacements (n, 4, 2) in the robot's frame without the part that TURNS (rad) cause."""
    return moves - turns[:, None, None] * np.stack([-MODULES[:, 1], MODULES[:, 0]], 1)


def orbit(moves, ratio=RATIO):
    """(robot displacement (n, 2), skidding (n,)) from the modules' translation."""
    s = np.linalg.norm(moves, axis=2) / DT
    slowest = s.min(1)[:, None]
    ok = ~((s > ratio * np.maximum(slowest, FLOOR_MPS)) & (s - slowest > GAP_MPS))
    return np.einsum("nij,ni->nj", moves, ok / ok.sum(1)[:, None]), ~ok.all(1)


def friction(moves, yaw, mu=FRICTION, spread=SPREAD_MPS):
    """As `orbit`; YAW (n + 1,) at the loops' ends. The speed is kept in the field's frame."""
    mid = (yaw[1:] + yaw[:-1]) / 2
    s = np.linalg.norm(moves, axis=2) / DT
    w = np.exp(-(s - s.min(1)[:, None]) / spread)
    wheels = _rot(mid, np.einsum("nij,ni->nj", moves, w / w.sum(1)[:, None])) / DT
    v, out, slipping = np.zeros(2), np.zeros_like(wheels), np.ptp(s, axis=1) > spread
    for i, z in enumerate(wheels):
        d = z - v
        k = mu * G * DT / max(np.hypot(*d), 1e-9)
        slipping[i] |= k < 1
        v = out[i] = v + min(k, 1) * d
    return _rot(-mid, out) * DT, slipping


def _rot(a, v):
    c, s = np.cos(a), np.sin(a)
    return np.stack([c * v[..., 0] - s * v[..., 1], s * v[..., 0] + c * v[..., 1]], -1)


def _path(yaw, moves):
    """Field positions from loop displacements in the robot's frame; YAW at the loops' ends."""
    return np.r_[[[0, 0]], np.cumsum(_rot((yaw[1:] + yaw[:-1]) / 2, moves), 0)]


# --- Real matches ----------------------------------------------------------------------------------


def _hold(s, t):
    return np.searchsorted(s.t, t + 1e-9, side="right") - 1


def _samples(log, stamps, values):
    """Rows (time, values...) of arrays logged once per loop. AdvantageKit logs an array only when it
    changes, so each loop's stamps are paired with the arrays then in force."""
    st, out = log[stamps], []
    at = [_hold(log[k], st.t) for k in values]
    for r in range(len(st.t)):
        if any(i[r] < 0 for i in at):
            continue
        t = np.ravel(st.v[r])
        c = [np.ravel(log[k].v[i[r]]) for k, i in zip(values, at)]
        # standing still, one value may have been logged with another number of samples
        c = [x if len(x) == len(t) else np.full(len(t), x[-1]) if len(x) and np.ptp(x) < 1e-3 else None for x in c]
        if len(t) and all(x is not None for x in c):
            out.append(np.column_stack([t, *c]))
    return np.concatenate(out)


def _extract(path, out):
    from vioconv.wpilog import WpiLog

    b, d = "/RealOutputs/PoseEstimator/Vision/", "/Drive/"
    tag = [b + k for k in ("ObservationPose", "TimestampSeconds", "SeenTagIds", "AvgTagDistanceMeters")]
    odom, enabled = "/RealOutputs/Odometry/OdometryPose", "/DriverStation/Enabled"
    mod = [[f"{d}Module{i}/Odometry{k}" for k in ("Timestamps", "DrivePositionsRad", "TurnPositions")] for i in range(4)]
    gyro = [d + "Gyro/OdometryYawTimestamps", d + "Gyro/OdometryYawPositions"]
    need = [*tag, odom, enabled, *sum(mod, []), *gyro]
    s = WpiLog(path).read(need)
    if any(k not in s or len(s[k].t) < 5 for k in need):
        return f"{path.name}: no tags or modules"
    pose, cap, ids, dist = (s[k] for k in tag)
    i, j, k = (_hold(x, cap.t) for x in (pose, ids, dist))
    ok = (i >= 0) & (j >= 0) & (k >= 0)
    n = np.array([len(np.atleast_1d(ids.v[q])) for q in j])
    P = np.asarray(pose.v)[i]
    # time, x, y, yaw, tags, distance
    rows = {"tags": np.column_stack([cap.v, P, n, dist.v[k]])[ok], "gyro": _samples(s, gyro[0], gyro[1:]),
            "odometry": np.column_stack([s[odom].t, np.asarray(s[odom].v)[:, :2]]),
            "enabled": np.column_stack([s[enabled].t, s[enabled].v])}
    np.savez(Path(out) / f"{path.name.split('.')[0]}.npz", **rows,
             **{f"module{i}": _samples(s, m[0], m[1:]) for i, m in enumerate(mod)})
    return f"{path.name}: ok"


def _on(z, t):
    e = z["enabled"]
    return e[np.maximum(np.searchsorted(e[:, 0], t, side="right") - 1, 0), 1] > 0


def load(path):
    """(archive, loop times, gyro yaw at them, module translations per loop) of an extracted match."""
    z = np.load(path)
    T = np.arange(z["module0"][0, 0], z["module0"][-1, 0], DT)
    yaw = np.interp(T, z["gyro"][:, 0], np.unwrap(z["gyro"][:, 1]))
    u = np.zeros((len(T) - 1, 4, 2))
    for i in range(4):
        a = z[f"module{i}"]
        a = a[np.r_[True, np.diff(a[:, 0]) > 1e-4]]
        turned = np.diff(np.interp(T, a[:, 0], a[:, 1]))
        ang = np.interp((T[1:] + T[:-1]) / 2, a[:, 0], np.unwrap(a[:, 2]))
        u[:, i] = turned[:, None] * np.column_stack([np.cos(ang), np.sin(ang)])
    # the wheel's radius as the robot's own odometry had it
    P = _path(yaw, u.mean(1))
    O = np.column_stack([np.interp(T, z["odometry"][:, 0], z["odometry"][:, k]) for k in (1, 2)])
    a, b = (np.linalg.norm(q[20:] - q[:-20], axis=1) for q in (P, O))
    ok = (a > 6) & (b < 2.5)
    u *= np.median(b[ok] / a[ok]) if ok.sum() > 100 else 0.0508
    u[np.linalg.norm(u, axis=2).max(1) > 0.16] = 0  # 8 m/s: an encoder reset
    return z, T, yaw, translation(u, np.diff(yaw))


def _windows(t, xy, yaw, T, path, path_yaw, w):
    """Displacements over W s as complex numbers: (odometry, tags)."""
    turn = np.angle(np.exp(1j * (yaw - np.interp(t, T, path_yaw))))
    c = np.angle(np.mean(np.exp(1j * turn)))
    c += np.median(np.angle(np.exp(1j * (turn - c))))
    z = (np.interp(t, T, path[:, 0]) + 1j * np.interp(t, T, path[:, 1])) * np.exp(1j * c)
    q = xy[:, 0] + 1j * xy[:, 1]
    i = np.flatnonzero(t + w <= t[-1])
    j = np.searchsorted(t, t[i] + w)
    ok = np.abs(t[j] - t[i] - w) < 0.25
    return z[j[ok]] - z[i[ok]], q[j[ok]] - q[i[ok]]


def _length_ratio(odo, true):
    return np.median((true * np.conj(odo)).real / np.maximum(np.abs(odo), 0.1) ** 2)


def _match(path):
    z, T, yaw, moves = load(path)
    tags = z["tags"]
    tags = tags[_on(z, tags[:, 0]) & (tags[:, 4] >= 2) & (tags[:, 5] < 4)]
    tags = tags[np.argsort(tags[:, 0])]
    if len(tags) < 60:
        return None
    tags = tags[:: len(tags) // 1500 + 1]
    est = {"plain": moves.mean(1), "orbit": orbit(moves)[0], "friction": friction(moves, yaw)[0]}
    paths = {n: _path(yaw, m) for n, m in est.items()}
    look = lambda lag, p, w: _windows(tags[:, 0] + lag, tags[:, 1:3], tags[:, 3], T, p, yaw, w)
    err = lambda lag, p: np.median(np.r_[np.abs(np.subtract(*look(lag, p, 1.0))), 9.0])
    out = {}
    for n, p in paths.items():
        lag = min(np.arange(-0.3, 0.31, 0.02), key=lambda x: err(x, p))  # tag times are off, by match
        odo, true = look(lag, p, WINDOW_S)
        k = (np.abs(true) > 0.25 * WINDOW_S) & (np.abs(true) < 25)
        out[n] = odo[k], true[k]
    return out, any(e in Path(path).stem for e in TUNED_ON)


def logs(cache, jobs):
    with ProcessPoolExecutor(jobs) as ex:
        rs = [r for r in ex.map(_match, sorted(Path(cache).glob("*.npz"))) if r]
    own = lambda q: np.abs(q[1] - _length_ratio(*q) * q[0])  # with the wheel size that suits it best
    print(f"Drift over {WINDOW_S:g} s, medians. Better: matches better than plain, than orbit (mean of the median drift)")
    for what, part in (("all", rs), ("not tuned on", [r for r in rs if not r[1]])):
        print(f" {what}: {len(part)} matches")
        for n in rs[0][0]:
            odo, true = (np.concatenate([r[0][n][k] for r in part]) for k in (0, 1))
            e = np.abs(true - odo)
            med = {k: np.array([np.median(np.abs(np.subtract(*r[0][k]))) for r in part]) for k in rs[0][0]}
            print(f"  {n:9s} {np.median(e):.3f} m, {100 * np.median(e / np.abs(true)):.1f} % of the displacement; true / measured length "
                  f"{_length_ratio(odo, true):.3f}; own best wheel size {np.median(np.concatenate([own(r[0][n]) for r in part])):.3f} m; better "
                  f"{np.sum(med[n] < med['plain'])}, {np.sum(med[n] < med['orbit'])}")


# --- Simulated drives ------------------------------------------------------------------------------


def _pieces(path):
    """Half seconds of a match: (speed at the start, over it, at the end, turning), and how far each
    module was from the robot's motion as `friction` has it, along and across the direction of travel."""
    z, T, yaw, moves = load(path)
    m, _ = friction(moves, yaw)
    on, w = _on(z, T[1:]), np.abs(np.diff(yaw)) / DT
    F, D = [], []
    for k in range(0, len(m) - PIECE, PIECE):
        q = slice(k, k + PIECE)
        if on[q].all():
            s = np.linalg.norm(m[q], axis=1) / DT
            F.append(_feature(s, w[q]))
            D.append(_rot(-_course(m[q] / DT, s)[:, None], moves[q] - m[q][:, None]))
    return np.array(F).reshape(-1, 4), np.array(D, np.float32).reshape(-1, PIECE, 4, 2)


def _feature(speed, turning):
    return [speed[:5].mean(), speed.mean(), speed[-5:].mean(), 0.3 * turning.mean()]


def _course(v, speed):
    return np.where(speed > 0.1, np.arctan2(v[:, 1], v[:, 0]), 0)


def wheels(src, t0, t1, F, D, slip, rng):
    """(loop times, module translations (n, 4, 2)) that a slipping swerve drive measures on SRC."""
    shared, share = slip
    t = t0 + np.arange(int((t1 - t0) / DT) + 1) * DT
    mid = (t[1:] + t[:-1]) / 2
    v = simlib._motion(str(src)).trajectory.chassis_planar_velocity(mid)[0]
    gain, side, at = np.zeros(len(mid)), np.zeros(len(mid)), t0
    while (at := at + rng.exponential(1 / 0.6)) < t1:
        k = (mid >= at) & (mid < at + rng.uniform(0.2, 1.0))
        gain[k] += shared * rng.uniform(-0.6, 0.6)
        side[k] += shared * np.radians(20) * rng.normal()
    body = _rot(side, v[:, :2]) * ((1 + gain) * (1 + rng.normal(0, 0.02)))[:, None] * DT
    speed = np.linalg.norm(v[:, :2], axis=1)
    off = np.zeros((len(mid), 4, 2))
    for k in range(0, len(mid), PIECE):
        q = slice(k, min(k + PIECE, len(mid)))
        far = ((F - _feature(speed[q], np.abs(v[q, 2]))) ** 2).sum(1)
        off[q] = share * D[rng.choice(np.argpartition(far, 12)[:12])][: q.stop - k]
    return t, body[:, None] + _rot(_course(v, speed)[:, None], off)


def estimate(t, moves, gyro, start, vision, doubt=None):
    """WPILib's SwerveDrive4PoseEstimator over robot loops at T: poses (n, 3).

    MOVES: robot displacement per loop, in its frame. The estimator is fed the module positions of a
    robot that moved so, which is how compensated odometry gets into it without changing WPILib.
    VISION: (capture time, arrival time, pose, deviations) by arrival. DOUBT: loops with a skid."""
    from wpimath.estimator import SwerveDrive4PoseEstimator
    from wpimath.geometry import Pose2d, Rotation2d, Translation2d
    from wpimath.kinematics import SwerveDrive4Kinematics, SwerveModulePosition

    dist = np.zeros(4)
    positions = lambda ang: tuple(SwerveModulePosition(d, Rotation2d(a)) for d, a in zip(dist, ang))
    e = SwerveDrive4PoseEstimator(SwerveDrive4Kinematics(*(Translation2d(*r) for r in MODULES)), Rotation2d(gyro[0]),
                                  positions(np.zeros(4)), Pose2d(*start), (0.1, 0.1, 0.1), (0.9, 0.9, 0.9))
    out, m, last = np.zeros((len(t), 3)), 0, -np.inf
    out[0] = start
    for i in range(1, len(t)):
        d = moves[i - 1] + (gyro[i] - gyro[i - 1]) * np.stack([-MODULES[:, 1], MODULES[:, 0]], 1)
        dist += np.linalg.norm(d, axis=1)
        e.updateWithTime(t[i], Rotation2d(gyro[i]), positions(np.arctan2(d[:, 1], d[:, 0])))
        if doubt is not None and doubt[i - 1]:
            last = t[i]
        k = DOUBT if t[i] - last < DOUBT_S else 1.0
        while m < len(vision) and vision[m][1] <= t[i]:
            taken, _, z, std = vision[m]
            m += 1
            if taken >= t[0]:
                e.addVisionMeasurement(Pose2d(*z), taken, (std[0] * k, std[1] * k, std[2]))
        p = e.getEstimatedPosition()
        out[i] = p.X(), p.Y(), p.rotation().radians()
    return out


def _drive(src, slip, results, draws):
    """Mean errors over DRAWS of the slip, and the drift of the odometry in all of them."""
    got = [_draw(src, *_PIECES, slip, results, i) for i in range(draws)]
    if got[0] is None:
        return None
    drift = [tuple(np.concatenate([g[1][i][k] for g in got]) for k in (0, 1)) for i in range(len(got[0][1]))]
    return {k: float(np.mean([g[0][k] for g in got])) for k in got[0][0]}, drift, simlib.sim_name(src)


_PIECES = None  # a worker's copy: too large to send with every drive


def _keep_pieces(*pieces):
    global _PIECES
    _PIECES = pieces


def _replay(src, F, D, slip, results, seed):
    """What the estimator is given on a drive, and the truth; None without results."""
    name, results = simlib.sim_name(src), Path(results)
    done = results / "est" / name / "done.json"
    det = results / "tags" / f"{name}.npz"
    if not done.exists() or not det.exists():
        return None
    f = done.parent / "vio_tags_shipped" / f"{json.loads(done.read_text())['drawn_imu']}.txt"
    if not f.exists():
        return None
    vio = simlib.read_tum(f)
    if len(vio.t) < 30:
        return None
    w = simlib.TagWheels(src, det)
    t, moves = wheels(src, w.lo, w.hi, F, D, slip, np.random.default_rng([sum(map(ord, name)), seed]))

    def chassis(tr):
        R = tr.R @ w.T_BC[:3, :3]
        return np.column_stack([(tr.p + tr.R @ w.T_BC[:3, 3])[:, :2], np.arctan2(R[:, 1, 0], R[:, 0, 0])])

    gt = w.ds.gt
    true = chassis(gt.interp(np.clip(t, gt.t[0], gt.t[-1])))
    keep = np.r_[True, np.diff(np.floor(vio.t * 30)) > 0]  # at most 30 poses a second
    vt, vp = vio.t[keep], chassis(vio)[keep]
    k = t >= vt[0] + 0.2
    if k.sum() < 50:
        return None
    imu = results / "imu" / name / "pigeon2"
    h = simlib._csv(imu / "heading.csv")
    gyro = np.interp(t, h[:, 0] * 1e-9, np.unwrap(h[:, 1]))
    start = true[0] + [0, 0, simlib.start_heading_error(src)]
    ways = {"plain": (moves.mean(1), None), "orbit": orbit(moves), "friction": friction(moves, gyro)}

    tags = [(s[0] * 1e-9, s[0] * 1e-9 + LATENCY_S, f[0], np.array([0.5, 0.5, 1.0] if f[2] > 1 else [4.0, 4.0, 8.0]) * (1 + f[3] ** 2 / 30))
            for s, f in sorted(w.free.items()) if f and (f[2] > 1 or f[3] <= tagfusion.SINGLE_TAG_MAX_M)]
    see = lambda scale=1, ok=lambda q: True: [(q, q + LATENCY_S, z, VIO_STD * scale) for q, z in zip(vt, vp) if ok(q - vt[0])]
    both = lambda v: sorted(v + tags, key=lambda q: q[1])
    return SimpleNamespace(**{n: v for n, v in locals().items() if n in
                              ("t", "moves", "chassis", "gt", "true", "vt", "vp", "k", "gyro", "start", "ways", "tags", "see", "both")},
                           name=name, begin=w.lo)


def _ahead(t, vt, vp):
    """Field positions at T from VIO alone: its last pose that has arrived, and that moved on in a straight line."""
    j = np.clip(np.searchsorted(vt + LATENCY_S, t, side="right") - 1, 3, len(vt) - 1)
    speed = (vp[j, :2] - vp[j - 3, :2]) / (vt[j] - vt[j - 3])[:, None]
    return vp[j, :2], vp[j, :2] + speed * (t - vt[j])[:, None]


def _draw(src, F, D, slip, results, seed):
    r = _replay(src, F, D, slip, results, seed)
    if r is None:
        return None
    t, true, vt, vp, k, gyro, start, ways, tags, see, both = (
        getattr(r, n) for n in ("t", "true", "vt", "vp", "k", "gyro", "start", "ways", "tags", "see", "both"))
    cases = {"Wheels, no vision": [], "Wheels + tags": tags, "Wheels + VIO": see(), "Wheels + VIO, deviations x 3": see(3),
             "Wheels + tags + VIO": both(see()), "Wheels + VIO that is out for 2 s of every 5": see(1, lambda q: q < 1 or (q - 1) % 5 >= 2),
             "Wheels + tags + VIO that stops after 3 s": both(see(1, lambda q: q < 3))}
    rmse = lambda p: float(np.sqrt(np.mean(np.sum((p[k, :2] - true[k, :2]) ** 2, 1))))
    out = {}
    for c, v in cases.items():
        for arm, (m, doubt) in ways.items():
            out[c, arm] = rmse(estimate(t, m[:, None], gyro, start, v))
            if v and doubt is not None:
                out[c, arm + "+trust"] = rmse(estimate(t, m[:, None], gyro, start, v, doubt))
    held, moved = _ahead(t, vt, vp)
    out["VIO alone, as it arrives", "plain"] = rmse(held)
    out["VIO alone, moved on by its speed", "plain"] = rmse(moved)
    # As BENCHMARKS.md scores VIO: each pose against where the robot was when the images were taken
    q = (vt >= t[k][0]) & (vt <= t[-1])
    out["VIO alone, at the time of its images", "plain"] = float(np.sqrt(np.mean(np.sum((vp[q, :2] - r.chassis(r.gt.interp(vt[q]))[:, :2]) ** 2, 1))))
    n, drift = int(WINDOW_S / DT), []
    for m, _ in ways.values():
        a, b = (q[n:] - q[:-n] for q in (_path(np.unwrap(true[:, 2]), m), true[:, :2]))
        a, b = (q @ [1, 1j] for q in (a, b))
        far = np.abs(b) > 0.25 * WINDOW_S
        drift.append((a[far], b[far]))
    return out, drift


# Loops by time since a usable tag, and by how the robot moves: SPEED m/s, ALONG and ACROSS the path in m/s^2
GAPS = {"under 0.1 s": (0, 0.1), "0.1 to 1 s": (0.1, 1), "1 to 2 s": (1, 2), "2 s or more": (2, np.inf)}
PATHS = {"all": lambda m: m.speed >= 0,
         "steady, straight": lambda m: (m.speed > 1) & (m.across < 0.5) & (m.along < 1),
         "straight, speeding up or braking": lambda m: (m.speed > 1) & (m.across < 0.5) & (m.along >= 3),
         "curve": lambda m: (m.speed > 1) & (m.across >= 2) & (m.across < 4),
         "tight curve": lambda m: (m.speed > 1) & (m.across >= 4)}


def _split(src, slip, results, draws):
    """{(kind of loop, estimator): mean RMSE over the draws}, and the share of the time per kind."""
    err, share = {}, {}
    for seed in range(draws):
        r = _replay(src, *_PIECES, slip, results, seed)
        if r is None:
            return None
        run = lambda arm, v: estimate(r.t, r.ways[arm][0][:, None], r.gyro, r.start, v, r.ways[arm][1])
        held, moved = _ahead(r.t, r.vt, r.vp)
        est = {"tags, plain": run("plain", r.tags), "tags, friction+trust": run("friction", r.tags), "VIO, plain": run("plain", r.see()),
               "VIO, friction+trust": run("friction", r.see()), "VIO alone, as it arrives": held, "VIO alone, moved on": moved}
        n = 5  # loops each way for the derivatives
        v, a = np.zeros((2, len(r.t), 2))
        v[n:-n] = (r.true[2 * n :, :2] - r.true[: -2 * n, :2]) / (2 * n * DT)
        a[n:-n] = (v[2 * n :] - v[: -2 * n]) / (2 * n * DT)
        speed = np.linalg.norm(v, axis=1)
        at = np.array([r.begin] + [q[0] for q in r.tags])
        m = SimpleNamespace(speed=speed, along=np.abs((v * a).sum(1)) / np.maximum(speed, 0.1),
                            across=np.abs(v[:, 0] * a[:, 1] - v[:, 1] * a[:, 0]) / np.maximum(speed, 0.1),
                            since=r.t - at[np.maximum(np.searchsorted(at, r.t, side="right") - 1, 0)])
        kinds = {**{g: (m.since >= lo) & (m.since < hi) for g, (lo, hi) in GAPS.items()}, **{p: f(m) for p, f in PATHS.items()}}
        for kind, on in kinds.items():
            share[kind] = float(on[r.k].mean())
            if on[r.k].sum() >= 10:
                for e, p in est.items():
                    err.setdefault((kind, e), []).append(np.sqrt(np.mean(np.sum((p[:, :2] - r.true[:, :2])[on & r.k] ** 2, 1))))
    return {k: float(np.mean(x)) for k, x in err.items()}, share


def split(cache, library, results, slip, draws, jobs):
    drives = [d for d in simlib.simulations(library) if "tank" not in d.parent.name and (d / "field.json").exists()]
    with ProcessPoolExecutor(jobs) as ex:
        F, D = (np.concatenate(x) for x in zip(*ex.map(_pieces, sorted(Path(cache).glob("*.npz")))))
    with ProcessPoolExecutor(jobs, initializer=_keep_pieces, initargs=(F, D)) as ex:
        rs = [r for r in ex.map(partial(_split, slip=slip, results=results, draws=draws), drives) if r]
    print(f"{len(rs)} swerve drives, mean of {draws} draws. RMSE, cm: median (90th percentile) of the drives with such moments")
    for kind in rs[0][1]:
        row = []
        for e in dict.fromkeys(k[1] for r in rs for k in r[0]):
            x = np.array([r[0][kind, e] for r in rs if (kind, e) in r[0]]) * 100
            row.append(f"{e} {np.median(x):.1f} ({np.percentile(x, 90):.1f})")
        print(f"  {kind:33s} {len(x):3d} drives, {100 * np.mean([r[1][kind] for r in rs]):3.0f} % of the time:", " | ".join(row))


def fuse(cache, library, results, slip, draws, jobs, csv=None):
    drives = [d for d in simlib.simulations(library) if "tank" not in d.parent.name and (d / "field.json").exists()]
    with ProcessPoolExecutor(jobs) as ex:
        F, D = (np.concatenate(x) for x in zip(*ex.map(_pieces, sorted(Path(cache).glob("*.npz")))))
    with ProcessPoolExecutor(jobs, initializer=_keep_pieces, initargs=(F, D)) as ex:
        rs = [r for r in ex.map(partial(_drive, slip=slip, results=results, draws=draws), drives) if r]
    print(f"{len(rs)} swerve drives, mean of {draws} draws of the slip. Drift over {WINDOW_S:g} s, to compare with `logs`:")
    for i, n in enumerate(("plain", "orbit", "friction")):
        a, b = (np.concatenate([r[1][i][k] for r in rs]) for k in (0, 1))
        print(f"  {n:9s} {100 * np.median(np.abs(a - b) / np.abs(b)):.1f} % of the displacement; true / measured length {_length_ratio(a, b):.3f}")
    if csv:
        simlib.write_rows(csv, [{"sim": r[2], "estimator_gets": c, "odometry": arm, "rmse_m": x} for r in rs for (c, arm), x in r[0].items()])
    print("RMSE, cm: median (90th percentile), drives better than plain")
    for c in dict.fromkeys(k[0] for k in rs[0][0]):
        row = []
        for arm in ("plain", "orbit", "orbit+trust", "friction", "friction+trust"):
            if (c, arm) in rs[0][0]:
                x, p = (np.array([r[0][c, q] for r in rs]) * 100 for q in (arm, "plain"))
                row.append(f"{arm} {np.median(x):.1f} ({np.percentile(x, 90):.1f})" + (f" {np.sum(x < p)}" if arm != "plain" else ""))
        print(f"  {c:44s}", " | ".join(row))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", choices=("extract", "logs", "fuse", "split"))
    ap.add_argument("cache")
    ap.add_argument("library", nargs="?")
    ap.add_argument("results", nargs="?")
    ap.add_argument("--mild", action="store_true", help="a robot that slips less than 3467's")
    ap.add_argument("--draws", type=int, default=3, help="draws of the slip per drive")
    ap.add_argument("--csv", help="fuse: write every drive's error here")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args(argv)
    if a.action == "extract":
        from vioconv import frclogs

        Path(a.cache).mkdir(parents=True, exist_ok=True)
        with ProcessPoolExecutor(a.jobs) as ex:
            for r in ex.map(partial(_extract, out=a.cache), frclogs.COLLECTIONS["whs3467_2026"].logs()):
                print(r, flush=True)
    elif a.action == "logs":
        logs(a.cache, a.jobs)
    else:
        if not a.results:
            ap.error(f"{a.action} needs LIBRARY and RESULTS")
        slip = SLIP["mild" if a.mild else "measured"]
        if a.action == "split":
            split(a.cache, a.library, a.results, slip, a.draws, a.jobs)
        else:
            fuse(a.cache, a.library, a.results, slip, a.draws, a.jobs, a.csv)


if __name__ == "__main__":
    main()
