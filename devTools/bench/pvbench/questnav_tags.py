"""QuestNav's AprilTag code against ours, on the simulated matches.

    git clone https://github.com/QuestNav/QuestNav D:/questnav-tags/src
    dotnet build questnav_tags/fusion -c Release -p:QuestNav=D:/questnav-tags/src -p:BuildDir=D:/questnav-tags/build
    dotnet test questnav_tags/tests -c Release -p:QuestNav=... -p:BuildDir=...     # QuestNav's own tests
    uv pip install --target D:/questnav-tags/py --no-deps poselib
    python -m pvbench.questnav_tags run   LIBRARY --work D:/questnav-tags --tags results/simlib3   # our VIO, once
    python -m pvbench.questnav_tags score LIBRARY --work D:/questnav-tags --tags results/simlib3 --csv benchmarks/questnav_tags.csv

What is QuestNav's own: VioAprilTagPoseEstimator, compiled from its source; PoseLib, with its settings;
and the rules of AprilTagManager and PoseLibSolver around them, rewritten here (`observations`).
What is not: the headset. Its tracking is Meta's and closed, so the motion is either our VIO's or a
model (pvbench.questnav), and the images are our simulated cameras', not the headset's.

Every system is told the same start, 5 cm and the run's heading error off, works from the same images
and gets the same calibration errors (pvbench.simlib). Ours finds the tags
itself, on the rectified images of both cameras.
"""

from __future__ import annotations

import argparse
import copy
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import questnav, simlib, tagfusion
from . import traj as T
from .dataset import Dataset

START_ERROR_M = 0.05
MAX_FPS = 30  # QuestNav's detection rate
REPROJECTION_PX = 12.0  # PoseLibSolver.MAX_REPROJECTION_ERROR_PX
STD_BASE = 0.05  # MULTI_TAG_LINEAR_STD_DEV_BASE
HEADSET_HZ = 120  # the estimator's comments: "Call at VIO rate (~120 Hz)"
SEEDS = 3
# name: (preset, fewest tags, farthest mean distance (m), noise scale). The first is QuestNav's default
DEFAULT = (1, 2, 4.0, 1.0)
SETTINGS = [(p, 2, d, n) for p in (0, 1, 2) for d in (4.0, 6.0, 10.0) for n in (0.5, 1.0, 2.0)]
# our rules on somebody else's motion: drift of position (m) and heading (deg) per root second, and
# the least standard deviation of a tag fix (m, deg)
RULES = [(p, y, m, a) for p in (0.01, 0.03, 0.1) for y in (0.05, 0.2, 1.0) for m in (0.02, 0.05) for a in (0.3, 1.0)]
# The best of each on the tuning half (score --grid), by geometric mean error
TUNED = {"ours": (0, 2, 10.0, 0.5), "reported": (1, 2, 10.0, 2.0), "room": (1, 2, 10.0, 2.0)}
TUNED_RULES = {"ours": (0.01, 1.0, 0.02, 0.3), "reported": (0.01, 0.05, 0.05, 1.0), "room": (0.01, 0.05, 0.02, 0.3)}
REJECTED = 5  # this many tag fixes in a row that don't fit: it is the motion that is wrong


def tuning(name):
    """Half of the runs choose the settings; the other half is what they are judged on."""
    return int(name.split("/v")[1]) % 2 == 0


def told_start(src, gt, t):
    """T_field_body as vioReplay's --placed-start tells it."""
    g = gt.interp([t])
    X = np.eye(4)
    X[:3, :3], X[:3, 3] = simlib._turn(simlib.start_heading_error(src)) @ g.R[0], g.p[0] + [START_ERROR_M, 0, 0]
    return X


def run_ours(job):
    """Our VIO without tags (the motion both tag methods get) and with them (our whole system)."""
    src, work, tags, exe = job
    name = simlib.sim_name(src)
    out = Path(work) / "est" / name
    if (out / "done").exists():
        return name, "already done"
    t0 = time.time()
    drawn = json.loads((Path(tags) / "est" / name / "done.json").read_text())["drawn_imu"]
    tmp = Path(work) / "tmp" / name.replace("/", "_")
    _clean(tmp)
    try:
        simlib.prepare(src, tmp / "img")
        ds = simlib.with_imu(tmp / "img", Path(tags) / "imu" / name / drawn, tmp / "run", simlib.continuous_window(src))
        vio = ["--mode", "vio", "--imu-noise-scale", str(simlib.NOISE_SCALE), "--no-gt-start"]
        start = f"{START_ERROR_M},{np.degrees(simlib.start_heading_error(src)):.6f}"
        ok = simlib.replay(exe, ds, out / "vio.txt", vio), simlib.replay(exe, ds, out / "ours.txt", [*vio, "--tags", "--placed-start", start])
        if any(ok):
            raise RuntimeError(f"vioReplay failed on {name}")
        (out / "done").touch()
    finally:
        _clean(tmp)
    return name, f"{time.time() - t0:.0f} s"


def _clean(tmp):
    for d in Path(tmp).glob("*/mav0/*"):  # unlink junctions before deleting, never through them
        if d.is_junction():
            os.rmdir(d)
    shutil.rmtree(tmp, ignore_errors=True)


# ---- Tag observations -----------------------------------------------------------------------------


def detections(src, tags):
    """{camera: [(t, [(id, corners)])]} of known tags, and the field's corners."""
    from frcsim.validate import read_field

    src = Path(src)
    size = float(json.loads((src / "photonvision.json").read_text()).get("tag_size_m") or 0.1651)
    world = {t.id: t.corners_world(size) for t in read_field(src / "field.json")}
    d = np.load(Path(tags) / "tags" / f"{simlib.sim_name(src)}.npz")["d"]
    out = {}
    for c in (0, 1):
        e = d[d[:, 1] == c]
        out[c] = [(ts * 1e-9, [(int(r[2]), r[3:].reshape(4, 2)) for r in e[e[:, 0] == ts] if int(r[2]) in world])
                  for ts in np.unique(e[:, 0])]
    return out, world, size


def solve(dets, world, m):
    """PoseLibSolver.PoseLibSolve: (T_field_camera, tags that fit, inlier ratio) or None."""
    import cv2
    import poselib

    W = np.concatenate([world[i] for i, _ in dets])
    px = np.concatenate([c for _, c in dets]).astype(float)
    uv = cv2.undistortPoints(px.reshape(-1, 1, 2), m.K, m.distortion, P=m.K).reshape(-1, 2)
    K = m.K
    cam = {"model": "PINHOLE", "width": m.width, "height": m.height, "params": [K[0, 0], K[1, 1], K[0, 2], K[1, 2]]}
    pose, info = poselib.estimate_absolute_pose(uv, W, cam, {"max_reproj_error": REPROJECTION_PX, "max_error": REPROJECTION_PX}, {})
    if not info.get("num_inliers"):
        return None
    X = W @ pose.R.T + pose.t
    if not np.all(np.isfinite(X)):
        return None
    e = np.linalg.norm((X[:, :2] / X[:, 2:]) * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]] - uv, axis=1)
    fits = ((X[:, 2] > 0) & (e < REPROJECTION_PX)).reshape(-1, 4).sum(1) >= 3
    Y = np.eye(4)
    Y[:3, :3], Y[:3, 3] = pose.R.T, -pose.R.T @ pose.t
    return Y, len({i for (i, _), f in zip(dets, fits) if f}), info["num_inliers"] / len(W)


def observations(src, found, world, cams, T_BC, use):
    """What AprilTagManager would hand its estimator: [(t, T_field_chassis, tags, ratio, mean distance)]."""
    out = []
    for c in use:
        m, T_BS = cams[c]
        last = -np.inf
        for t, dets in found[c]:
            if t - last < 1 / MAX_FPS - 1e-3:
                continue
            last = t
            if len(dets) < 2:
                continue
            got = solve(dets, world, m)
            if got:
                X = got[0] @ np.linalg.inv(T_BS) @ T_BC
                far = float(np.mean([np.linalg.norm(world[i].mean(0) - X[:3, 3]) for i, _ in dets]))
                out.append((t, X, got[1], got[2], far))
    return sorted(out, key=lambda x: x[0])


# ---- Fusion ---------------------------------------------------------------------------------------


def _pose(X):
    from scipy.spatial.transform import Rotation

    q = Rotation.from_matrix(X[:3, :3]).as_quat()
    return " ".join(f"{x:.12g}" for x in (*X[:3, 3], q[3], *q[:3]))


def matrices(tr):
    X = np.tile(np.eye(4), (len(tr.t), 1, 1))
    X[:, :3, :3], X[:, :3, 3] = tr.R, tr.p
    return X


def placed(t, X, told):
    """The motion moved and turned about the vertical so that it starts at TOLD, as a pose reset does."""
    A = np.eye(4)
    A[:3, :3] = simlib._turn(tagfusion._yaw(told[:3, :3]) - tagfusion._yaw(X[0, :3, :3]))
    A[:3, 3] = told[:3, 3] - A[:3, :3] @ X[0, :3, 3]
    return A @ X


def write_input(path, t, X, obs, setting):
    preset, fewest, far, scale = setting
    obs = [o for o in obs if o[4] <= far and o[0] >= t[0] - 1e-6]
    k, lines = 0, [f"C {preset} {fewest}", f"R {t[0]:.9f} {_pose(X[0])}"]
    for ti, Xi in zip(t, X):
        lines.append(f"V {ti:.9f} {_pose(Xi)}")
        while k < len(obs) and obs[k][0] <= ti + 1e-6:
            to, Y, n, ratio, d = obs[k]
            sd = STD_BASE * scale * d * d / max(1, n)
            # never before the sample of the same frame, whose time went through a text file
            to = ti if abs(to - ti) < 1e-5 else to
            lines.append(f"T {to:.9f} {_pose(Y)} {sd:.9g} {2 * sd:.9g} {n} {ratio:.6f}")
            k += 1
        lines.append(f"O {ti:.9f}")
    Path(path).write_text("\n".join(lines) + "\n")


def our_rules(t, X, found, world, size, cams, T_BC, use, rule, solved, fewest=1, turns=True):
    """Our way of using tags, outside our VIO, on any motion: one tag is enough, tags keep turning
    the heading, and a tag that can't tell the heading still moves the position. A Kalman filter on
    where the motion's frame lies on the field: position and heading at the robot, 4 states. SOLVED
    keeps the frames' own solutions between calls. FEWEST tags in a frame to use it, and TURNS=False,
    which leaves the heading alone after the first fix that gives one, are QuestNav's two choices."""
    qp, qy, rp, ry = rule[0], np.radians(rule[1]), rule[2], np.radians(rule[3])
    seen = sorted(((ts, c, dets) for c in use for ts, dets in found[c] if len(dets) >= fewest and ts >= t[0] - 1e-6), key=lambda x: x[0])
    p, off = X[0, :3, 3].copy(), 0.0
    P = np.diag([0.05**2, 0.05**2, 0.05**2, np.radians(2.0) ** 2])
    out, k, misfits = np.empty_like(X), 0, 0
    for i in range(len(t)):
        if i:
            d = simlib._turn(off) @ (X[i, :3, 3] - X[i - 1, :3, 3])
            F = np.eye(4)
            F[:2, 3] = -d[1], d[0]
            dt = t[i] - t[i - 1]
            p, P = p + d, F @ P @ F.T + np.diag([qp**2] * 3 + [qy**2]) * dt
        while k < len(seen) and seen[k][0] <= t[i] + 1e-6:
            ts, c, dets = seen[k]
            k += 1
            m, T_BS = cams[c]
            back = np.linalg.inv(T_BS) @ T_BC
            # the motion between the image and this sample
            j = max(i - 1, 0)
            a = 0.0 if i == j else np.clip((t[i] - ts) / (t[i] - t[j]), 0, 1)
            since = simlib._turn(off) @ (a * (X[i, :3, 3] - X[j, :3, 3]))
            dyaw = a * tagfusion._wrap(tagfusion._yaw(X[i, :3, :3]) - tagfusion._yaw(X[j, :3, :3]))
            R = simlib._turn(off - dyaw) @ X[i, :3, :3]
            if (c, ts) not in solved:
                solved[c, ts] = tagfusion.tag_pose(dets, world, size, m.K, m.distortion)
            got = solved[c, ts]
            if got:
                Z, C, *_ = got
                Rwc = Z[:3, :3]
                J = np.zeros((4, 6))  # camera pose error in its own frame -> chassis position, heading
                J[:3, 3:] = Rwc
                J[:3, :3] = -Rwc @ tagfusion._skew(back[:3, 3])
                J[3, :3] = Rwc[2]
                C, Y = J @ C @ J.T, Z @ back
                e = np.r_[Y[:3, 3] + since - p, tagfusion._wrap(tagfusion._yaw(Y[:3, :3]) - tagfusion._yaw(R))]
                H, N = np.eye(4), C + np.diag([rp**2] * 3 + [ry**2])
            else:
                R_WC = R @ back[:3, :3].T
                q = tagfusion.tag_position(dets, world, m.K, m.distortion, R_WC)
                if not q:
                    continue
                at = lambda c_: c_ + R_WC @ back[:3, 3]  # noqa: E731
                q2 = tagfusion.tag_position(dets, world, m.K, m.distortion, simlib._turn(1e-4) @ R_WC)
                if not q2:
                    continue
                turned = (q2[0] + simlib._turn(1e-4) @ R_WC @ back[:3, 3] - at(q[0])) / 1e-4
                e, H = at(q[0]) + since - p, np.eye(4)[:3]
                H[:, 3] -= turned
                N = q[1] + np.eye(3) * rp**2
            S = H @ P @ H.T + N
            if e @ np.linalg.solve(S, e) > (18.47 if len(e) == 4 else 16.27):  # chi-square, 99.9 %
                misfits += 1
                if misfits >= REJECTED:
                    P, misfits = P + np.diag([0.5**2] * 3 + [np.radians(5.0) ** 2 * turns]), 0
                continue
            misfits = 0
            K = np.linalg.solve(S, H @ P).T
            dx = K @ e
            p, off = p + dx[:3], off + dx[3]
            A = np.eye(4) - K @ H
            P = A @ P @ A.T + K @ N @ K.T
            if not turns and len(e) == 4:
                P[3], P[:, 3], qy = 0, 0, 0.0
        out[i, :3, :3], out[i, :3, 3], out[i, 3] = simlib._turn(off) @ X[i, :3, :3], p, (0, 0, 0, 1)
    return out


# ---- Scores ---------------------------------------------------------------------------------------


def _trajectory(t, X):
    from scipy.spatial.transform import Rotation

    return T.Trajectory(np.asarray(t), X[:, :3, 3], Rotation.from_matrix(X[:, :3, :3]).as_quat()[:, [3, 0, 1, 2]])


def score_sim(job):
    src, work, tags, fusion, grid = job
    sys.path.insert(0, str(Path(work) / "py"))
    name = simlib.sim_name(src)
    est = Path(work) / "est" / name
    tmp = Path(work) / "tmp" / ("score_" + name.replace("/", "_"))
    tmp.mkdir(parents=True, exist_ok=True)
    ds = Dataset.load(src)
    T_BC, frames = ds.T_body_chassis(), ds.frames[0] * 1e-9
    win = simlib.continuous_window(src)
    cams = simlib.calibration(src)
    found, world, size = detections(src, tags)
    found = {c: [(t, d) for t, d in f if win[0] - 1e-6 <= t <= win[1] + 1e-6] for c, f in found.items()}
    gt = _trajectory(ds.gt.t, matrices(ds.gt) @ T_BC)
    vio, ours = simlib.read_tum(est / "vio.txt"), simlib.read_tum(est / "ours.txt")
    t0 = max(vio.t[0], ours.t[0])
    span = (t0, min(vio.t[-1], ours.t[-1]))
    told = told_start(src, ds.gt, vio.t[0]) @ T_BC
    motions = {("ours", 0): (vio.t, matrices(vio) @ T_BC)}
    spec = copy.deepcopy(questnav.load_spec())
    spec["parameters"]["rate_hz"]["value"] = HEADSET_HZ
    k = (gt.t >= vio.t[0] - 0.02) & (gt.t <= win[1] + 0.02)
    cut = T.Trajectory(gt.t[k], gt.p[k], gt.q[k])
    for case in ("reported", "room"):
        for seed in range(SEEDS):
            h = questnav.model(cut, case, seed, spec=spec)
            h = T.Trajectory(*(x[h.t >= vio.t[0] - 0.01] for x in (h.t, h.p, h.q)))
            motions[case, seed] = (h.t, matrices(h))
    obs = {"one camera": observations(src, found, world, cams, T_BC, (0,)),
           "both cameras": observations(src, found, world, cams, T_BC, (0, 1))}
    use = {"one camera": (0,), "both cameras": (0, 1)}
    rows, jobs, solved = [], [], {}

    def add(motion, seed, tag, cameras, setting, tr, extra=None):
        s = simlib.score_trajectory(tr, gt, frames, True, span)
        rows.append({"sim": name, "motion": motion, "seed": seed, "tags": tag, "cameras": cameras, "setting": setting,
                     **s, **(extra or {})})

    add("ours", 0, "ours, in our VIO", "both cameras", "", _trajectory(ours.t, matrices(ours) @ T_BC))
    for (motion, seed), (t, X) in motions.items():
        X = placed(t, X, told)
        add(motion, seed, "none", "", "", _trajectory(t, X))
        if grid and seed:
            continue
        for cameras, o in obs.items():
            if grid and cameras != "one camera":
                continue
            for st in SETTINGS if grid else dict.fromkeys((DEFAULT, TUNED[motion])):
                f = tmp / f"{motion}_{seed}_{use[cameras][-1]}_{'_'.join(map(str, st))}"
                write_input(f"{f}.in", t, X, o, st)
                jobs.append((motion, seed, cameras, st, f))
            for ru in RULES if grid else [TUNED_RULES[motion]]:
                add(motion, seed, "our rules", cameras, " ".join(map(str, ru)),
                    _trajectory(t, our_rules(t, X, found, world, size, cams, T_BC, use[cameras], ru, solved)))
            if not grid and cameras == "one camera":
                for what, kw in (("our rules, no lone tags", {"fewest": 2}), ("our rules, heading fixed", {"turns": False}),
                                 ("our rules, both", {"fewest": 2, "turns": False})):
                    ru = TUNED_RULES[motion]
                    add(motion, seed, what, cameras, " ".join(map(str, ru)),
                        _trajectory(t, our_rules(t, X, found, world, size, cams, T_BC, use[cameras], ru, solved, **kw)))
    for i in range(0, len(jobs), 40):
        subprocess.run([str(fusion), *(str(f) + e for *_, f in jobs[i:i + 40] for e in (".in", ".out"))], check=True)
    for motion, seed, cameras, st, f in jobs:
        a = np.loadtxt(str(f) + ".out")
        aligned = a[:, 8] == 2
        tr = T.Trajectory(a[:, 0], a[:, 1:4], a[:, [7, 4, 5, 6]])
        add(motion, seed, "QuestNav", cameras, " ".join(map(str, st)), tr,
            {"aligned": float(aligned.mean()), "first_tags_s": float(a[np.argmax(aligned), 0] - a[0, 0]) if aligned.any() else None})
    shutil.rmtree(tmp, ignore_errors=True)
    seen = {f"tags{n}": sum(len(d) >= n for _, d in found[0]) / max(1, np.sum((frames >= win[0]) & (frames <= win[1]))) for n in (1, 2, 3)}
    return [{**r, **seen} for r in rows]


def over_seeds(rows):
    """One row per run and system: the mean over the headset model's random draws."""
    groups = {}
    for r in rows:
        groups.setdefault(tuple(r[k] for k in ("sim", "motion", "tags", "cameras", "setting")), []).append(r)
    mean = lambda g, k: None if any(r.get(k) is None for r in g) else float(np.mean([r[k] for r in g]))  # noqa: E731
    return [{"sim": k[0], "half": "tuning" if tuning(k[0]) else "held out", "motion": k[1], "tags": k[2], "cameras": k[3], "setting": k[4],
             **{m: mean(g, m) for m in ("field_rmse_m", "field_max_m", "yaw_rmse_deg", "aligned", "tags1", "tags2", "tags3")}}
            for k, g in groups.items()]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", choices=("run", "score"))
    ap.add_argument("library")
    ap.add_argument("--work", required=True)
    ap.add_argument("--tags", required=True, help="pvbench.simlib's results: tag detections and simulated IMUs")
    ap.add_argument("--replay", help="vioReplay executable")
    ap.add_argument("--csv")
    ap.add_argument("--grid", action="store_true", help="every setting, on the tuning half (even versions) only")
    ap.add_argument("--only", nargs="+")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args(argv)
    base = Path(a.tags) / "est"
    sims = [s for s in simlib.simulations(a.library) if (s / "field.json").exists()
            and any((base / simlib.sim_name(s) / "vio_tags").glob("*.txt")) and (not a.only or simlib.sim_name(s) in a.only)]
    if a.action == "run":
        with ProcessPoolExecutor(a.jobs) as ex:
            for i, r in enumerate(ex.map(run_ours, [(s, a.work, a.tags, a.replay) for s in sims])):
                print(i + 1, len(sims), *r, flush=True)
        return
    if a.grid:
        sims = [s for s in sims if tuning(simlib.sim_name(s))]
    exe = Path(a.work) / "build" / "fusion" / ("fusion.exe" if os.name == "nt" else "fusion")
    sims = [s for s in sims if (Path(a.work) / "est" / simlib.sim_name(s) / "done").exists()]
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = [r for rs in ex.map(score_sim, [(s, a.work, a.tags, exe, a.grid) for s in sims]) for r in rs]
    simlib.write_rows(a.csv, over_seeds(rows))
    print(len(sims), "runs,", len(rows), "rows")


if __name__ == "__main__":
    main()
