"""QuestNav's pose errors, MODELED from published reports, next to our VIO, measured.

    python -m pvbench.questnav compare --euroc DIR --tumvi DIR --penn DIR --out results/questnav
    python -m pvbench.questnav library LIBRARY --out results/questnav   # the simulated matches

No headset was tested here; pvbench.duke scores a real one on others' recordings. The model takes a run's true motion and adds errors of the sizes in
questnav.yaml, where each figure has its source or is marked as assumed. So its results say what
those figures would mean on our runs, and nothing about how a headset really does on them.

`compare` runs our VIO (vioReplay, as on a robot) on real recordings and the model on the same
motion, then again with both cameras black for a while (--blackout). `library` needs only the
ground truth of the rendered simulations, and scores the model like pvbench.simlib scores ours.
"""

from __future__ import annotations

import argparse
import csv
import os
import subprocess
import zlib
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path

import numpy as np
import yaml

from . import modes
from . import traj as T

SPEC = Path(__file__).with_name("questnav.yaml")
SEEDS = 20
BLACKOUTS_S = (0.5, 1.0, 2.0)
BLACKOUT_AT = (0.3, 0.5, 0.7)  # of the run
SETTLE_S = 1.0  # after the images return, before the error left over is read


def load_spec(path=SPEC):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def parameters(spec=None):
    return {k: v["value"] for k, v in (spec or load_spec())["parameters"].items()}


def _slow(rng, n, dt, tau, sigma, dims):
    """Gauss-Markov noise of standard deviation SIGMA and correlation time TAU."""
    from scipy.signal import lfilter

    a = np.exp(-dt / tau)
    w = rng.normal(size=(n, dims)) * sigma
    w[1:] *= np.sqrt(1 - a * a)
    return lfilter([1.0], [1.0, -a], w, axis=0)


def _turn(q, rotvec):
    """q followed by a small world-frame rotation."""
    from scipy.spatial.transform import Rotation

    r = Rotation.from_rotvec(rotvec) * Rotation.from_quat(q[:, [1, 2, 3, 0]])
    return r.as_quat()[:, [3, 0, 1, 2]]


def impacts(gt: T.Trajectory, impact_mps: float, window_s=0.1):
    """Times when the velocity changes by more than IMPACT_MPS within WINDOW_S."""
    t = np.arange(gt.t[0], gt.t[-1] - 2 * window_s, window_s / 2)
    if len(t) < 3:
        return []
    at = lambda x: gt.interp(x).p  # noqa: E731
    h = 0.01
    v = lambda x: (at(x + h) - at(x)) / h  # noqa: E731
    big = np.linalg.norm(v(t + window_s) - v(t), axis=1) > impact_mps
    out = []
    for x in t[big]:
        if not out or x - out[-1] > 1.0:
            out.append(float(x))
    return out


def model(gt: T.Trajectory, case: str, seed: int, outages=(), recovers=True, stamp_error_s=0.0, spec=None):
    """The poses a headset would send, by the figures of CASE.

    OUTAGES [(start, length)]: it sees nothing, and its position stands still until
    outage_extra_s after. RECOVERS: then it knows its place again, from its map; otherwise it goes on
    from where it stood, without the way it missed. STAMP_ERROR_S: how much older the poses are than
    the robot takes them to be."""
    spec = spec or load_spec()
    par, uses = parameters(spec), spec["cases"][case]["uses"]
    rng = np.random.default_rng([seed, zlib.crc32(case.encode())])
    dt = 1 / par["rate_hz"]
    t = np.arange(gt.t[0] + stamp_error_s, gt.t[-1], dt)
    true = gt.interp(t - stamp_error_s)
    p, q = true.p.copy(), true.q.copy()
    if "slow" in uses:
        p += _slow(rng, len(t), dt, par["slow_time_s"], par["slow_m"] / np.sqrt(3), 3)
        turn = np.zeros((len(t), 3))
        turn[:, 2] = np.radians(_slow(rng, len(t), dt, par["slow_time_s"], par["slow_deg"], 1)[:, 0])
        q = _turn(q, turn)
    if "room" in uses:
        p += _slow(rng, len(t), dt, par["room_time_s"], par["room_m"] / np.sqrt(3), 3)
    if "drift" in uses:
        step = np.linalg.norm(np.diff(true.p, axis=0, prepend=true.p[:1]), axis=1)
        sigma = par["drift_m"] / np.sqrt(2) * np.sqrt(step / par["drift_over_m"])  # on the floor
        p[:, :2] += np.cumsum(rng.normal(size=(len(t), 2)) * sigma[:, None], axis=0)
    if "jitter" in uses:
        p += rng.normal(size=p.shape) * par["jitter_m"]
    for start, length in outages:
        lost = (t >= start) & (t < start + length + par["outage_extra_s"])
        if not lost.any() or lost[0]:
            continue
        i, j = np.nonzero(lost)[0][[0, -1]]
        stood = p[i - 1].copy()
        missed = p[j] - stood
        p[lost] = stood
        if not recovers:
            p[j + 1:] -= missed
    return T.Trajectory(t, p, q)


# ---- Scores ---------------------------------------------------------------------------------------


def score(est, gt):
    """ate_m: RMS after an SE(3) alignment, as in BENCHMARKS.md. end_m: at the end, with position and
    heading right at the start, as odometry on a robot is used."""
    a = T.ate(est, gt)
    if "se3_aligned" not in a:
        return {"ate_m": np.nan, "end_m": np.nan}
    e, g = T.associate(est, gt)
    k = max(1, np.searchsorted(e.t, e.t[0] + 0.1))
    turn = np.angle(np.mean(np.exp(1j * (T.yaw_of(g.R[:k]) - T.yaw_of(e.R[:k])))))
    c, s = np.cos(turn), np.sin(turn)
    p = e.p @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]])
    p += (g.p[:k] - p[:k]).mean(0)
    return {"ate_m": a["se3_aligned"]["trans_m"]["rmse"], "end_m": float(np.linalg.norm(p[-1] - g.p[-1]))}


def outage_error(est, gt, start, length):
    """(worst, left over): position error picked up since just before START, while the cameras are
    black and at SETTLE_S after. The distance driven while black is the third number."""
    after = start + length + SETTLE_S
    e, g = T.associate(est, gt)
    if len(e.t) < 3 or e.t[0] > start - 0.1 or e.t[-1] < after:
        return None
    k = (e.t >= start - 0.1) & (e.t <= after)
    e, g = T.Trajectory(e.t[k], e.p[k], e.q[k]), T.Trajectory(g.t[k], g.p[k], g.q[k])
    rel = lambda x: np.einsum("ji,nj->ni", x.R[0], x.p - x.p[0])  # noqa: E731  in the first pose's frame
    d = np.linalg.norm(rel(e) - rel(g), axis=1)
    black = e.t <= start + length
    driven = black & (e.t >= start)
    return float(d[black].max()), float(d[-1]), T.Trajectory(g.t[driven], g.p[driven], g.q[driven]).path_length()


# ---- On recordings --------------------------------------------------------------------------------


def _vio(replay, src, dst, extra=()):
    dst.mkdir(parents=True, exist_ok=True)
    if not (dst / "ok").exists():
        env = {"VIO_PRESETS": str(Path(__file__).resolve().parents[3] / "vio-core" / "imu-presets.json"), **os.environ}
        with open(dst / "log.txt", "w", encoding="utf-8") as log:
            subprocess.run([replay, str(src), "--mode", "vio", "--imu-noise-scale", "10", "--threads", "2",
                            "--out-dir", str(dst), *extra], stdout=log, stderr=log, env=env, check=True)
        (dst / "ok").touch()
    return T.Trajectory.from_csv(dst / "estimate.csv")


def _gt(src):
    src = Path(src)
    return T.Trajectory.from_csv(src / "mav0" / "state_groundtruth_estimate0" / "data.csv")


def _first_frame(src):
    with open(Path(src) / "mav0" / "cam0" / "data.csv", encoding="utf-8") as f:
        return next(int(line.split(",")[0]) * 1e-9 for line in f if line[0].isdigit())


def _run(job):
    kind, name, src, out, replay, at, length = job
    gt = _gt(src)
    base = {"benchmark": kind, "sequence": name}
    if at is None:
        est = _vio(replay, src, out / name / "vio")
        # The headset is on from the start, but both are scored over the same stretch
        span = T.Trajectory(*(x[(gt.t >= est.t[0]) & (gt.t <= est.t[-1])] for x in (gt.t, gt.p, gt.q)))
        speed = np.linalg.norm(np.diff(span.p, axis=0), axis=1) / np.maximum(np.diff(span.t), 1e-9)
        base |= {"path_m": span.path_length(), "seconds": span.t[-1] - span.t[0], "speed_mps": float(np.median(speed))}
        rows = [{**base, "system": "Ours (VIO)", "kind": "measured", **score(est, span)}]
        for case in load_spec()["cases"]:
            for late in (0.0, 0.01, 0.03):
                s = [score(model(span, case, k, stamp_error_s=late), span) for k in range(SEEDS)]
                rows.append({**base, "system": f"QuestNav, {case}", "kind": "modeled", "stamp_error_ms": late * 1e3,
                             **{m: float(np.median([x[m] for x in s])) for m in s[0]}})
        return rows
    t0, t1 = _first_frame(src), gt.t[-1]
    start = max(t0, gt.t[0]) + at * (t1 - max(t0, gt.t[0]))
    base |= {"black_s": length, "at": at}
    est = _vio(replay, src, out / name / f"black_{at:g}_{length:g}", ("--blackout", f"{start - t0},{length}"))
    rows = []
    def add(system, kind, r):
        if r is not None:
            rows.append({**base, "system": system, "kind": kind, "worst_m": r[0], "left_m": r[1], "driven_m": r[2]})
    add("Ours (VIO)", "measured", outage_error(est, gt, start, length))
    add("Ours (VIO), cameras not covered", "measured", outage_error(_vio(replay, src, out / name / "vio"), gt, start, length))
    near = T.Trajectory(*(x[np.abs(gt.t - start) < 10] for x in (gt.t, gt.p, gt.q)))
    for recovers in (True, False):
        s = [outage_error(model(near, "reported", k, [(start, length)], recovers), near, start, length) for k in range(SEEDS)]
        s = [x for x in s if x]
        add(f"QuestNav, {'finds its place again' if recovers else 'goes on from where it stood'}", "modeled",
            tuple(np.median(s, axis=0)) if s else None)
    return rows


def write_rows(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for r in rows for k in r)), lineterminator="\n")
        w.writeheader()
        w.writerows({k: f"{v:.4g}" if isinstance(v, float) else v for k, v in r.items()} for r in rows)


def compare(a):
    out, replay = Path(a.out), a.replay or modes.find_vio_replay()
    jobs, first = [], []
    for kind, root in (("EuRoC", a.euroc), ("TUM-VI", a.tumvi), ("PennCOSYVIO", a.penn)):
        for d in sorted(Path(root).glob("*")) if root else ():
            if not (d / "mav0" / "state_groundtruth_estimate0" / "data.csv").exists():
                continue
            first.append((kind, d.name, d, out, replay, None, None))
            if kind == "EuRoC":
                jobs += [(kind, d.name, d, out, replay, at, n) for at in BLACKOUT_AT for n in BLACKOUTS_S]
    with ThreadPoolExecutor(a.jobs) as ex:
        # The uncovered runs first: the others are compared with them
        done = [r for batch in (first, jobs) for rows in ex.map(_run, batch) for r in rows]
    write_rows(out / "questnav.csv", [r for r in done if "black_s" not in r])
    write_rows(out / "questnav_blackout.csv", [r for r in done if "black_s" in r])
    print(len(first) + len(jobs), "runs of ours")


# ---- On the simulated matches ---------------------------------------------------------------------


def _simulation(src):
    from . import simlib

    par, rows = parameters(), []
    gt, win = _gt(src), simlib.continuous_window(src)
    gt = T.Trajectory(*(x[(gt.t >= win[0]) & (gt.t <= win[1])] for x in (gt.t, gt.p, gt.q)))
    hits = impacts(gt, par["impact_mps"])
    lost = [(h, 0.0) for h in hits]
    todo = [(c, (), True, "") for c in load_spec()["cases"]]
    for case in ("reported", "room"):
        todo += [(case, lost, True, ", impacts, finds its place again"), (case, lost, False, ", impacts, goes on from where it stood")]
    for case, outages, recovers, what in todo:
        s = [score(model(gt, case, k, outages, recovers), gt) for k in range(SEEDS)]
        rows.append({"scenario": Path(src).parent.name, "sim": Path(src).name, "system": f"QuestNav, {case}{what}",
                     "kind": "modeled", "impacts": len(hits), **{m: float(np.median([x[m] for x in s])) for m in s[0]}})
    return rows


def library(a):
    from . import simlib

    with ProcessPoolExecutor(a.jobs) as ex:
        rows = [r for rows in ex.map(_simulation, simlib.simulations(a.library)) for r in rows]
    Path(a.out).mkdir(parents=True, exist_ok=True)
    write_rows(Path(a.out) / "questnav_simulation.csv", rows)
    print(len(rows), "rows")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="action", required=True)
    c = sub.add_parser("compare")
    for name in ("euroc", "tumvi", "penn", "replay"):
        c.add_argument("--" + name)
    c.set_defaults(run=compare)
    lib = sub.add_parser("library")
    lib.add_argument("library")
    lib.set_defaults(run=library)
    for p in (c, lib):
        p.add_argument("--out", required=True)
        p.add_argument("--jobs", type=int, default=5)
    a = ap.parse_args(argv)
    a.run(a)


if __name__ == "__main__":
    main()
