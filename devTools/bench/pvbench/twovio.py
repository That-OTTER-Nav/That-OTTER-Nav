"""Two coprocessors, each with its own stereo pair and VIO, looking out of opposite sides of a robot.

    python -m pvbench.twovio render LIBRARY REAR [--only NAME ...]           # needs Isaac Sim
    python -m pvbench.twovio run LIBRARY REAR --results RESULTS --replay vioReplay.exe --out OUT
    python -m pvbench.twovio fuse LIBRARY REAR --results RESULTS --cache CACHE --out OUT

`render` makes a library drive's images again as a second pair of cameras would have taken them, at the
other end of the robot and facing backward: same motion, opponents, lenses and light. `run` runs VIO with
tags on either pair, by itself, as two coprocessors would, at FPS. Both get the same IMU readings, as from
one IMU over the network, but each pair has calibration errors of its own. `fuse` gives both results to
WPILib's pose estimator with addVisionMeasurement, on top of slipping wheels (pvbench.skid) with the slip
taken out as photon-lib's SwerveSlipCompensator does.

RESULTS is a pvbench.simlib output (its IMU readings and tag detections), CACHE is pvbench.skid's.
Results and caveats: TWOVIO.md.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import time
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
from functools import partial
from pathlib import Path

import numpy as np
import yaml

from . import simlib, skid  # also puts devTools/sim on the path

FPS = 20  # stereo pairs a second, of both pairs: what our docs tell teams to expect of a coprocessor


def rear_scenario(src):
    """SRC's scenario with its cameras moved to the other end of the robot, facing backward."""
    cfg = yaml.safe_load((Path(src) / "sim" / "scenario.yaml").read_text(encoding="utf-8"))
    cams = cfg["robot"]["cameras"]
    for c in (cams, cams.get("cam1") or {}):
        if c.get("lens"):  # saved with what the lens resolved to; only one of them may be given
            c.pop("hfov_deg", None), c.pop("distortion", None)
    x, y, z = cams["mount"]["xyz_m"]
    cams["mount"].update(xyz_m=[-x, -y, z], yaw_deg=cams["mount"].get("yaw_deg", 0.0) + 180.0)
    cams["fps"] = float(FPS)
    # A camera that drops out does so on one side: the front has the drive's own dropouts
    cfg["disturbances"].update(dropouts=[], random_dropouts=None)
    return cfg


def check(src, out):
    """The rear drive must be SRC's: same motion, same camera models."""
    from frcsim.validate import read_sensor_yaml

    a, b = (simlib._csv(Path(d) / "mav0" / "state_groundtruth_estimate0" / "data.csv") for d in (src, out))
    if a.shape != b.shape or np.abs(a[:, 1:4] - b[:, 1:4]).max() > 1e-4:
        raise RuntimeError(f"{out}: not the motion of {src}")
    for c in (0, 1):
        (m, _), (n, _) = (read_sensor_yaml(Path(d) / "mav0" / f"cam{c}" / "sensor.yaml") for d in (src, out))
        if (m.width, m.height) != (n.width, n.height) or not np.allclose(m.K, n.K) or not np.allclose(m.distortion, n.distortion):
            raise RuntimeError(f"{out}: cam{c} is not {src}'s")


def rear_dir(rear, src):
    """Its name has "_rear", so that it gets calibration errors of its own (simlib._rng)."""
    return Path(rear) / f"{Path(src).parent.name}_rear" / Path(src).name


def render(library, rear, only):
    """The rear pair's images for the drives ONLY, in that order. Finished ones are skipped."""
    from frcsim import pipeline, videostore

    def finish(src, tmp, complete, t):
        complete()
        videostore.pack(tmp, FPS)
        check(src, tmp)
        out = rear_dir(rear, src)
        out.parent.mkdir(parents=True, exist_ok=True)
        tmp.rename(out)
        print(simlib.sim_name(src), f"{time.time() - t:.0f} s", flush=True)

    by_name = {simlib.sim_name(s): s for s in simlib.simulations(library)}
    with ThreadPoolExecutor(1) as ex:  # one drive's images are finished while the next one renders
        pending = None
        for name in only or by_name:
            src = by_name[name]
            if rear_dir(rear, src).exists():
                continue
            tmp, t = Path(rear) / "unfinished" / name.replace("/", "_"), time.time()
            complete = pipeline.generate(rear_scenario(src), tmp, defer_post=True,
                                          log=lambda m: print(time.strftime("%H:%M:%S"), m, flush=True))
            if pending:
                pending.result()
            pending = ex.submit(finish, src, tmp, complete, t)
        if pending:
            pending.result()


SLOW_S = 0.1  # delay of a coprocessor that is busier than the other's skid.LATENCY_S


# --- VIO on either pair -------------------------------------------------------------------------------


def rendered(library, rear):
    return [s for s in simlib.simulations(library) if rear_dir(rear, s).exists()]


def run_side(src, images, side, results, out, exe):
    """VIO with tags on IMAGES, SRC or its rear drive: OUT/<drive>/<side>.txt and its deviations."""
    name = simlib.sim_name(src)
    est, work = Path(out) / name, Path(out) / "_tmp" / f"{name.replace('/', '_')}_{side}"
    if (est / f"{side}.csv").exists():
        return name, side, "already done"
    t = time.time()
    shutil.rmtree(work, ignore_errors=True)
    est.mkdir(parents=True, exist_ok=True)
    drawn = json.loads((Path(results) / "est" / name / "done.json").read_text())["drawn_imu"]
    try:
        simlib.prepare(images, work / "img", fps=FPS)
        ds = simlib.with_imu(work / "img", Path(results) / "imu" / name / drawn, work / "run", simlib.continuous_window(src))
        code = simlib.replay(exe, ds, est / f"{side}.txt",
                             ["--mode", "vio", "--imu-noise-scale", str(simlib.NOISE_SCALE), "--no-gt-start", "--tags",
                              *simlib.told_start(src), *simlib.SHIPPED, "--trace", str(work / "trace.csv")])
        if code:
            raise RuntimeError(f"vioReplay ended with {code}: see {est / side}.log")
        shutil.copy(work / "trace.csv", est / f"{side}.csv")
    finally:
        for d in work.glob("*/mav0/*"):  # unlink junctions before deleting, never through them
            if d.is_junction():
                os.rmdir(d)
        shutil.rmtree(work, ignore_errors=True)
    return name, side, f"{time.time() - t:.0f} s"


def run(library, rear, results, out, exe, jobs):
    with ProcessPoolExecutor(jobs) as ex:
        fs = [ex.submit(run_side, s, d, side, results, out, exe) for s in rendered(library, rear)
              for side, d in (("front", s), ("rear", rear_dir(rear, s)))]
        for f in as_completed(fs):
            print(*f.result(), flush=True)


# --- Both in WPILib's pose estimator ---------------------------------------------------------------


def _estimates(est, side, w):
    """(times, chassis poses, published deviations) of one side's VIO."""
    vio = simlib.read_tum(est / f"{side}.txt")
    rows = np.genfromtxt(est / f"{side}.csv", delimiter=",", names=True)
    rows = rows[rows["placed"] > 0]
    # A pose's time is its image's plus the camera's delay as VIO has learned it: a few ms
    if len(rows) != len(vio.t) or np.ptp(vio.t - rows["t_s"]) > 0.5 / FPS:
        raise RuntimeError(f"{est}: {side}.txt and {side}.csv are not of one run")
    std = np.column_stack([rows[k] for k in ("sigma_x_m", "sigma_y_m", "sigma_yaw_rad")])
    R = vio.R @ w.T_BC[:3, :3]
    return vio.t, np.column_stack([(vio.p + vio.R @ w.T_BC[:3, 3])[:, :2], np.arctan2(R[:, 1, 0], R[:, 0, 0])]), std


def replayed(vision):
    """VISION with every measurement that came late followed again by the newer ones, which WPILib's
    estimator throws away when it gets an older one."""
    out, seen = [], []
    for v in vision:
        out.append(v)
        out += [(q[0], v[1], *q[2:]) for q in seen if q[0] > v[0]]
        seen = sorted([q for q in seen if q[0] > v[0] - 1] + [v], key=lambda q: q[0])
    return out


UNSURE_M = 0.1  # a pose with a larger published deviation is left out of "unsure left out"
STATE_STD = np.array([0.1, 0.1, 0.1])  # WPILib's default for the estimator's own state


def sure(vision, limit=UNSURE_M):
    return [v for v in vision if max(v[3][:2]) <= limit]


def squared(vision):
    """WPILib moves its pose by state / (state + measurement), with deviations. A Kalman filter has their
    squares there, and so has WPILib when it is given measurement^2 / state."""
    return [(*v[:3], v[3] ** 2 / STATE_STD) for v in vision]


def _drive(src, results, out, slip, draws):
    """{(case, what the estimator gets): RMSE m} of one drive, and facts about the two VIOs."""
    name, results = simlib.sim_name(src), Path(results)
    w = simlib.TagWheels(src, results / "tags" / f"{name}.npz")
    vio = {side: _estimates(Path(out) / name, side, w) for side in ("front", "rear")}
    gt = w.ds.gt

    def truth(t):
        g = gt.interp(np.clip(t, gt.t[0], gt.t[-1]))
        R = g.R @ w.T_BC[:3, :3]
        return np.column_stack([(g.p + g.R @ w.T_BC[:3, 3])[:, :2], np.arctan2(R[:, 1, 0], R[:, 0, 0])])

    h = simlib._csv(results / "imu" / name / "pigeon2" / "heading.csv")
    first = {s: v[0][0] for s, v in vio.items()}
    late = max(first.values())  # scored from when both have a place on the field

    def see(side, ok=lambda t: True, scale=1.0, fixed=False, delay=skid.LATENCY_S):
        return [(t, t + delay, z, skid.VIO_STD if fixed else s * scale) for t, z, s in zip(*vio[side]) if ok(t - late)]

    merge = lambda *v: sorted(sum(v, []), key=lambda q: q[1])
    gone = lambda t: t < 3
    gaps = lambda shift: lambda t: t < 1 or (t - 1 - shift) % 5 >= 2
    cases = {
        "Both work": {"front": see("front"), "rear": see("rear"), "both": merge(see("front"), see("rear")),
                      "front twice": merge(see("front"), see("front")),
                      "both, deviations x 3": merge(see("front", scale=3), see("rear", scale=3)),
                      "front, unsure left out": sure(see("front")), "rear, unsure left out": sure(see("rear")),
                      "both, unsure left out": sure(merge(see("front"), see("rear"))),
                      "both, over 5 cm left out": sure(merge(see("front"), see("rear")), 0.05),
                      "both, over 20 cm left out": sure(merge(see("front"), see("rear")), 0.2),
                      "both, squared": squared(merge(see("front"), see("rear"))),
                      "both, squared x 3": squared(merge(see("front", scale=3), see("rear", scale=3))),
                      "front, 3 cm": see("front", fixed=True), "rear, 3 cm": see("rear", fixed=True),
                      "both, 3 cm": merge(see("front", fixed=True), see("rear", fixed=True)),
                      "rear slower": see("rear", delay=SLOW_S),
                      "both, rear slower": merge(see("front"), see("rear", delay=SLOW_S)),
                      "same, newer added again": replayed(merge(see("front"), see("rear", delay=SLOW_S))),
                      "same, and unsure left out": replayed(sure(merge(see("front"), see("rear", delay=SLOW_S))))},
        "One stops after 3 s": {"front": see("front", gone), "rear": see("rear", gone),
                                "both": merge(see("front", gone), see("rear")), "both ": merge(see("front"), see("rear", gone)),
                                "both, unsure left out": sure(merge(see("front", gone), see("rear"))),
                                "both, unsure left out ": sure(merge(see("front"), see("rear", gone)))},
        "Each out for 2 s of every 5": {"front": see("front", gaps(0)), "rear": see("rear", gaps(2.5)),
                                        "both": merge(see("front", gaps(0)), see("rear", gaps(2.5))),
                                        "both, unsure left out": sure(merge(see("front", gaps(0)), see("rear", gaps(2.5))))},
    }
    errors = []
    for i in range(draws):
        t, moves = skid.wheels(src, w.lo, w.hi, *skid._PIECES, slip, np.random.default_rng([sum(map(ord, name)), i]))
        gyro = np.interp(t, h[:, 0] * 1e-9, np.unwrap(h[:, 1]))
        true = truth(t)
        k = t >= late + 0.2
        if k.sum() < 50:
            return None
        start = true[0] + [0, 0, simlib.start_heading_error(src)]
        m, doubt = skid.friction(moves, gyro)
        errors.append({(c, a): float(np.sqrt(np.mean(np.sum((skid.estimate(t, m[:, None], gyro, start, v, doubt)[k, :2] - true[k, :2]) ** 2, 1))))
                       for c, arms in cases.items() for a, v in arms.items()})
    mean = {q: float(np.mean([e[q] for e in errors])) for q in errors[0]}
    # Which side failed is chance: both count the same
    c = "One stops after 3 s"
    for a in ("both", "both, unsure left out"):
        mean[c, a] = (mean[c, a] + mean.pop((c, a + " "))) / 2
    # The two VIOs' own errors in the same images' poses
    near = [(i, int(np.abs(vio["rear"][0] - q).argmin())) for i, q in enumerate(vio["front"][0]) if q >= late]
    near = np.array([(i, j) for i, j in near if abs(vio["rear"][0][j] - vio["front"][0][i]) < 0.5 / FPS])
    off = {side: (v[1] - truth(v[0]))[near[:, i], :2] for i, (side, v) in enumerate(vio.items())}
    lo = max(w.lo, 0.0)
    return {"name": name, "errors": mean, "off": off, "std": {s: v[2] for s, v in vio.items()},
            "first": {s: first[s] - lo for s in first}, "seconds": float(w.hi - late)}


def _change(a, b, rng):
    """Mean change from A to B in %, over drives (geometric), and its 95 % range by resampling drives."""
    q = np.log(np.asarray(b) / np.asarray(a))
    m = q[rng.integers(len(q), size=(4000, len(q)))].mean(1)
    return [100 * (np.exp(x) - 1) for x in (q.mean(), *np.percentile(m, (2.5, 97.5)))]


def fuse(library, rear, results, cache, out, slip, draws, jobs):
    drives = [s for s in rendered(library, rear) if all((Path(out) / simlib.sim_name(s) / f"{q}.csv").exists() for q in ("front", "rear"))]
    F, D = (np.concatenate(x) for x in zip(*map(skid._pieces, sorted(Path(cache).glob("*.npz")))))
    with ProcessPoolExecutor(jobs, initializer=skid._keep_pieces, initargs=(F, D)) as ex:
        rs = [r for r in ex.map(partial(_drive, results=results, out=out, slip=slip, draws=draws), drives) if r]
    for r in rs:
        e = r["errors"]
        print(f"{r['name']:34s} {r['seconds']:5.1f} s  first fix {r['first']['front']:4.1f} {r['first']['rear']:4.1f} s  cm:",
              " ".join(f"{a} {100 * e['Both work', a]:.1f}" for a in ("front", "rear", "both", "front twice")))
    rng = np.random.default_rng(1)
    for label, some in (("All", rs), ("Hard matches", [r for r in rs if "hard" in r["name"]])):
        if not some:
            continue
        print(f"{label}: {len(some)} drives. RMSE cm: median (90th percentile); change from the mean of the two alone (front twice: from front), 95 % range")
        for c, a in some[0]["errors"]:
            x = np.array([r["errors"][c, a] for r in some])
            fixed = ", 3 cm" if a.endswith(", 3 cm") else ", unsure left out" if (c, a) == ("Both work", "both, unsure left out") else ""
            one = np.array([r["errors"][c, "front"] for r in some]) if a == "front twice" else np.array([(r["errors"][c, "front" + fixed] + r["errors"][c, "rear" + fixed]) / 2 for r in some])
            tail = "" if a != "front twice" and a.startswith(("front", "rear")) else \
                "  {:+.0f} % ({:+.0f} to {:+.0f}), better in {}".format(*_change(one, x, rng), np.sum(x < one))
            print(f"  {c:28s} {a:26s} {100 * np.median(x):5.1f} ({100 * np.percentile(x, 90):.1f}){tail}")
    f, b = (np.concatenate([r["off"][s] for r in rs]).ravel() for s in ("front", "rear"))
    best = np.mean([min(r["errors"]["Both work", "front"], r["errors"]["Both work", "rear"]) > r["errors"]["Both work", "both"] for r in rs])
    print(f"VIO's own errors, front and rear: correlation {np.corrcoef(f, b)[0, 1]:.2f}; {100 * best:.0f} % of drives: both better than the better one")
    for s in ("front", "rear"):
        far = np.concatenate([np.linalg.norm(r["off"][s], axis=1) for r in rs])
        print(f"  {s}: median error {100 * np.median(far):.1f} cm, published deviation {100 * np.median(np.concatenate([r['std'][s][:, :2].ravel() for r in rs])):.1f} cm")
    q = np.array([[r["first"]["front"], r["first"]["rear"]] for r in rs])
    print(f"First place on the field: front {q[:, 0].mean():.1f} s, rear {q[:, 1].mean():.1f} s, the first of them {q.min(1).mean():.1f} s (means); "
          f"over 1 s: {np.sum(q[:, 0] > 1)}, {np.sum(q[:, 1] > 1)}, {np.sum(q.min(1) > 1)} drives")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", choices=("render", "run", "fuse"))
    ap.add_argument("library")
    ap.add_argument("rear")
    ap.add_argument("--only", nargs="+")
    ap.add_argument("--results")
    ap.add_argument("--cache")
    ap.add_argument("--mild", action="store_true", help="wheels that slip half as much")
    ap.add_argument("--draws", type=int, default=3, help="draws of the wheel slip per drive")
    ap.add_argument("--replay")
    ap.add_argument("--out")
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args(argv)
    if a.action == "render":
        render(a.library, a.rear, a.only)
    elif a.action == "fuse":
        fuse(a.library, a.rear, a.results, a.cache, a.out, skid.SLIP["mild" if a.mild else "measured"], a.draws, a.jobs)
    else:
        run(a.library, a.rear, a.results, a.out, a.replay, a.jobs)


if __name__ == "__main__":
    main()
