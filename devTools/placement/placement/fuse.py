"""Two devices on one robot, their paths averaged: python -m placement.fuse run DIR && python -m placement.fuse report DIR

No new rendering: the same drives were rendered with several camera setups, so two setups stand for two
devices. Each has a calibration error of its own. The same IMU for both stands for one IMU that both
read (identical readings), two different ones for an IMU per device.
"""

from __future__ import annotations

import argparse
import itertools
import shutil
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import drives, score, setups

SETUPS = ("control", "height_0.25", "height_0.9", "tilt_-10", "fov_100")  # none clearly worse than the control
DRAWS = 2
MODES = {"vio": score.VIO, "vio_tags": [*score.VIO, "--tags", "--placed-start", score.START_ERROR]}


def job(args):
    out, drive, name = args
    from frcsim.validate import read_sensor_yaml
    from pvbench import simlib

    key = drive.replace("/", "_")
    root = drives.OUT / key
    sides = [(root / r, c) for r, c in setups.plan()[1][name]]
    src, work, gt = sides[0][0], Path(out) / "tmp" / f"{key}_{name}", "state_groundtruth_estimate0"
    score.clean(work)
    try:
        for i, (s, c) in enumerate(sides):
            score.images(s, c, work / "images" / f"cam{i}")
        cams = [read_sensor_yaml(s / "mav0" / f"cam{c}" / "sensor.yaml") for s, c in sides]
        for draw in range(DRAWS):
            cal = score.wrong(cams, drive + name, draw)  # the name too: no two devices share their errors
            for imu in score.IMUS:
                run = work / f"{draw}_{imu}"
                for i, (s, c) in enumerate(sides):
                    d = run / "mav0" / f"cam{i}"
                    d.mkdir(parents=True)
                    simlib._junction((work / "images" / f"cam{i}").resolve(), d / "data")
                    shutil.copy(s / "mav0" / f"cam{c}" / "data.csv", d)
                    (d / "sensor.yaml").write_text(score.sensor_yaml(*cal[i]))
                shutil.copytree(root / "imus" / imu, run / "mav0" / "imu0")
                shutil.copytree(src / "mav0" / gt, run / "mav0" / gt)
                for f in ("field.json", "photonvision.json"):
                    shutil.copy(src / f, run)
                for mode, a in MODES.items():
                    simlib.replay(score.EXE, run, Path(out) / "est" / key / name / f"{mode}_{draw}_{imu}.txt", a)
    finally:
        score.clean(work)
    return drive, name


def errors(out, drive, mode):
    """{(setup, draw, imu): error across the field at each frame (m), nan where there is no pose}"""
    from pvbench import simlib
    from pvbench.dataset import Dataset

    key = drive.replace("/", "_")
    ds = Dataset.load(drives.OUT / key / "control")
    t = ds.frames[0] * 1e-9
    t = t[(t >= ds.gt.t[0]) & (t <= ds.gt.t[-1])]
    found = {}
    for s, draw, imu in itertools.product(SETUPS, range(DRAWS), score.IMUS):
        est = simlib.read_tum(Path(out) / "est" / key / s / f"{mode}_{draw}_{imu}.txt")
        q = t[(t >= est.t[0]) & (t <= est.t[-1])]
        x = est.interp(q)
        x.t = q
        a, g = (x, ds.gt.interp(q)) if mode == "vio_tags" else simlib.anchor(x, ds.gt)
        e = np.full((len(t), 2), np.nan)
        e[np.searchsorted(t, q)] = (a.p - g.p)[:, :2]
        found[s, draw, imu] = e
    return found


def rms(e):
    return float(np.sqrt((e**2).sum(1).mean()))


def pair(x, y):
    """(each alone, averaged, correlation of the errors) over the frames both have."""
    k = ~np.isnan(x[:, 0] + y[:, 0])
    x, y = x[k], y[k]
    return rms(x), rms(y), rms((x + y) / 2), float((x * y).sum() / np.sqrt((x * x).sum() * (y * y).sum()))


def report(out):
    mean = lambda v: float(np.exp(np.mean(np.log(v))))  # noqa: E731
    print("mode      IMUs    correlation  against one device (90% range), by drive  against the better one  better than both")
    for mode in MODES:
        found = {d: errors(out, d, mode) for d in drives.DRIVES}
        for shared in (False, True):
            by = {d: [pair(x, y) for (a, x), (b, y) in itertools.combinations(e.items(), 2) if a[0] != b[0] and (a[2] == b[2]) == shared]
                  for d, e in found.items()}
            ratio = [mean([f / np.hypot(a, b) * np.sqrt(2) for a, b, f, _ in v]) for v in by.values()]
            rng = np.random.default_rng(0)
            lo, hi = np.quantile([mean(rng.choice(ratio, len(ratio))) for _ in range(2000)], (0.05, 0.95))
            every = [p for v in by.values() for p in v]
            print(f"{mode:9} {'one ' if shared else 'two '} {np.mean([np.mean([p[3] for p in v]) for v in by.values()]):10.2f}"
                  f"   x{mean(ratio):.2f} ({lo:.2f} to {hi:.2f}) {np.round(ratio, 2)}  x{mean([f / min(a, b) for a, b, f, _ in every]):.2f}"
                  f"  {100 * np.mean([f < min(a, b) for a, b, f, _ in every]):.0f}%")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=("run", "report"))
    ap.add_argument("dir")
    ap.add_argument("--jobs", type=int, default=5)
    a = ap.parse_args()
    if a.action == "report":
        return report(a.dir)
    with ProcessPoolExecutor(a.jobs) as ex:
        for d in ex.map(job, [(a.dir, d, s) for d in drives.DRIVES for s in SETUPS]):
            print(*d, flush=True)


if __name__ == "__main__":
    main()
