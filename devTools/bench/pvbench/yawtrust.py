"""When should tag poses use the gyro's yaw? The rules of simlib.TagWheels under gyro errors
measured in real matches (`python -m vioconv gyroyaw`; BENCHMARKS.md, "Gyro yaw and AprilTags").

    python -m pvbench.yawtrust D:/frc-sim-library/v3 --out results/simlib [--jobs 4]

Needs simlib's detections and simulated IMUs (`python -m pvbench.simlib run LIBRARY --steps tags`).
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .dataset import _csv
from .simlib import TagWheels, simulations, sim_name

RULES = ("free", "always", "corrected", "fallback")
GYROS = {  # start heading error (deg), drift (deg/s), scale error; drift and scale from real matches
    "perfect": (0.0, 0.0, 0.0),
    "Pigeon 2, typical": (1.0, 0.011, 0.0016),
    "Pigeon 2, 90th percentile": (2.5, 0.022, 0.0026),
    "Pigeon 2 with its scale off": (1.0, 0.003, 0.0103),
    "ADIS16470, typical": (1.0, 0.081, 0.0016),
}


def one(args):
    src, out = Path(args[0]), Path(args[1])
    name = sim_name(src)
    det = out / "tags" / f"{name}.npz"
    done = out / "est" / name / "done.json"
    if not (src / "field.json").exists() or not det.exists() or not done.exists():
        return []
    w = TagWheels(src, det)
    if not w.frames:
        return []
    # the drawn device's sample times with the true yaw: GYROS holds the whole error
    h = _csv(out / "imu" / name / json.loads(done.read_text())["drawn_imu"] / "heading.csv")
    R = w.ds.gt.interp(np.clip(h[:, 0] * 1e-9, w.ds.gt.t[0], w.ds.gt.t[-1])).R
    h[:, 1] = np.arctan2(R[:, 1, 0], R[:, 0, 0])
    rows = []
    for gyro, (start, drift, scale) in GYROS.items():
        for rule in RULES:
            t, x = w.run(h, rule, start, drift, scale)
            k = (t >= w.lo) & (t <= w.hi)
            g = w.ds.gt.interp(np.clip(t[k], w.ds.gt.t[0], w.ds.gt.t[-1]))
            T = np.tile(np.eye(4), (k.sum(), 1, 1))
            T[:, :3, :3], T[:, :3, 3] = g.R, g.p
            T = T @ w.T_BC
            dyaw = np.angle(np.exp(1j * (x[k, 2] - np.arctan2(T[:, 1, 0], T[:, 0, 0]))))
            rows.append({"sim": name, "gyro": gyro, "rule": rule,
                         "xy_rmse_m": float(np.sqrt(np.mean(np.sum((x[k, :2] - T[:, :2, 3]) ** 2, 1)))),
                         "yaw_rmse_deg": float(np.degrees(np.sqrt(np.mean(dyaw**2))))})
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(prog="pvbench.yawtrust", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("library")
    ap.add_argument("--out", default="results/simlib")
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args(argv)
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = [r for rs in ex.map(one, [(s, a.out) for s in simulations(a.library)]) for r in rs]
    if not rows:
        print("no simulations with detections; run pvbench.simlib first", file=sys.stderr)
        return 2
    with open(Path(a.out) / "yawtrust.csv", "w", newline="", encoding="utf-8") as f:
        c = csv.DictWriter(f, rows[0])
        c.writeheader()
        c.writerows(rows)
    print(f"{len({r['sim'] for r in rows})} simulations; median (90th percentile) horizontal RMS error, cm")
    print("| Gyro | " + " | ".join(RULES) + " |\n|---|" + "---:|" * len(RULES))
    for gyro in GYROS:
        e = [[100 * r["xy_rmse_m"] for r in rows if (r["gyro"], r["rule"]) == (gyro, q)] for q in RULES]
        print(f"| {gyro} | " + " | ".join(f"{np.median(v):.1f} ({np.percentile(v, 90):.1f})" for v in e) + " |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
