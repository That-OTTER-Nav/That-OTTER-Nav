"""What the stereo and the IMU calibration are worth, on EuRoC's real recordings.

    python -m pvbench.rigcal EUROC_DIR --replay vioReplay.exe --work DIR [--jobs 8]

The images stay as they are; only what VIO is told about the rig changes:

calibrated   the stereo calibration of the data set. The IMU's angles are 0.2 deg off, as our own IMU
             calibration was on three of these flights (0.14 to 0.23 deg, vioReplay --calibrate-imu)
parallel     no stereo calibration: the cameras are taken to look exactly the same way, their
             distance measured to the centimeter. They are really 0.82 deg apart, nearly all of it up
             and down
yaw+, yaw-   the same 0.82 deg, but sideways: the right camera turned that much to either side
square       no IMU calibration: the IMU is taken to sit square to the cameras. It is 1.7 deg off

The distance from the IMU to the left camera is always given to the centimeter, as with a ruler. The
corrections VIO makes while it runs are on, as on a robot. Writes calibration.csv to --work,
which must be a new directory.
"""

import argparse
import csv
import os
import re
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from . import traj as T

# As simlib's: the corrections that are on in the program and off in vioReplay
SHIPPED = ["--vo", "disparity_autocal=1", "--fusion", "accel_inflation=10"]
APART_DEG = 0.82
RUNS = [(rig, mode) for mode in ("vio", "vo") for rig in ("calibrated", "parallel", "yaw+", "yaw-", "square")
        if (rig, mode) != ("square", "vo")]
POSE = re.compile(r"(T_BS:.*?data: \[)(.*?)(\])", re.S)


def turn(deg):
    """About the camera's y axis, which points down: sideways."""
    a, X = np.radians(deg), np.eye(4)
    X[0, 0] = X[2, 2] = np.cos(a)
    X[0, 2], X[2, 0] = np.sin(a), -np.sin(a)
    return X


def pose(path):
    return np.array([float(x) for x in POSE.search(path.read_text())[2].split(",")]).reshape(4, 4)


def rigs(mav):
    left = pose(mav / "cam0/sensor.yaml")
    right = np.linalg.inv(left) @ pose(mav / "cam1/sensor.yaml")
    left[:3, 3] = left[:3, 3].round(2)
    square, parallel = left.copy(), np.eye(4)
    square[:3, :3] = square[:3, :3].round()
    parallel[0, 3] = right[0, 3].round(2)
    return {"calibrated": (left, right), "parallel": (left, parallel), "yaw+": (left, right @ turn(APART_DEG)),
            "yaw-": (left, right @ turn(-APART_DEG)), "square": (square, right)}


def prepare(mav, dst, left, right):
    for cam, X in (("cam0", left), ("cam1", left @ right)):
        (dst / "mav0" / cam).mkdir(parents=True)
        numbers = ", ".join(f"{x:.12g}" for x in X.ravel())
        text = POSE.sub(lambda m: m[1] + numbers + m[3], (mav / cam / "sensor.yaml").read_text(), count=1)
        (dst / "mav0" / cam / "sensor.yaml").write_text(text)
        shutil.copy(mav / cam / "data.csv", dst / "mav0" / cam)
        link(mav / cam / "data", dst / "mav0" / cam / "data")
    shutil.copytree(mav / "imu0", dst / "mav0/imu0")


def link(target, path):
    if os.name == "nt":
        import _winapi

        _winapi.CreateJunction(str(target.resolve()), str(path))
    else:
        path.symlink_to(target.resolve())


def ground_truth(mav):
    a = np.loadtxt(mav / "state_groundtruth_estimate0/data.csv", delimiter=",", skiprows=1)
    return T.Trajectory(a[:, 0] * 1e-9, a[:, 1:4], a[:, [5, 6, 7, 4]])


def run(exe, flight, rig, mode, work):
    out = work / f"{flight.name}_{rig}_{mode}.txt"
    args = [exe, work / rig / flight.name, "--mode", mode, "--out", out, "--threads", "2", *SHIPPED]
    if rig != "square":
        args += ["--mount-error-deg", "0.2"]
    subprocess.run([str(a) for a in args], check=True, capture_output=True)
    e = np.loadtxt(out)
    error = T.ate(T.Trajectory(e[:, 0], e[:, 1:4], e[:, 4:8]), ground_truth(flight / "mav0"))
    return {"flight": flight.name, "mode": mode, "rig": rig, "ate_m": round(error["se3_aligned"]["trans_m"]["rmse"], 4)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("euroc", type=Path)
    ap.add_argument("--replay", required=True)
    ap.add_argument("--work", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    flights = sorted(d.parent for d in a.euroc.glob("*/mav0"))
    for f in flights:
        for rig, (left, right) in rigs(f / "mav0").items():
            prepare(f / "mav0", a.work / rig / f.name, left, right)
    with ThreadPoolExecutor(a.jobs) as pool:
        jobs = [pool.submit(run, a.replay, f, rig, mode, a.work) for f in flights for rig, mode in RUNS]
        rows = [j.result() for j in jobs]
    with open(a.work / "calibration.csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)
    for mode in ("vio", "vo"):
        table = {rig: np.array([r["ate_m"] for r in rows if (r["rig"], r["mode"]) == (rig, mode)])
                 for rig, m in RUNS if m == mode}
        for rig, e in table.items():
            print(f"{mode:4}{rig:11} median {np.median(e):.3f} m, mean {e.mean():.3f} m, "
                  f"calibrated better in {(table['calibrated'] < e).sum()} of {len(e)}")


if __name__ == "__main__":
    main()
