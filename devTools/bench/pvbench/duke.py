"""A real Quest 3 against our VIO, on the recordings of Duke's headset study (arXiv 2508.08642).

    python -I -m zipfile -e Datasets.zip RAW          # from the study's project page; scene 1 is enough
    python -m pvbench.duke convert RAW EUROC
    python -m pvbench.duke run EUROC OUT
    python -m pvbench.duke score RAW EUROC OUT --csv benchmarks/questnav_duke.csv [--also BASALT=DIR]

A person wore a Quest 3, a Vision Pro and a RealSense D435i on one helmet, under motion capture. We
get the D435i's images and IMU; the headsets' poses are the study's own logs.

Every system is scored alike: over the time our VIO ran, with one lever arm per device to its
motion-capture marker (fitted over all runs), one time offset per run (within +-100 ms) and an SE(3)
alignment without scale. Those fits are needed because neither the lever arms nor a common clock are
published, and they flatter every system a little.
"""

from __future__ import annotations

import argparse
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from decimal import Decimal
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares, minimize_scalar
from scipy.spatial.transform import Rotation, Slerp

from . import modes
from .questnav import write_rows

HEADSETS = {"Quest 3": "MetaQuest3", "Vision Pro": "AppleVisionPro"}
OURS = {"vio": ["--mode", "vio", "--imu-noise-scale", "10"], "vo": ["--mode", "vo"]}
LABELS = {"vio": "Ours (VIO)", "vo": "Ours (VO)", "truestart": "Ours (VIO), started at the true pose and speed"}
MAX_OFFSET_S = 0.1
GOOD_M = 0.10  # runs of ours this good place the camera rig on the marker

# The study's calibration, for its rectified images: left camera to IMU, and the right one 5 cm beside it
K = [390.419, 390.419, 324.634, 237.641]
T_IMU_LEFT = np.array([
    [0.999944904194234, -0.005995896892388268, -0.008616135818367872, 0.0023130500079081386],
    [0.006012909442446831, 0.999980021103111, 0.0019499524761188655, -0.003716484612968404],
    [0.008604271963486907, -0.0020016530863356564, 0.9999609791831384, -0.008346089313981597],
    [0, 0, 0, 1]])
BASELINE_M = 0.0499892


def ns(text):
    return int(Decimal(text) * 10**9)


def names(raw):
    return sorted(d.name[3:] for d in Path(raw).glob("S1_*"))


def _transform(T):
    return f"T_BS:\n  cols: 4\n  rows: 4\n  data: {[float(x) for x in np.ravel(T)]}\n"


def convert(raw, out):
    right = np.eye(4)
    right[0, 3] = BASELINE_M
    for name in names(raw):
        src, dst = Path(raw) / f"S1_{name}" / "data" / "sensor", Path(out) / name / "mav0"
        for c, T in enumerate((T_IMU_LEFT, T_IMU_LEFT @ right)):
            d = dst / f"cam{c}"
            (d / "data").mkdir(parents=True, exist_ok=True)
            rows = []
            for line in (src / f"cam{c}.csv").read_text().split("\n"):
                if line.strip():
                    s = line.split()[0]
                    rows.append(f"{ns(s)},{ns(s)}.png\n")
                    if not (d / "data" / f"{ns(s)}.png").exists():
                        os.link(src / f"cam{c}" / f"{s}.png", d / "data" / f"{ns(s)}.png")
            (d / "data.csv").write_text("#timestamp [ns],filename\n" + "".join(rows), newline="\n")
            (d / "sensor.yaml").write_text(
                f"sensor_type: camera\n{_transform(T)}rate_hz: 30\nresolution: [640, 480]\ncamera_model: pinhole\n"
                f"intrinsics: {K}\ndistortion_model: radial-tangential\ndistortion_coefficients: [0, 0, 0, 0]\n", newline="\n")
        d = dst / "imu0"
        d.mkdir(parents=True, exist_ok=True)
        rows = [line.split(",", 1) for line in (src / "imu" / "data.csv").read_text().splitlines() if line.strip()]
        (d / "data.csv").write_text("#timestamp [ns],w_x,w_y,w_z,a_x,a_y,a_z\n" + "".join(f"{ns(t)},{r}\n" for t, r in rows), newline="\n")
        # Densities of the BMI055 data sheet, random walks of the study's ORB-SLAM3 settings
        (d / "sensor.yaml").write_text(
            f"sensor_type: imu\n{_transform(np.eye(4))}rate_hz: 200\ngyroscope_noise_density: 2.44e-4\n"
            "gyroscope_random_walk: 1.6640888988727792e-5\naccelerometer_noise_density: 1.47e-3\naccelerometer_random_walk: 3.2245614068403440e-4\n", newline="\n")


def replay(exe, src, dst, args):
    dst.mkdir(parents=True, exist_ok=True)
    env = {"VIO_PRESETS": str(Path(__file__).resolve().parents[3] / "vio-core" / "imu-presets.json"), **os.environ}
    with open(dst / "log.txt", "w", encoding="utf-8") as log:
        subprocess.run([str(exe), str(src), *args, "--threads", "2", "--out-dir", str(dst)], stdout=log, stderr=log, env=env, check=True)


def run(euroc, out, exe, jobs):
    todo = [(exe, d, Path(out) / mode / d.name, [*a, "--no-gt-start"]) for d in sorted(Path(euroc).glob("*")) for mode, a in OURS.items()]
    with ThreadPoolExecutor(jobs) as ex:
        list(ex.map(lambda t: replay(*t), todo))


# ---- Scores ---------------------------------------------------------------------------------------


def poses(path, ours=False):
    """(t s, p, q xyzw) of a pose log, ours (ns, wxyz) or the study's (s, xyzw)."""
    a = np.array([[float(x) for x in line.replace(",", " ").split()[:8]] for line in open(path) if line[:1].isdigit()])
    a = a[np.linalg.norm(a[:, 4:8], axis=1) > 0.5]
    a = a[np.r_[True, np.diff(a[:, 0]) > 0]]
    return (a[:, 0] * 1e-9, a[:, 1:4], a[:, [5, 6, 7, 4]]) if ours else (a[:, 0], a[:, 1:4], a[:, 4:8])


def align(p, g):
    mp, mg = p.mean(0), g.mean(0)
    U, _, Vt = np.linalg.svd((g - mg).T @ (p - mp))
    A = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return A, mg - A @ mp


class Pair:
    """One run of one system, and the motion capture of its marker."""

    def __init__(self, est, gt, window):
        self.est, self.gt = est, gt
        self.turn, self.gt_turn = (Slerp(x[0], Rotation.from_quat(x[2])) for x in (est, gt))
        lo, hi = max(window[0], est[0][0], gt[0][0]), min(window[1], est[0][-1], gt[0][-1])
        self.t = np.arange(lo + MAX_OFFSET_S + 0.02, hi - MAX_OFFSET_S - 0.02, 1 / 30)

    def points(self, offset, lever):
        u = self.t + offset
        at = lambda t, x: np.stack([np.interp(t, x[0], x[1][:, k]) for k in range(3)], 1)  # noqa: E731
        return at(u, self.est) + self.turn(u).apply(lever), at(self.t, self.gt)

    def errors(self, offset, lever, scale=False):
        p, g = self.points(offset, lever)
        if scale:
            A, _ = align(p, g)
            q, h = (p - p.mean(0)) @ A.T, g - g.mean(0)
            p = p * (q * h).sum() / (q * q).sum()
        A, b = align(p, g)
        return p @ A.T + b - g

    def rmse(self, offset, lever, scale=False):
        return float(np.sqrt((self.errors(offset, lever, scale) ** 2).sum(1).mean()))

    def offset(self, lever):
        grid = np.arange(-MAX_OFFSET_S, MAX_OFFSET_S + 1e-9, 0.01)
        k = grid[np.argmin([self.rmse(x, lever) for x in grid])]
        lo, hi = max(-MAX_OFFSET_S, k - 0.012), min(MAX_OFFSET_S, k + 0.012)
        return float(minimize_scalar(lambda x: self.rmse(x, lever), bounds=(lo, hi), method="bounded").x)


def lever_arm(pairs):
    lever = np.zeros(3)
    for _ in range(8):
        offsets = [p.offset(lever) for p in pairs]
        lever = least_squares(lambda x: np.concatenate([p.errors(o, x)[::5].ravel() / np.sqrt(len(p.t) / 5) for p, o in zip(pairs, offsets)]),
                              lever, loss="soft_l1", f_scale=0.02).x
    return lever


def marker(raw, name):
    return poses(Path(raw) / f"S1_{name}" / "data" / "gt" / "gt_ORB.csv")


def true_start(raw, euroc, out, exe, runs, vio, lever, jobs):
    """Runs ours again from the marker's pose and speed, to see what the moving start costs."""
    offsets = [p.offset(lever) for p in vio]
    # The camera's angle on the marker, from the turns both make in half a second: drift does not matter
    turns = [[], []]
    for p, o in zip(vio, offsets):
        for R, t, out_ in ((p.gt_turn, p.t, turns[0]), (p.turn, p.t + o, turns[1])):
            out_.append((R(t[:-15]).inv() * R(t[15:])).as_rotvec())
    a, b = (np.concatenate(x) for x in turns)
    mount = Rotation.align_vectors(a, b)[0]
    for _ in range(5):  # without the moments our VIO got wrong
        left = np.linalg.norm(a - mount.apply(b), axis=1)
        k = left < 3 * np.median(left)
        mount = Rotation.align_vectors(a[k], b[k])[0]
    print(f"turns agree to {np.degrees(np.median(left)):.2f} deg in the median")
    for name, p, o in zip(runs, vio, offsets):
        t, x, q = p.gt
        R = Rotation.from_quat(q) * mount
        x, q = x - R.apply(lever), R.as_quat()
        d = Path(euroc) / name / "mav0" / "state_groundtruth_estimate0"
        d.mkdir(parents=True, exist_ok=True)
        (d / "data.csv").write_text("#timestamp [ns],p,q\n" + "".join(
            f"{round((a + o) * 1e9)},{b[0]:.9f},{b[1]:.9f},{b[2]:.9f},{c[3]:.9f},{c[0]:.9f},{c[1]:.9f},{c[2]:.9f}\n"
            for a, b, c in zip(t, x, q)), newline="\n")
    with ThreadPoolExecutor(jobs) as ex:
        list(ex.map(lambda n: replay(exe, Path(euroc) / n, Path(out) / "truestart" / n, [*OURS["vio"], "--gt-start"]), runs))


def score(raw, euroc, out, exe, jobs, also):
    runs, out = names(raw), Path(out)
    mine = {n: poses(out / "vio" / n / "estimate.csv", ours=True) for n in runs}
    rig = lambda folder: [Pair(poses(Path(folder) / n / "estimate.csv", ours=True), marker(raw, n), mine[n][0][[0, -1]]) for n in runs]  # noqa: E731
    systems = {}
    for label, device in HEADSETS.items():
        pairs = []
        for n in runs:
            d = Path(raw) / f"S1_{n}" / "data"
            pairs.append(Pair(poses(next((d / "xr").glob(f"{device}*_updated.csv"))), poses(next((d / "gt").glob(f"{device}*"))), mine[n][0][[0, -1]]))
        systems[label] = pairs, lever_arm(pairs)
    vio = rig(out / "vio")
    lever = lever_arm([p for p in vio if p.rmse(p.offset(np.zeros(3)), np.zeros(3)) < GOOD_M])
    true_start(raw, euroc, out, exe, runs, vio, lever, jobs)
    for folder, label in LABELS.items():
        systems[label] = rig(out / folder), lever
    for label, folder in also.items():
        systems[label] = rig(folder), lever
    rows = []
    for label, (pairs, arm) in systems.items():
        for n, p in zip(runs, pairs):
            o = p.offset(arm)
            path = np.linalg.norm(np.diff(p.points(o, arm)[1][::3], axis=0), axis=1).sum()
            rows.append({"run": n, "system": label, "seconds": float(p.t[-1] - p.t[0]), "path_m": float(path), "ate_m": p.rmse(o, arm),
                         "ate_scaled_m": p.rmse(o, arm, scale=True), "offset_ms": o * 1e3})
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", choices=("convert", "run", "score"))
    ap.add_argument("folders", nargs="+", help="convert: RAW EUROC; run: EUROC OUT; score: RAW EUROC OUT")
    ap.add_argument("--replay")
    ap.add_argument("--jobs", type=int, default=5)
    ap.add_argument("--csv")
    ap.add_argument("--also", action="append", default=[], metavar="NAME=DIR", help="DIR/<run>/estimate.csv of another system on the same camera")
    a = ap.parse_args(argv)
    if a.action == "convert":
        return convert(*a.folders)
    exe = a.replay or modes.find_vio_replay()
    if a.action == "run":
        return run(*a.folders, exe, a.jobs)
    rows = score(*a.folders, exe, a.jobs, dict(x.split("=", 1) for x in a.also))
    if a.csv:
        write_rows(a.csv, rows)
    for s in dict.fromkeys(r["system"] for r in rows):
        e, k = (np.array([r[c] for r in rows if r["system"] == s]) * 100 for c in ("ate_m", "ate_scaled_m"))
        print(f"{s:46} median {np.median(e):6.2f} cm  mean {e.mean():8.2f}  worst {e.max():8.2f}  | with scale: median {np.median(k):5.2f}  mean {k.mean():8.2f}")


if __name__ == "__main__":
    main()
