"""Runs vio-core on every rendered setup: python -m placement.score [--jobs 6]

The estimator gets the raw images and a calibration that is wrong the way real ones are. The same DRAWS
of errors, the same IMU readings and the same wrong start are used for every setup of a drive.
"""

from __future__ import annotations

import argparse
import json
import re
import shutil
import sys
import time
import zlib
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve()
sys.path[:0] = [str(HERE.parents[2] / "bench"), str(HERE.parents[2] / "sim")]

from . import drives, setups  # noqa: E402

EXE = HERE.parents[3] / "vio-core/build/install/vioReplay/windowsx86-64/lib/vioReplay.exe"
DRAWS = 4
IMUS = ("navx-mxp", "pigeon2")  # the two most used
# As pvbench.simlib assumes for a careful calibration, and the distance between the cameras as the rig
# calibration finds it
FOCAL_ERROR, CENTER_ERROR_PX, STEREO_ERROR_DEG, POSITION_ERROR_M = 0.0005, 0.3, 0.03, 0.0002
START_ERROR = "0.05,1.5"  # m, deg: where robot code says the robot starts
VIO = ["--mode", "vio", "--imu-noise-scale", "10"]


def wrong(cams, drive, draw):
    """The calibration [(camera, T_BS)] with DRAW's errors: the same ones whatever the setup."""
    from scipy.spatial.transform import Rotation

    rng = np.random.default_rng([zlib.crc32(drive.encode()), draw])
    out = []
    for c, (m, T) in enumerate(cams):
        f, dx, dy = rng.normal(size=3) * (FOCAL_ERROR, CENTER_ERROR_PX, CENTER_ERROR_PX)
        turn, shift = rng.normal(size=3), rng.normal(size=3)
        T = T.copy()
        if c == 1:
            T[:3, :3] = T[:3, :3] @ Rotation.from_rotvec(np.radians(STEREO_ERROR_DEG) * turn).as_matrix()
            T[:3, 3] += POSITION_ERROR_M * shift
        out.append((replace(m, fx=m.fx * (1 + f), fy=m.fy * (1 + f), cx=m.cx + dx, cy=m.cy + dy), T))
    return out


def sensor_yaml(m, T):
    d = list(m.distortion) + [0.0] * (5 - len(m.distortion))
    text = ("sensor_type: camera\ncomment: placement\nT_BS:\n  cols: 4\n  rows: 4\n  data: ["
            + ", ".join(f"{x:.12g}" for x in T.ravel()) + f"]\nrate_hz: {drives.FPS:g}\nresolution: [{m.width}, {m.height}]\n"
            f"camera_model: pinhole\nintrinsics: [{m.fx:.9f}, {m.fy:.9f}, {m.cx:.9f}, {m.cy:.9f}]\n"
            f"distortion_model: radial-tangential\ndistortion_coefficients: [{', '.join(f'{x:.12g}' for x in d[:4])}]\n"
            f"distortion_k3: {d[4]:.12g}\n")
    return text + (f"distortion_rational: [{', '.join(f'{x:.12g}' for x in d[5:8])}]\n" if len(d) > 5 else "")


def images(src, cam, dst):
    """The video's frames as gray PNGs, which vioReplay reads; returns them too."""
    from frcsim import videostore

    folder = src / "mav0" / f"cam{cam}"
    names = [ln.split(",")[1].strip() for ln in (folder / "data.csv").read_text().splitlines() if ln and ln[0] != "#"]
    dst.mkdir(parents=True)
    cap, out = cv2.VideoCapture(str(videostore.video_path(folder))), []
    for n in names:
        ok, img = cap.read()
        if not ok:
            raise RuntimeError(f"{folder}: the video is shorter than data.csv")
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        cv2.imwrite(str(dst / n), g, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        out.append(g)
    cap.release()
    return out


def scene_depth(images2, cams, every=10):
    """Median distance (m) to what both cameras see, on every EVERYth frame."""
    from pvbench.simlib import rectify_pair

    (m0, T0), (m1, T1) = cams
    K, size, maps, poses = rectify_pair(m0, T0, m1, T1)
    b = float(np.linalg.norm(poses[0][:3, 3] - poses[1][:3, 3]))
    sgbm = cv2.StereoSGBM_create(0, 128, 5, 200, 800, 1, 0, 10, 100, 2)
    out = []
    for k in range(0, len(images2[0]), every):
        l, r = (cv2.resize(cv2.remap(images2[c][k], *maps[c], cv2.INTER_LINEAR), None, fx=0.5, fy=0.5) for c in (0, 1))
        d = sgbm.compute(l, r).astype(float) / 16
        d = d[(d > 0.5) & (cv2.Laplacian(cv2.GaussianBlur(l, (0, 0), 1.5), cv2.CV_64F).__abs__() > 2)]
        out.append(float(np.median(K[0, 0] / 2 * b / d)) if len(d) > 50 else None)
    return out


def tags(src, imgs, cams, times, gt):
    """Every PhotonVision tag pose of the left camera: seconds, tags, distance (m), error across the field (m) and in heading (deg)."""
    from frcsim.validate import read_field
    from pvbench import tagfusion
    from pvbench.tagdet import PhotonVisionDetector
    from pvbench.traj import yaw_of

    meta = json.loads((src / "photonvision.json").read_text(encoding="utf-8"))
    det = PhotonVisionDetector(meta.get("tag_family") or "tag36h11")
    size = float(meta.get("tag_size_m") or 0.1651)
    world = {t.id: t.corners_world(size) for t in read_field(src / "field.json")}
    m, T_BS = cams[0]
    out, seen = [], []
    for img, t in zip(imgs, times):
        found = [(i, px) for i, px in det.detect(img) if i in world]
        seen.append(len(found))
        got = tagfusion.tag_pose(found, world, size, m.K, m.distortion) if found else None
        if got:
            T_WC, _, n, dist = got
            X, g = T_WC @ np.linalg.inv(T_BS), gt.interp([t])
            yaw = np.degrees(abs(np.angle(np.exp(1j * (yaw_of(X[None, :3, :3]) - yaw_of(g.R))))))[0]
            out.append((float(t), int(n), float(dist), float(np.linalg.norm(X[:2, 3] - g.p[0, :2])), float(yaw)))
    return seen, out


def job(args):
    root, drive, name, tmp, draws = args
    from frcsim.validate import read_sensor_yaml
    from pvbench import simlib
    from pvbench.dataset import Dataset

    t0 = time.time()
    root = Path(root) / drive.replace("/", "_")
    _, pairs = setups.plan()
    sides = [(root / r, c) for r, c in pairs[name]]
    src = sides[0][0]
    work = Path(tmp) / f"{drive.replace('/', '_')}_{name}"
    clean(work)
    try:
        imgs = [images(s, c, work / "images" / f"cam{i}") for i, (s, c) in enumerate(sides)]
        cams = [read_sensor_yaml(s / "mav0" / f"cam{c}" / "sensor.yaml") for s, c in sides]
        ds = Dataset.load(src)
        frames = ds.frames[0] * 1e-9
        window = (frames[0], frames[-1])
        rows = []
        for draw in range(draws):
            cal = wrong(cams, drive, draw)
            for imu in IMUS:
                run = work / f"{draw}_{imu}"
                for i, (s, c) in enumerate(sides):
                    d = run / "mav0" / f"cam{i}"
                    d.mkdir(parents=True)
                    simlib._junction((work / "images" / f"cam{i}").resolve(), d / "data")
                    shutil.copy(s / "mav0" / f"cam{c}" / "data.csv", d)
                    (d / "sensor.yaml").write_text(sensor_yaml(*cal[i]))
                shutil.copytree(root / "imus" / imu, run / "mav0" / "imu0")
                gt = "state_groundtruth_estimate0"
                shutil.copytree(src / "mav0" / gt, run / "mav0" / gt)
                for f in ("field.json", "photonvision.json"):
                    shutil.copy(src / f, run)
                modes = {"vio": VIO, "vio_tags": [*VIO, "--tags", "--placed-start", START_ERROR]}
                if imu == IMUS[0]:
                    modes["vo"] = ["--mode", "vo"]
                for mode, a in modes.items():
                    est = work / f"{mode}_{draw}_{imu}.txt"
                    code = simlib.replay(EXE, run, est, a)
                    s = simlib.score_file(est, ds.gt, frames, mode == "vio_tags", window)
                    log = est.with_suffix(".log").read_text(encoding="utf-8")
                    ms = re.search(r"([\d.]+) ms/frame", log)
                    rows.append({"drive": drive, "setup": name, "mode": mode, "draw": draw, "imu": imu if mode != "vo" else "none",
                                 "exit": code, "ms": float(ms.group(1)) if ms else None, **s})
        seen, poses = tags(src, imgs[0], wrong(cams, drive, 0), frames, ds.gt)
        facts = {"drive": drive, "setup": name, "tags_seen": seen, "tag_poses": poses, "depth_m": scene_depth(imgs, cams),
                 "path_m": float(ds.gt.interp(frames).path_length())}
        return rows, facts, time.time() - t0
    finally:
        clean(work)


def clean(work):
    for j in Path(work).glob("*/mav0/cam*/data"):
        if j.is_junction():
            j.rmdir()  # first: removing the tree must not follow it
    shutil.rmtree(work, ignore_errors=True)


def write_imus(root, drive):
    from frcsim import imudevices

    d = Path(root) / drive.replace("/", "_")
    sim = None
    for imu in IMUS:
        if not (d / "imus" / imu / "data.csv").exists():
            sim = sim or imudevices.rebuild(d / "control")
            imudevices.write(sim, imu, d / "imus" / imu, int(sim.cfg["seed"]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--renders", default=str(drives.OUT))
    ap.add_argument("--out", default=str(HERE.parents[1] / "results"))
    ap.add_argument("--tmp", default=str(drives.OUT / "tmp"))
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--draws", type=int, default=DRAWS)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    runs, facts = out / "runs.jsonl", out / "facts.jsonl"
    done = {(r["drive"], r["setup"]) for r in map(json.loads, facts.read_text().splitlines())} if facts.exists() else set()
    _, pairs = setups.plan()
    ready = lambda d, n: all((Path(a.renders) / d.replace("/", "_") / r / "rendered.json").exists() for r, _ in pairs[n])
    todo = [(a.renders, d, n, a.tmp, a.draws) for d in drives.DRIVES for n in setups.SETUPS if (d, n) not in done and ready(d, n)]
    for d in dict.fromkeys(t[1] for t in todo):
        write_imus(a.renders, d)
    with ProcessPoolExecutor(a.jobs) as ex:
        fs = {ex.submit(job, t): t for t in todo}
        for f in as_completed(fs):
            _, d, n, *_ = fs[f]
            try:
                rows, fact, s = f.result()
            except Exception as e:  # noqa: BLE001  one failure mustn't lose the rest
                print(d, n, "FAILED", repr(e), flush=True)
                continue
            bad = [r for r in rows if r["exit"]]
            if bad:  # a crash is not the VIO losing its way: score it again next time
                print(d, n, "crashed:", sorted({(r["mode"], r["exit"]) for r in bad}), flush=True)
                continue
            with open(runs, "a", newline="\n") as fh:
                fh.writelines(json.dumps(r) + "\n" for r in rows)
            with open(facts, "a", newline="\n") as fh:
                fh.write(json.dumps(fact) + "\n")
            print(d, n, f"{s:.0f} s", flush=True)


if __name__ == "__main__":
    main()
