"""Our VIO on VECtor's wheeled recordings (star-datasets.github.io/vector), which no setting was chosen on.

    python -m pvbench.vector convert RAW EUROC             # RAW holds the *1.synced.* files and calib/
    python -m pvbench.vector run EUROC OUT --replay vioReplay
    python -m pvbench.vector half EUROC HALF               # half-size images and BASALT's calibration files
    python -m pvbench.vector score EUROC OUT --csv benchmarks/vector.csv [--also "BASALT=DIR"]

RAW needs, for each run, the bags of the left and right camera and the imu and gt text files, and in
calib/ the four YAML files named in CALIB from the calibration page.

A cart (dolly) or a scooter carried the cameras through long corridors. The truth is the lidar's pose,
matched to a scan of the building. Its clock is off by up to 0.14 s in some runs, which the gyro shows
(clock_offset), and it jumps in places (steady). Both are corrected from the truth and the IMU alone,
so every system is scored on the same poses, after an SE(3) alignment without scale.

ate_m aligns the whole path. VECtor's paper (arXiv 2207.01404) aligns only the first N poses, without saying
how many; ate_start_*_m do that with the first 5, 10 and 30 s and, as it does, keep every pose. rpe_*_m
is the error of the motion over 0.1 and 1 s.
"""

from __future__ import annotations

import argparse
import bz2
import json
import os
import struct
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from decimal import Decimal
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp

from . import modes
from .duke import align, poses, replay
from .questnav import write_rows

RUNS = ["corridors-dolly", "school-dolly", "units-dolly", "school-scooter", "units-scooter"]
CALIB = {
    "imu": "large_scale_camera_imu_extrinsic_results1",
    "cameras": "large_scale_joint_camera_extrinsic_results",
    "lidar": "camera_lidar_extrinsic_results",
    "noise": "imu_intrinsic_results",
}
BASE = ["--mode", "vio", "--imu-noise-scale", "10", "--background", "80,50", "--no-gt-start"]
STEREO, ACCEL = ["--vo", "disparity_autocal=1"], ["--fusion", "accel_inflation=10"]
SMALL = ["--tracking-width", "640"]
OURS = {
    "Ours (VIO), default settings": [*BASE, *STEREO, *ACCEL, *SMALL],
    "Ours (VIO), default settings and tight fusion": [*BASE, *STEREO, *ACCEL, *SMALL, "--tight", "--window-ms", "40"],
    "Ours (VIO), default settings, full-size images": [*BASE, *STEREO, *ACCEL],
    "Ours (VIO), default settings, no place recognition": [*BASE, *STEREO, *ACCEL, *SMALL, "--no-map-reuse"],
    "Ours (VIO), only Refine Stereo Calibration": [*BASE, *STEREO, *SMALL],
    "Ours (VIO), only Accelerometer Noise": [*BASE, *ACCEL, *SMALL],
    "Ours (VIO), both corrections off": [*BASE, *SMALL],
    "Ours (VO)": ["--mode", "vo", "--no-gt-start", "--background", "80,50", *SMALL],
}
START_S = (5, 10, 30)
RPE_S = (0.1, 1.0)
JUMP_MPS2 = 25.0  # no cart accelerates like this: the lidar was matched to the wrong place


# ---- Conversion -----------------------------------------------------------------------------------


def _header(b):
    out, i = {}, 0
    while i < len(b):
        n = struct.unpack_from("<I", b, i)[0]
        key, value = b[i + 4 : i + 4 + n].split(b"=", 1)
        out[key.decode()] = value
        i += 4 + n
    return out


def chunks(bag):
    """(position, size) of every compressed chunk of a ROS bag (format 2.0)."""
    out, total, size = [], None, os.path.getsize(bag)
    with open(bag, "rb") as f:
        if f.readline() != b"#ROSBAG V2.0\n":
            raise ValueError(f"{bag} is not a ROS bag")
        while f.tell() < size:
            h = _header(f.read(struct.unpack("<I", f.read(4))[0]))
            n = struct.unpack("<I", f.read(4))[0]
            if h["op"] == b"\x03":
                total = struct.unpack("<I", h["chunk_count"])[0]
            if h["op"] == b"\x05":
                if h["compression"] != b"bz2":
                    raise ValueError(f"{bag}: chunks are {h['compression'].decode()}, not bz2")
                out.append((f.tell(), n))
            f.seek(n, 1)
    if len(out) != total:
        raise ValueError(f"{bag} is incomplete: {len(out)} of {total} chunks")
    return out


def images(chunk):
    """(stamp in ns, image) of every sensor_msgs/Image in a decompressed chunk."""
    i = 0
    while i < len(chunk):
        n = struct.unpack_from("<I", chunk, i)[0]
        h = _header(chunk[i + 4 : i + 4 + n])
        i += 4 + n
        n = struct.unpack_from("<I", chunk, i)[0]
        i += 4
        if h["op"] == b"\x02":
            _, sec, nsec, k = struct.unpack_from("<IIII", chunk, i)
            j = i + 16 + k
            height, width, k = struct.unpack_from("<III", chunk, j)
            encoding = chunk[j + 12 : j + 12 + k]
            j += 12 + k
            _, step, size = struct.unpack_from("<BII", chunk, j)
            if encoding != b"mono8" or size != height * step:
                raise ValueError(f"unexpected image: {encoding}, {size} bytes")
            yield sec * 10**9 + nsec, np.frombuffer(chunk, np.uint8, size, j + 9).reshape(height, step)[:, :width]
        i += n


def _unpack(job):
    import cv2

    cv2.setNumThreads(1)
    bag, part, out, shift = job
    stamps = []
    with open(bag, "rb") as f:
        for pos, n in part:
            f.seek(pos)
            for t, image in images(bz2.decompress(f.read(n))):
                if not cv2.imwrite(f"{out}/{t + shift}.png", image, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                    raise OSError(f"cannot write {out}/{t + shift}.png")
                stamps.append(t + shift)
    return stamps


def _rigid(values):
    T = np.array(values, float).reshape(4, 4)
    u, _, v = np.linalg.svd(T[:3, :3])
    T[:3, :3] = u @ v
    return T


def _table(path):
    rows = [line.split() for line in Path(path).read_text().splitlines() if line.strip() and line[0] != "#"]
    return [int(Decimal(r[0]) * 10**9) for r in rows], np.array([r[1:] for r in rows], float)


def _yaml_transform(T):
    return f"T_BS:\n  cols: 4\n  rows: 4\n  data: {[float(x) for x in np.ravel(T)]}\n"


def imu_poses(p, q, T_IMU_LIDAR):
    """Poses of the lidar (xyzw) -> poses of the IMU."""
    T = np.linalg.inv(T_IMU_LIDAR)
    R = Rotation.from_quat(q)
    return p + R.apply(T[:3, 3]), (R * Rotation.from_matrix(T[:3, :3])).as_quat()


def convert(raw, out, runs, jobs):
    c = {k: yaml.safe_load((Path(raw) / "calib" / f"{v}.yaml").read_text()) for k, v in CALIB.items()}
    left = np.linalg.inv(_rigid(c["imu"]["cam0"]["T_cam_imu"]))
    right = left @ _rigid(c["cameras"]["cam1"]["T_cam0_cam1"])
    lidar = left @ _rigid(c["lidar"]["cam0"]["T_cam_lidar"])
    shift = round(c["imu"]["cam0"]["timeshift_cam_imu"] * 1e9)  # Kalibr's: the images' stamps are early
    with ProcessPoolExecutor(jobs) as ex:
        for run in runs:
            src, dst = f"{Path(raw) / run.replace('-', '_')}1.synced", Path(out) / run / "mav0"
            for cam, side, T in (("cam0", "left", left), ("cam1", "right", right)):
                (dst / cam / "data").mkdir(parents=True, exist_ok=True)
                bag = f"{src}.{side}_camera.bag"
                parts = chunks(bag)
                todo = [(bag, parts[i : i + 40], str(dst / cam / "data"), shift) for i in range(0, len(parts), 40)]
                stamps = sorted(t for part in ex.map(_unpack, todo) for t in part)
                (dst / cam / "data.csv").write_text("#timestamp [ns],filename\n" + "".join(f"{t},{t}.png\n" for t in stamps), newline="\n")
                k = c["imu"][cam]
                (dst / cam / "sensor.yaml").write_text(
                    f"sensor_type: camera\n{_yaml_transform(T)}rate_hz: 30\nresolution: {k['resolution']}\ncamera_model: pinhole\n"
                    f"intrinsics: {k['intrinsics']}\ndistortion_model: radial-tangential\n"
                    f"distortion_coefficients: {k['distortion_coeffs']}\n", newline="\n")
            t, v = _table(f"{src}.imu.txt")
            (dst / "imu0").mkdir(exist_ok=True)
            (dst / "imu0" / "data.csv").write_text(
                "#timestamp [ns],w_x,w_y,w_z,a_x,a_y,a_z\n" + "".join(f"{s},{','.join(str(float(x)) for x in r[:6])}\n" for s, r in zip(t, v)), newline="\n")
            noise = "".join(f"{k}: {c['noise'][k]}\n" for k in (
                "gyroscope_noise_density", "gyroscope_random_walk", "accelerometer_noise_density", "accelerometer_random_walk"))
            (dst / "imu0" / "sensor.yaml").write_text(f"sensor_type: imu\n{_yaml_transform(np.eye(4))}rate_hz: 200\n{noise}", newline="\n")
            t, v = _table(f"{src}.gt.txt")
            p, q = imu_poses(v[:, :3], v[:, 3:7], lidar)
            (dst / "state_groundtruth_estimate0").mkdir(exist_ok=True)
            (dst / "state_groundtruth_estimate0" / "data.csv").write_text(
                "#timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z\n"
                + "".join(f"{s},{a[0]:.6f},{a[1]:.6f},{a[2]:.6f},{b[3]:.9f},{b[0]:.9f},{b[1]:.9f},{b[2]:.9f}\n" for s, a, b in zip(t, p, q)), newline="\n")
            print(run, len(stamps), "images per camera", flush=True)


def _halve(job):
    import cv2

    cv2.setNumThreads(1)
    for src, dst in job:
        image = cv2.imread(src, cv2.IMREAD_GRAYSCALE)
        cv2.imwrite(dst, cv2.resize(image, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA), [cv2.IMWRITE_PNG_COMPRESSION, 1])


def basalt_calibration(mav, scale):
    """BASALT's calibration file for these cameras, with 10 times the IMU noise, as ours."""
    cams, lenses, size = [], [], []
    for cam in ("cam0", "cam1"):
        s = yaml.safe_load((mav / cam / "sensor.yaml").read_text())
        T = np.array(s["T_BS"]["data"]).reshape(4, 4)
        q = Rotation.from_matrix(T[:3, :3]).as_quat()
        cams.append(dict(zip(("px", "py", "pz", "qx", "qy", "qz", "qw"), map(float, [*T[:3, 3], *q]))))
        fx, fy, cx, cy = s["intrinsics"]
        k = dict(zip(("k1", "k2", "p1", "p2"), map(float, s["distortion_coefficients"])))
        lenses.append({"camera_type": "pinhole-radtan8", "intrinsics": {
            "fx": fx * scale, "fy": fy * scale, "cx": (cx + 0.5) * scale - 0.5, "cy": (cy + 0.5) * scale - 0.5,
            **k, "k3": 0.0, "k4": 0.0, "k5": 0.0, "k6": 0.0, "rpmax": 0.0}})
        size.append([round(x * scale) for x in s["resolution"]])
    imu = yaml.safe_load((mav / "imu0" / "sensor.yaml").read_text())
    return {"value0": {
        "T_imu_cam": cams, "intrinsics": lenses, "resolution": size, "calib_accel_bias": [0.0] * 9, "calib_gyro_bias": [0.0] * 12,
        "imu_update_rate": 200.0, "accel_noise_std": [10 * imu["accelerometer_noise_density"]] * 3,
        "gyro_noise_std": [10 * imu["gyroscope_noise_density"]] * 3, "accel_bias_std": [0.001] * 3, "gyro_bias_std": [0.0001] * 3,
        "cam_time_offset_ns": 0, "vignette": []}}


def half(euroc, out, jobs):
    todo = []
    for run in sorted(Path(euroc).iterdir()):
        for cam in ("cam0", "cam1"):
            src, dst = run / "mav0" / cam, Path(out) / run.name / "mav0" / cam
            (dst / "data").mkdir(parents=True, exist_ok=True)
            (dst / "data.csv").write_bytes((src / "data.csv").read_bytes())
            todo += [(str(p), str(dst / "data" / p.name)) for p in (src / "data").iterdir()]
        (Path(out) / run.name / "mav0" / "imu0").mkdir(exist_ok=True)
        (Path(out) / run.name / "mav0" / "imu0" / "data.csv").write_bytes((run / "mav0" / "imu0" / "data.csv").read_bytes())
    with ProcessPoolExecutor(jobs) as ex:
        list(ex.map(_halve, [todo[i : i + 100] for i in range(0, len(todo), 100)]))
    for name, scale in (("full", 1.0), ("half", 0.5)):
        (Path(out).parent / f"basalt_{name}.json").write_text(json.dumps(basalt_calibration(run / "mav0", scale)))


# ---- Scores ---------------------------------------------------------------------------------------


def clock_offset(t, q, ti, gyro, limit=0.3, step=0.005):
    """Seconds to add to the truth's stamps so that it turns when the gyro does."""
    dt = np.diff(t)
    R = Rotation.from_quat(q)
    truth = (R[:-1].inv() * R[1:]).as_rotvec() / dt[:, None]
    turned = np.vstack([np.zeros(3), np.cumsum((gyro[1:] + gyro[:-1]) / 2 * np.diff(ti)[:, None], 0)])
    inside = (t[:-1] - limit >= ti[0]) & (t[1:] + limit <= ti[-1])
    offsets = np.arange(-round(limit / step), round(limit / step) + 1) * step
    errors = []
    for o in offsets:
        a = np.column_stack([np.interp(t + o, ti, turned[:, k]) for k in range(3)])
        errors.append(np.median(np.linalg.norm(np.diff(a, axis=0) / dt[:, None] - truth, axis=1)[inside]))
    return float(offsets[int(np.argmin(errors))])


def steady(t, p):
    """Which poses of the truth to use: not those where it jumps."""
    v = np.diff(p, axis=0) / np.diff(t)[:, None]
    a = np.linalg.norm(np.diff(v, axis=0), axis=1) / np.diff(t)[1:]
    ok = np.ones(len(t), bool)
    for i in np.flatnonzero(a > JUMP_MPS2):
        ok[i : i + 3] = False
    return ok


def truth(dataset):
    """(stamps on the IMU's clock, positions, attitudes, which to use, clock offset)"""
    t, p, q = poses(dataset / "mav0" / "state_groundtruth_estimate0" / "data.csv", ours=True)
    imu = np.loadtxt(dataset / "mav0" / "imu0" / "data.csv", delimiter=",")
    o = clock_offset(t, q, imu[:, 0] * 1e-9, imu[:, 1:4])
    return t + o, p, q, steady(t, p), o


def score(estimate, gt):
    t, p, q, ok, _ = gt
    te, pe, qe = poses(estimate, ours=True)
    seen = (t >= te[0]) & (t <= te[-1])
    use = seen & ok
    x = np.column_stack([np.interp(t[use], te, pe[:, k]) for k in range(3)])
    A, b = align(x, p[use])
    y = x @ A.T + b
    e = np.linalg.norm(y - p[use], axis=1)
    c = y - y.mean(0)
    out = {"coverage": float(seen.mean()), "ate_m": float(np.sqrt(np.mean(e**2))), "median_m": float(np.median(e)), "max_m": float(e.max()),
            "true_size": float((c * (p[use] - p[use].mean(0))).sum() / (c**2).sum())}
    t, p, R, ok = t[seen], p[seen], Rotation.from_quat(q[seen]), ok[seen]
    x = np.column_stack([np.interp(t, te, pe[:, k]) for k in range(3)])
    for s in START_S:
        n = max(3, int(np.searchsorted(t, t[0] + s)))
        A, b = align(x[:n], p[:n])
        out[f"ate_start_{s}s_m"] = float(np.sqrt(np.mean(np.sum((x @ A.T + b - p) ** 2, axis=1))))
    E = Slerp(te, Rotation.from_quat(qe))(t)
    for s in RPE_S:
        n = max(1, round(s / float(np.median(np.diff(t)))))
        moved = E[:-n].inv().apply(x[n:] - x[:-n]) - R[:-n].inv().apply(p[n:] - p[:-n])
        out[f"rpe_{s:g}s_m"] = float(np.sqrt(np.mean(np.sum(moved**2, axis=1)[ok[:-n] & ok[n:]])))
    return out


def score_all(euroc, out, also):
    systems = {**{s: Path(out) / _folder(s) for s in OURS}, **also}
    rows = []
    for run in RUNS:
        gt = truth(Path(euroc) / run)
        path = float(np.linalg.norm(np.diff(gt[1][gt[3]], axis=0), axis=1).sum())
        for system, folder in systems.items():
            f = next((f for f in (folder / run / "estimate.csv", folder / run / "trajectory.csv") if f.exists()), None)
            if f:
                rows.append({"run": run, "system": system, "seconds": float(gt[0][-1] - gt[0][0]), "path_m": path, "truth_offset_s": round(gt[4], 3),
                             "truth_dropped": int((~gt[3]).sum()), **score(f, gt)})
    return rows


def _folder(system):
    return system.replace("Ours (VIO), ", "").replace("Ours ", "").strip("()").replace(",", "").replace(" ", "_").lower()


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m pvbench.vector", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("command", choices=["convert", "run", "half", "score"])
    p.add_argument("folders", nargs=2, metavar="DIR")
    p.add_argument("--runs", nargs="+", default=RUNS)
    p.add_argument("--replay")
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--csv")
    p.add_argument("--also", action="append", default=[], metavar="NAME=DIR")
    a = p.parse_args(argv)
    src, out = map(Path, a.folders)
    if a.command == "convert":
        convert(src, out, a.runs, a.jobs)
    elif a.command == "half":
        half(src, out, a.jobs)
    elif a.command == "run":
        exe = a.replay or modes.find_vio_replay()
        with ThreadPoolExecutor(a.jobs) as ex:
            list(ex.map(lambda t: replay(exe, src / t[0], out / _folder(t[1]) / t[0], OURS[t[1]]), [(r, s) for r in a.runs for s in OURS]))
    else:
        rows = score_all(src, out, {k: Path(v) for k, v in (x.split("=", 1) for x in a.also)})
        for system in dict.fromkeys(r["system"] for r in rows):
            e = [r["ate_m"] for r in rows if r["system"] == system]
            print(f"{system:52}", *(f"{x:6.2f}" for x in e), f"| median {np.median(e):.2f} m")
        if a.csv:
            write_rows(a.csv, rows)


if __name__ == "__main__":
    main()
