"""The rendered library (devTools/sim, 130 stereo simulations) as a benchmark.

    python -m pvbench.simlib run LIBRARY --replay vioReplay.exe --out results/simlib [--jobs 6]
    python -m pvbench.simlib score LIBRARY --out results/simlib

For each simulation:

1. every 6-axis FRC IMU is simulated on its exact motion (frcsim.imudevices);
2. PhotonVision's detector runs on every raw frame of both cameras;
3. the pair is stereo-rectified into plain pinhole images, once, the same input for every visual
   system (the library's lenses and unequal camera pairs aren't supported by most of them);
4. our VIO runs on every IMU, our VO and tag modes once, and the tag odometry baselines on every
   IMU (pvbench.tagfusion).

A simulation whose ground truth teleports is run and scored up to the teleport. Replayed match
windows that begin or end while the robot is moving start it or stop it dead, half a second from the
clip's ends; those half seconds are left out too, so such a run starts with the robot moving.

Every system in the field frame is told the same start: the true position, and a heading that is off
by START_HEADING_DEG, as a robot's code tells it at the start of a match. They are scored from VIO's
first pose on the field (`first_fix`).

The library's sensors are better than a robot's, so three things are made as wrong as on a real
one, without touching the images: the camera calibration the estimators are given (`calibration`),
the heading the match starts with (START_HEADING_DEG), and the wheels (`wheel_odometry`).

The rectified images are deleted afterward (about 1 GB per simulation).
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import time
import zlib
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np

from . import tagfusion
from . import traj as T
from .dataset import Dataset, _csv  # also puts devTools/sim on the path
from .modes import _chassis_to_body

NOISE_SCALE = 10
# Our two corrections, on by default on a robot and off in vioReplay: Refine Stereo Calibration, which
# learns the error between the cameras while driving, and Accelerometer Noise.
SHIPPED = ["--vo", "disparity_autocal=1", "--fusion", "accel_inflation=10"]
# Calibration error. PAIR_ERROR_PX is how far the pair is off sideways together, which is what
# makes every distance too long or too short: mean and 1 sigma of its size, either way. Expected on
# a robot. The rest is 1 sigma per value, assumed. With no error, VO beats VIO on these runs, which
# it does on no real benchmark.
PAIR_ERROR_PX = (0.5, 0.25)
FOCAL_ERROR = 0.0005  # fraction
CENTER_ERROR_PX = 0.3
STEREO_ERROR_DEG = 0.03  # per axis, between the cameras
# 1 sigma of the start heading a team sets. Measured against tags in the logs: about 1 deg median,
# 2.5 deg 90th percentile (datasets/README.md, "Gyro yaw error in matches").
START_HEADING_DEG = 1.5
STOP_MPS = 0.1  # a replayed window that starts or ends faster than this is cut there


def simulations(library):
    return [d for d in sorted(Path(library).glob("*/v*")) if (d / "photonvision.json").exists()
            and "negative_control" not in d.parent.name]


def sim_name(d):
    return f"{Path(d).parent.name}/{Path(d).name}"


def _rng(src, what):
    return np.random.default_rng([zlib.crc32(sim_name(src).encode()), zlib.crc32(what.encode())])


def start_heading_error(src):
    """rad, the same for every system on a run."""
    return float(np.radians(START_HEADING_DEG) * _rng(src, "start heading").normal())


def told_start(src):
    """vioReplay's arguments for the start that the tag baselines are given."""
    return ["--placed-start", f"0,{np.degrees(start_heading_error(src)):.6f}"]


def pair_error(true, cams):
    """px at the first camera's focal length by which the pair CAMS puts the disparity of a far point
    ahead too large; TRUE is the pair without its error."""
    T0 = true[0][1]
    ahead = (T0 @ [0, 0, 1e6, 1])[:3]
    x = []
    for (m, T_BS), (c, T_BC) in zip(true, cams):
        uv = c.undistort_pixels(m.project(T_BS, ahead[None])[0])[0]
        ray = T0[:3, :3].T @ T_BC[:3, :3] @ [(uv[0] - c.cx) / c.fx, (uv[1] - c.cy) / c.fy, 1]
        x.append(ray[0] / ray[2])
    return float(true[0][0].fx * (x[0] - x[1]))


def calibration(src):
    """[(camera model, T_BS)] of both cameras as a real calibration would give them."""
    from frcsim.validate import read_sensor_yaml
    from scipy.spatial.transform import Rotation

    rng = _rng(src, "calibration")
    true, out = [], []
    for c in (0, 1):
        m, T_BS = read_sensor_yaml(Path(src) / "mav0" / f"cam{c}" / "sensor.yaml")
        true.append((m, T_BS))
        f = 1 + FOCAL_ERROR * rng.normal()
        dx, dy = CENTER_ERROR_PX * rng.normal(size=2)
        m = replace(m, fx=m.fx * f, fy=m.fy * f, cx=m.cx + dx, cy=m.cy + dy)
        if c == 1:
            T_BS = T_BS.copy()
            T_BS[:3, :3] = T_BS[:3, :3] @ Rotation.from_rotvec(np.radians(STEREO_ERROR_DEG) * rng.normal(size=3)).as_matrix()
        out.append((m, T_BS))
    # Turn the second camera sideways until the pair is off by as much as was drawn for it.
    want = rng.choice((-1, 1)) * abs(rng.normal(*PAIR_ERROR_PX))
    m, T_BS = out[1]
    turn = Rotation.from_euler("y", (want - pair_error(true, out)) / -true[0][0].fx).as_matrix()
    T_BS[:3, :3] = T_BS[:3, :3] @ turn
    return out


@lru_cache(maxsize=4)
def _motion(src):
    from frcsim import imudevices

    return imudevices.rebuild(src)


def wheel_odometry(src):
    """The run's odometry0 rows with slip as measured in match logs (vioconv.wheelslip)."""
    from frcsim import odometry

    sim = _motion(str(src))
    slip = odometry.SLIP["bumps" if sim.cfg["field"].get("year") == 2026 else "flat"]
    s = odometry.synthesize(sim.trajectory, 50.0, sim.t0, sim.t1, _rng(src, "wheels"), slip)
    return np.column_stack([np.round(s.t * 1e9), s.pose, s.vel])


def _driven(src):
    """(start, end) s between the instants where a replayed match window sets the robot moving or
    stops it dead; infinite where it does neither."""
    from frcsim import imudevices

    if not (Path(src) / "sim" / "scenario.yaml").exists():
        return -np.inf, np.inf
    sim = _motion(str(src))
    jumps = next(d for d in sim.trajectory.disturbances if isinstance(d, imudevices.SpeedJumps)).jumps
    jumps = [t for t, dv in jumps if np.linalg.norm(dv) > STOP_MPS]
    early, late = [t for t in jumps if t < sim.t0 + 1.0], [t for t in jumps if t > sim.t1 - 1.0]
    pad = imudevices.SpeedJumps.JUMP_S
    return max(early) + pad if early else -np.inf, min(late) - pad if late else np.inf


def continuous_window(src, max_step=0.03):
    """(start, end) s of the run, cut where its ground truth first teleports and where a replayed
    match window starts or stops the robot in an instant."""
    g = _csv(Path(src) / "mav0" / "state_groundtruth_estimate0" / "data.csv")
    t = g[:, 0] * 1e-9
    step = np.diff(g[:, 1:4], axis=0) - (g[1:, 8:11] + g[:-1, 8:11]) / 2 * np.diff(t)[:, None]
    k = np.flatnonzero(np.linalg.norm(step, axis=1) > max_step)
    end = t[k[0]] if len(k) else t[-1]
    first, last = _driven(src)
    return t[np.searchsorted(t, first)], min(end, t[np.searchsorted(t, last) - 1])


def _clip_csv(src, dst, lo, hi):
    """Copy the rows of a timestamped CSV inside [lo, hi] s."""
    keep = [ln for ln in Path(src).read_text().splitlines()
            if ln and (ln[0] == "#" or lo - 1e-6 <= int(ln.split(",")[0]) * 1e-9 <= hi + 1e-6)]
    Path(dst).parent.mkdir(parents=True, exist_ok=True)
    Path(dst).write_text("\n".join(keep) + "\n")


def rectify_pair(m0, T0, m1, T1, max_width=1280):
    """One pinhole camera for both images: (K, size, maps per camera, body poses per camera).
    The view is what both cameras see, at the coarser one's focal length."""
    T10 = np.linalg.inv(T1) @ T0
    size = (m0.width, m0.height)
    R0, R1, *_ = cv2.stereoRectify(m0.K, m0.distortion, m1.K, m1.distortion, size, T10[:3, :3], T10[:3, 3:4],
                                   flags=cv2.CALIB_ZERO_DISPARITY, alpha=-1)
    lo, hi = np.full(2, -np.inf), np.full(2, np.inf)
    for m, R in ((m0, R0), (m1, R1)):
        w, h = m.width - 1.0, m.height - 1.0
        u, v = np.linspace(0, w, 200), np.linspace(0, h, 200)
        edge = lambda px: cv2.undistortPoints(np.asarray(px, float).reshape(-1, 1, 2), m.K, m.distortion,
                                              R=R).reshape(-1, 2)
        z, y = np.zeros(200), np.full(200, 1.0)
        left, right = edge(np.c_[z, v]), edge(np.c_[y * w, v])
        top, bottom = edge(np.c_[u, z]), edge(np.c_[u, y * h])
        lo = np.maximum(lo, [left[:, 0].max(), top[:, 1].max()])
        hi = np.minimum(hi, [right[:, 0].min(), bottom[:, 1].min()])
    f = min(m0.K[0, 0], m1.K[0, 0], max_width / (hi[0] - lo[0]))
    w, h = (int((hi[i] - lo[i]) * f) // 4 * 4 for i in (0, 1))
    K = np.array([[f, 0, -lo[0] * f], [0, f, -lo[1] * f], [0, 0, 1.0]])
    maps, poses = [], []
    for m, R, TB in ((m0, R0, T0), (m1, R1, T1)):
        maps.append(cv2.initUndistortRectifyMap(m.K, m.distortion, R, K, (w, h), cv2.CV_16SC2))
        X = np.eye(4)
        X[:3, :3] = R.T
        poses.append(TB @ X)
    return K, (w, h), maps, poses


def _camera_yaml(K, size, T_BS, rate):
    return ("sensor_type: camera\ncomment: rectified\nT_BS:\n  cols: 4\n  rows: 4\n  data: ["
            + ", ".join(f"{x:.12g}" for x in T_BS.ravel()) + f"]\nrate_hz: {rate:g}\nresolution: [{size[0]}, {size[1]}]\n"
            f"camera_model: pinhole\nintrinsics: [{K[0, 0]:.9f}, {K[1, 1]:.9f}, {K[0, 2]:.9f}, {K[1, 2]:.9f}]\n"
            "distortion_model: radial-tangential\ndistortion_coefficients: [0, 0, 0, 0]\n")


def prepare(src, dst, detections=None, fps=None):
    """Rectified dataset at DST; with DETECTIONS (a path), also PhotonVision's tags on raw frames.
    With FPS, only the frames that a camera started with the run at that rate would have taken."""
    from frcsim import videostore

    src, dst = Path(src), Path(dst)
    (m0, T0), (m1, T1) = calibration(src)
    K, size, maps, poses = rectify_pair(m0, T0, m1, T1)
    lo, hi = continuous_window(src)
    t0 = _motion(str(src)).t0 if fps else 0
    wanted = lambda ns: lo - 1e-6 <= ns * 1e-9 <= hi + 1e-6 and (
        not fps or abs((k := (ns * 1e-9 - t0) * fps) - round(k)) < 1e-3)
    found = []
    det = None
    if detections:
        from .tagdet import PhotonVisionDetector

        det = PhotonVisionDetector(json.loads((src / "photonvision.json").read_text()).get("tag_family") or "tag36h11")
    for c in (0, 1):
        cam, out = src / "mav0" / f"cam{c}", dst / "mav0" / f"cam{c}"
        (out / "data").mkdir(parents=True, exist_ok=True)
        rows = [ln.split(",") for ln in (cam / "data.csv").read_text().splitlines() if ln and ln[0] != "#"]
        cap = cv2.VideoCapture(str(videostore.video_path(cam)))
        for r in rows:
            ok, img = cap.read()
            if not ok:
                raise RuntimeError(f"{cam}: the video is shorter than data.csv")
            if not wanted(int(r[0])):
                continue
            g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
            cv2.imwrite(str(out / "data" / r[1].strip()), cv2.remap(g, *maps[c], cv2.INTER_LINEAR),
                        [cv2.IMWRITE_PNG_COMPRESSION, 1])
            if det:
                found.extend((int(r[0]), c, i, *px.ravel()) for i, px in det.detect(g))
        cap.release()
        rows = [r for r in rows if wanted(int(r[0]))]
        (out / "data.csv").write_text("\n".join(["#timestamp [ns],filename", *(",".join(r) for r in rows)]) + "\n")
        rate = 1e9 * (len(rows) - 1) / (int(rows[-1][0]) - int(rows[0][0]))
        (out / "sensor.yaml").write_text(_camera_yaml(K, size, poses[c], rate))
    for f in ("field.json", "photonvision.json"):
        if (src / f).exists():
            shutil.copy(src / f, dst / f)
    g = "state_groundtruth_estimate0"
    shutil.copytree(src / "mav0" / g, dst / "mav0" / g, dirs_exist_ok=True)
    _clip_csv(src / "mav0" / g / "data.csv", dst / "mav0" / g / "data.csv", lo, hi)
    if detections:
        Path(detections).parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(detections, d=np.array(found, float).reshape(-1, 11), window=(lo, hi))
    return size


def detections_current(path, src):
    """Whether the cached detections at PATH cover SRC's present window."""
    if not Path(path).exists():
        return False
    with np.load(path) as z:
        return "window" in z.files and np.allclose(z["window"], continuous_window(src), atol=1e-6)


def _junction(target, link):
    if os.name == "nt":
        import _winapi

        _winapi.CreateJunction(str(target), str(link))
    else:
        os.symlink(target, link)


def with_imu(prepared, imu_dir, dst, window):
    """A dataset at DST that shares PREPARED's images and reads IMU_DIR."""
    prepared, dst = Path(prepared).resolve(), Path(dst)
    (dst / "mav0").mkdir(parents=True, exist_ok=True)
    for c in ("cam0", "cam1", "state_groundtruth_estimate0"):
        _junction(prepared / "mav0" / c, dst / "mav0" / c)
    shutil.copytree(imu_dir, dst / "mav0" / "imu0")
    _clip_csv(Path(imu_dir) / "data.csv", dst / "mav0" / "imu0" / "data.csv", window[0] - 0.02, window[1] + 0.02)
    for f in ("field.json", "photonvision.json"):
        if (prepared / f).exists():
            shutil.copy(prepared / f, dst / f)
    return dst


def replay(exe, dataset, out, args, threads=2):
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    p = subprocess.run([str(exe), str(dataset), "--out", str(out), "--threads", str(threads), *args],
                       capture_output=True, text=True)
    out.with_suffix(".log").write_text(p.stdout + p.stderr, encoding="utf-8")
    return p.returncode


def tag_measurements(src, detections):
    """{camera frame poses}: [(t s, T_WB, covariance in the body frame, tags, distance)] by time."""
    from frcsim.validate import read_field

    src = Path(src)
    if not (src / "field.json").exists():
        return []
    size = float(json.loads((src / "photonvision.json").read_text()).get("tag_size_m") or 0.1651)
    world = {t.id: t.corners_world(size) for t in read_field(src / "field.json")}
    d = np.load(detections)["d"]
    out = []
    cams = calibration(src)
    for c in (0, 1):
        m, T_BS = cams[c]
        X = np.linalg.inv(T_BS)
        # camera-frame pose error -> body frame
        R = T_BS[:3, :3]
        Ad = np.block([[R, np.zeros((3, 3))], [tagfusion._skew(T_BS[:3, 3]) @ R, R]])
        e = d[d[:, 1] == c]
        for ts in np.unique(e[:, 0]):
            got = tagfusion.tag_pose([(int(r[2]), r[3:].reshape(4, 2)) for r in e[e[:, 0] == ts]], world, size,
                                     m.K, m.distortion)
            if got:
                T_WC, C, n, dist = got
                out.append((ts * 1e-9, T_WC @ X, Ad @ C @ Ad.T, n, dist))
    out.sort(key=lambda r: r[0])
    return out


def _turn(yaw):
    return np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1.0]])


def tag_baselines(src, imus, detections, out, log):
    ds = Dataset.load(src)
    out = Path(out)
    meas = tag_measurements(src, detections)
    T_BC = ds.T_body_chassis()
    lo, hi = continuous_window(src)
    t0 = max(lo, min(f[0] for f in ds.frames.values()) * 1e-9)
    meas = [m for m in meas if t0 - 1e-6 <= m[0] <= hi]
    g0 = ds.gt.interp([t0])
    T0 = np.eye(4)
    err = start_heading_error(src)
    T0[:3, :3], T0[:3, 3] = _turn(err) @ g0.R[0], g0.p[0]
    planar = lambda X: (X[0, 3], X[1, 3], tagfusion._yaw(X[:3, :3]))
    od = wheel_odometry(src)
    od = od[(od[:, 0] * 1e-9 >= t0 - 0.02) & (od[:, 0] * 1e-9 <= hi + 0.02)]
    wm = [(t, planar(X @ T_BC), n, d) for t, X, _, n, d in meas]
    drive = "tank" if "tank" in Path(src).parent.name else "swerve"
    std = (0.02, 0.02, 0.01) if drive == "tank" else (0.1, 0.1, 0.1)  # WPILib's defaults
    for imu in sorted(Path(imus).iterdir()):
        if (imu / "heading.csv").exists():
            h = _csv(imu / "heading.csv")
            for name, ms in (("wheels_tags", wm), ("wheels", [])):
                t, x = tagfusion.fuse_wheels(od, h, ms, planar(T0 @ T_BC), std)
                p = out / name
                p.mkdir(parents=True, exist_ok=True)
                write_tum(_chassis_to_body(ds, t, x[:, 0], x[:, 1], x[:, 2]), p / f"{imu.name}.txt")
        if (imu / "data.csv").exists():
            y = dict(re.findall(r"^(\w+): ([\d.e+-]+)$", (imu / "sensor.yaml").read_text(), re.M))
            noise = [float(y[k]) for k in ("gyroscope_noise_density", "gyroscope_random_walk",
                                           "accelerometer_noise_density", "accelerometer_random_walk")]
            est, used = tagfusion.fuse_imu(_csv(imu / "data.csv"), noise, [(t, X, C) for t, X, C, *_ in meas], T0, t0)
            p = out / "imu_tags"
            p.mkdir(parents=True, exist_ok=True)
            write_tum(est, p / f"{imu.name}.txt")
    log["tag_poses"] = len(meas)


class TagWheels:
    """Wheels + gyro + tags on one simulation, with a choice of when the gyro's yaw is trusted:

    free       never: every pose as PnP gives it (what `wheels_tags` runs)
    always     on every frame; the tags move x and y only
    corrected  as always, with the gyro turned when tags consistently disagree (tagfusion.YawTrust)
    fallback   as corrected, but only on frames whose tags measure yaw worse than 1 deg
    """

    def __init__(self, src, detections):
        from frcsim.validate import read_field

        src = Path(src)
        self.ds = ds = Dataset.load(src)
        self.lo, self.hi = continuous_window(src)
        size = float(json.loads((src / "photonvision.json").read_text()).get("tag_size_m") or 0.1651)
        self.world = {t.id: t.corners_world(size) for t in read_field(src / "field.json")}
        self.cams = calibration(src)
        self.T_BC = ds.T_body_chassis()
        g0 = ds.gt.interp([self.lo])
        T0 = np.eye(4)
        T0[:3, :3], T0[:3, 3] = g0.R[0], g0.p[0]
        self.start = self.planar(T0 @ self.T_BC)
        od = wheel_odometry(src)
        self.od = od[(od[:, 0] * 1e-9 >= self.lo - 0.02) & (od[:, 0] * 1e-9 <= self.hi + 0.02)]
        self.std = (0.02, 0.02, 0.01) if "tank" in src.parent.name else (0.1, 0.1, 0.1)  # WPILib's defaults
        d = np.load(detections)["d"]
        d = d[(d[:, 0] * 1e-9 >= self.lo - 1e-6) & (d[:, 0] * 1e-9 <= self.hi)]
        self.frames = {}
        for row in d:
            self.frames.setdefault((row[0], int(row[1])), []).append((int(row[2]), row[3:].reshape(4, 2)))
        self.free = {}  # (chassis pose, yaw standard deviation, tags, distance) or None
        for k, v in self.frames.items():
            m, T_BS = self.cams[k[1]]
            f = tagfusion.tag_pose(v, self.world, size, m.K, m.distortion)
            if f:
                R = T_BS[:3, :3]
                sigma = float(np.sqrt((R @ f[1][:3, :3] @ R.T)[2, 2]))
                f = (self.planar(f[0] @ np.linalg.inv(T_BS) @ self.T_BC), sigma, f[2], f[3])
            self.free[k] = f

    @staticmethod
    def planar(X):
        return X[0, 3], X[1, 3], tagfusion._yaw(X[:3, :3])

    def run(self, heading, rule, start_deg=0.0, drift_dps=0.0, scale=0.0, wheels=True):
        """(t, chassis poses) with HEADING rows (t_ns, yaw), zeroed on the true start heading plus
        START_DEG, and with extra drift and scale error. Without WHEELS the position is the latest
        tag fix, held until the next; the yaw still follows the gyro in between."""
        ht = heading[:, 0] * 1e-9
        gyro = np.unwrap(heading[:, 1])
        turned = gyro - np.interp(self.lo, ht, gyro)
        gyro = turned * (1 + scale) + self.start[2] + np.radians(start_deg + drift_dps * (ht - self.lo))
        trust = tagfusion.YawTrust(correct=rule in ("corrected", "fallback"))
        good = np.radians(trust.MAX_SIGMA_DEG)
        ms, steps = [], [(-np.inf, 0.0)]
        for key in sorted(self.frames):
            t, f = key[0] * 1e-9, self.free[key]
            if rule == "free":
                if f:
                    ms.append((t, f[0], f[2], f[3]))
                continue
            g = float(np.interp(t, ht, gyro))
            if f:
                trust.observe(t, f[0][2], g, f[1])
                steps.append((t, trust.offset))
                if rule == "fallback" and f[1] < good:
                    ms.append((t, f[0], f[2], f[3]))
                    continue
            y = g + trust.offset
            m, T_BS = self.cams[key[1]]
            R_WB = _turn(y) @ self.T_BC[:3, :3].T
            got = tagfusion.tag_position(self.frames[key], self.world, m.K, m.distortion, R_WB @ T_BS[:3, :3])
            if got:
                X = np.eye(4)
                X[:3, :3], X[:3, 3] = R_WB, got[0] - R_WB @ T_BS[:3, 3]
                cx, cy, _ = self.planar(X @ self.T_BC)
                ms.append((t, (cx, cy, None), 2, got[3]))  # the example's multi-tag deviations
        ts, off = np.array(steps).T
        H = np.column_stack([heading[:, 0], gyro + off[np.searchsorted(ts, ht, side="right") - 1]])
        start = (*self.start[:2], self.start[2] + np.radians(start_deg))
        if wheels:
            return tagfusion.fuse_wheels(self.od, H, ms, start, self.std)
        still = self.od.copy()
        still[:, 4:7] = 0
        # nothing else knows the position, so its deviation is large and each fix is taken nearly whole
        return tagfusion.fuse_wheels(still, H, ms, start, (100.0, 100.0, self.std[2]))


def gyro_fallback_baseline(src, imus, detections, out):
    if not (Path(src) / "field.json").exists():
        return
    w = TagWheels(src, detections)
    err = np.degrees(start_heading_error(src))
    for name, wheels in (("wheels_tags_yaw", True), ("gyro_tags", False)):
        p = Path(out) / name
        p.mkdir(parents=True, exist_ok=True)
        for imu in sorted(Path(imus).iterdir()):
            if (imu / "heading.csv").exists():
                t, x = w.run(_csv(imu / "heading.csv"), "fallback", err, wheels=wheels)
                write_tum(_chassis_to_body(w.ds, t, x[:, 0], x[:, 1], x[:, 2]), p / f"{imu.name}.txt")


def write_tum(tr, path):
    with open(path, "w", newline="\n") as f:
        for t, p, q in zip(tr.t, tr.p, tr.q):
            f.write(f"{t:.9f} " + " ".join(f"{x:.6f}" for x in (*p, *q[1:], q[0])) + "\n")


def read_tum(path):
    rows = [ln.split() for ln in Path(path).read_text().splitlines() if ln.strip() and ln[0] != "#"]
    a = np.array(rows, float).reshape(-1, 8)
    a = a[np.all(np.isfinite(a), axis=1)]
    _, i = np.unique(a[:, 0], return_index=True)
    a = a[i]
    return T.Trajectory(a[:, 0], a[:, 1:4], a[:, [7, 4, 5, 6]])


def simulate_imus(src, dst):
    """All devices at DST/<device>, and which one the library drew."""
    from frcsim import imudevices as I

    sim = I.rebuild(src)
    seed = int(sim.cfg["seed"])
    for d in (*I.RAW_DEVICES, *I.HEADING_DEVICES, "ideal"):
        if not (Path(dst) / d / "sensor.yaml").exists():
            I.write(sim, d, Path(dst) / d, seed)
    drawn = json.loads((Path(src) / "photonvision.json").read_text())["imu_model"]
    return I.LIBRARY_NAMES.get(drawn, drawn)


def run_one(src, out, tmp, exe, steps):
    name = sim_name(src)
    base = Path(out)
    est = base / "est" / name
    done = est / "done.json"
    log = json.loads(done.read_text()) if done.exists() else {}
    if log.get("pair_error_px") != list(PAIR_ERROR_PX):  # run with another calibration error
        log = {"pair_error_px": list(PAIR_ERROR_PX)}
    todo = [s for s in steps if s not in log.get("steps", [])]
    if not todo:
        return name, "already done"
    t = time.time()
    work = Path(tmp) / name.replace("/", "_")
    shutil.rmtree(work, ignore_errors=True)
    imus = base / "imu" / name
    log["drawn_imu"] = simulate_imus(src, imus)
    detections = base / "tags" / f"{name}.npz"
    try:
        current = detections_current(detections, src)
        if "ours" in todo or not current:
            log["size"] = prepare(src, work / "img", None if current else detections)
        if "tags" in todo:
            tag_baselines(src, imus, detections, est, log)
        if "yaw" in todo:
            gyro_fallback_baseline(src, imus, detections, est)
        if "ours" in todo:
            raw = [d.name for d in sorted(imus.iterdir()) if (d / "data.csv").exists() and d.name != "ideal"]
            vio = ["--mode", "vio", "--imu-noise-scale", str(NOISE_SCALE)]
            for d in raw:
                ds = with_imu(work / "img", imus / d, work / d, continuous_window(src))
                replay(exe, ds, est / "vio" / f"{d}.txt", [*vio, "--no-gt-start"])
                if d == log["drawn_imu"]:
                    replay(exe, ds, est / "vio_no_map" / f"{d}.txt", [*vio, "--no-gt-start", "--no-map-reuse"])
                    replay(exe, ds, est / "vio_shipped" / f"{d}.txt", [*vio, "--no-gt-start", *SHIPPED])
                    if (ds / "field.json").exists():
                        tags = [*vio, "--no-gt-start", "--tags", *told_start(src)]
                        trace = est / "vio_tags" / f"{d}.trace.csv"  # for pvbench.tagtrust
                        replay(exe, ds, est / "vio_tags" / f"{d}.txt", [*tags, "--tag-trace", str(trace)])
                        replay(exe, ds, est / "vio_tags_shipped" / f"{d}.txt", [*tags, *SHIPPED])
                        replay(exe, ds, est / "vio_tags_drop" / f"{d}.txt", [*tags, "--tag-gyro-yaw", "0"])
            replay(exe, work / raw[0], est / "vo" / "none.txt", ["--mode", "vo", "--no-gt-start"])
        log["steps"] = sorted({*log.get("steps", []), *todo})
        est.mkdir(parents=True, exist_ok=True)
        done.write_text(json.dumps(log))
    finally:
        for d in work.glob("*/mav0/*"):  # unlink junctions before deleting, never through them
            if d.is_junction():
                os.rmdir(d)
        shutil.rmtree(work, ignore_errors=True)
    return name, f"{time.time() - t:.0f} s"


def anchor(est, gt):
    """The estimate placed at the true pose at its first time."""
    e, g = T.associate(est, gt)
    if len(e.t) == 0:
        return e, g
    R = g.R[0] @ e.R[0].T
    from scipy.spatial.transform import Rotation

    p, Rn = T._apply(e, R, g.p[0] - R @ e.p[0])
    return T.Trajectory(e.t, p, Rotation.from_matrix(Rn).as_quat()[:, [3, 0, 1, 2]]), g


def score_file(path, gt, frames, field_frame, window):
    """Errors at camera frames inside WINDOW. FIELD_FRAME: the estimate is already in the field's frame."""
    try:
        est = read_tum(path)
    except (OSError, ValueError):
        est = T.Trajectory(np.zeros(0), np.zeros((0, 3)), np.zeros((0, 4)))
    return score_trajectory(est, gt, frames, field_frame, window)


def score_trajectory(est, gt, frames, field_frame, window):
    """score_file for a trajectory in memory."""
    k = (gt.t >= window[0] - 1e-6) & (gt.t <= window[1] + 1e-6)
    gt = T.Trajectory(gt.t[k], gt.p[k], gt.q[k])
    t = frames[(frames >= gt.t[0]) & (frames <= gt.t[-1])]
    if len(est.t) < 10:
        return {"coverage": 0.0}
    q = t[(t >= est.t[0] - 1e-6) & (t <= est.t[-1] + 1e-6)]
    j = np.clip(np.searchsorted(est.t, q), 1, len(est.t) - 1)
    q = q[est.t[j] - est.t[j - 1] < 0.25]
    cov = len(q) / max(len(t), 1)
    if len(q) < 10:
        return {"coverage": cov}
    e = est.interp(np.clip(q, est.t[0], est.t[-1]))
    e.t = q
    a = T.ate(e, gt)
    f, g = (e, gt.interp(q)) if field_frame else anchor(e, gt)
    dxy = np.linalg.norm((f.p - g.p)[:, :2], axis=1)
    dyaw = np.degrees(np.abs(np.angle(np.exp(1j * (T.yaw_of(f.R) - T.yaw_of(g.R))))))
    r = T.rpe(e, gt).get("1s", {})
    return {"coverage": cov, "ate_m": a["se3_aligned"]["trans_m"]["rmse"], "field_rmse_m": float(np.sqrt(np.mean(dxy**2))),
            "field_max_m": float(dxy.max()), "field_end_m": float(dxy[-1]), "yaw_rmse_deg": float(np.sqrt(np.mean(dyaw**2))),
            "rpe_1s_m": (r.get("trans_m") or {}).get("rmse"), "rpe_1s_deg": (r.get("rot_deg") or {}).get("rmse")}


FIELD_FRAME = ("gyro_tags", "wheels_tags", "wheels_tags_yaw", "wheels", "imu_tags", "vio_tags", "vio_tags_drop",
               "vio_tags_shipped")


def first_fix(est, drawn, window):
    """s of the first pose on the field of VIO + tags, which is told its start; the start of WINDOW
    where it wasn't run, the end where it never had one."""
    p = Path(est) / "vio_tags" / f"{drawn}.txt"
    if not p.exists():
        return window[0]
    try:
        t = read_tum(p).t
    except (OSError, ValueError, IndexError):
        return window[1]
    return max(window[0], float(t[0])) if len(t) else window[1]


def score_one(src, out):
    name = sim_name(src)
    est = Path(out) / "est" / name
    ds = Dataset.load(src)
    frames = ds.frames[0] * 1e-9
    drawn = json.loads((est / "done.json").read_text()).get("drawn_imu")
    win = continuous_window(src)
    k = (ds.gt.t >= win[0]) & (ds.gt.t <= win[1])
    length = T.Trajectory(ds.gt.t[k], ds.gt.p[k], ds.gt.q[k]).path_length()
    fix = first_fix(est, drawn, win)
    # Every system with a place on the field is scored from the same instant, VIO's first pose.
    placed = (fix, win[1]) if win[1] - fix > 1.0 else win
    rows = []
    for p in sorted(est.glob("*/*.txt")):
        field = p.parent.name in FIELD_FRAME
        s = score_file(p, ds.gt, frames, field, placed if field else win)
        ms = re.search(r"([\d.]+) ms/frame", p.with_suffix(".log").read_text()) if p.with_suffix(".log").exists() else None
        rows.append({"sim": name, "scenario": Path(src).parent.name, "system": p.parent.name, "imu": p.stem,
                     "drawn_imu": drawn, "path_m": round(length, 2), "duration_s": round(win[1] - win[0], 2),
                     "first_fix_s": round(fix - win[0], 3),
                     "cut": bool(win[1] - win[0] < ds.gt.t[-1] - ds.gt.t[0] - 0.1),
                     **s, "ms_per_frame": float(ms.group(1)) if ms else None})
    return rows


SYSTEMS = {
    "vio": "Ours (VIO), both corrections off",
    "vio_shipped": "Ours (VIO), default settings",
    "vio_no_map": "Ours (VIO), both corrections and place recognition off",
    "vio_tags": "Gyro + tags + VIO, both corrections off",
    "vio_tags_shipped": "Gyro + tags + VIO, default settings",
    "vio_tags_drop": "Gyro + tags + VIO, both corrections off, ambiguous lone tags dropped",
    "vo": "Ours (VO)",
    "gyro_tags": "Gyro + tags: PhotonVision, position held between fixes",
    "imu_tags": "Gyro + tags, accelerometer between fixes",
    "wheels_tags": "Tag odometry: PhotonVision + wheels + gyro",
    "wheels_tags_yaw": "Tag odometry: PhotonVision + wheels, gyro yaw where tags measure it poorly",
    "wheels": "Wheels + gyro, no camera",
    "orbslam3": "ORB-SLAM3 (stereo-inertial)",
    "openvins": "OpenVINS (stereo-inertial)",
    "openvins_gt": "OpenVINS, started at the true state",
    "basalt": "BASALT (stereo-inertial)",
}
LOST_COVERAGE, LOST_M = 0.5, 1.0


def lost(row):
    """No usable run: under half the frames have a pose, or the aligned error is over 1 m."""
    return float(row["coverage"]) < LOST_COVERAGE or row.get("ate_m") in (None, "") or float(row["ate_m"]) > LOST_M


def tables(rows):
    """(per simulation with the IMU it was drawn with, per device over every simulation)."""
    out, dev = [], []
    for r in rows:
        if r["system"] not in SYSTEMS or r["imu"] == "ideal":
            continue
        rec = {"scenario": r["scenario"], "sim": r["sim"].split("/")[-1], "system": SYSTEMS[r["system"]], "imu": r["imu"],
               "seconds": r["duration_s"], "path_m": r["path_m"], "first_fix_s": r.get("first_fix_s"), "coverage": r["coverage"], "lost": int(lost(r)),
               **{k: r.get(k) for k in ("ate_m", "field_rmse_m", "field_end_m", "yaw_rmse_deg", "rpe_1s_m")}}
        if r["drawn_imu"] not in ("adxrs450",) and r["imu"] in (r["drawn_imu"], "none"):
            out.append({**rec, "imu": r["drawn_imu"]})
        if r["system"] in ("vio", "gyro_tags", "imu_tags", "wheels_tags", "wheels_tags_yaw"):
            dev.append(rec)
    return out, dev


def write_rows(path, rows):
    import csv

    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for r in rows for k in r)), lineterminator="\n")
        w.writeheader()
        w.writerows({k: f"{float(v):.4g}" if isinstance(v, float) else v for k, v in r.items()} for r in rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", choices=("run", "score"))
    ap.add_argument("library")
    ap.add_argument("--out", required=True)
    ap.add_argument("--tmp", help="rectified images (default: LIBRARY/../_bench_tmp)")
    ap.add_argument("--replay", help="vioReplay executable")
    ap.add_argument("--steps", nargs="+", default=["tags", "yaw", "ours"])
    ap.add_argument("--only", nargs="+", help="simulation names")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args(argv)
    sims = [s for s in simulations(a.library) if not a.only or sim_name(s) in a.only]
    if a.action == "run":
        tmp = Path(a.tmp or Path(a.library).parent / "_bench_tmp")
        with ProcessPoolExecutor(a.jobs) as ex:
            fs = {ex.submit(run_one, s, a.out, tmp, a.replay, a.steps): s for s in sims}
            for i, f in enumerate(as_completed(fs)):
                try:
                    print(i + 1, len(sims), *f.result(), flush=True)
                except Exception as e:  # noqa: BLE001  one bad simulation mustn't stop the rest
                    print(i + 1, len(sims), sim_name(fs[f]), "FAILED", repr(e), flush=True)
        return
    done = [s for s in sims if (Path(a.out) / "est" / sim_name(s) / "done.json").exists()]
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = [r for rs in ex.map(score_one, done, [a.out] * len(done)) for r in rs]
    write_rows(Path(a.out) / "scores.csv", rows)
    main_rows, device_rows = tables(rows)
    write_rows(Path(a.out) / "simulation.csv", main_rows)
    write_rows(Path(a.out) / "simulation_imus.csv", device_rows)
    print(len(rows), "rows")


if __name__ == "__main__":
    main()
