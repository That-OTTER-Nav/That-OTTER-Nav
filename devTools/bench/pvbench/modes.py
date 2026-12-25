"""Modes: what produces an estimate from a dataset.

Contract for every mode: given a dataset directory and an output directory, write
  estimate.csv   "#timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z": the body (IMU) frame in the
                 dataset's world frame (the WPILib field for FRC data), as the ground truth
  timing.csv     optional: "#timestamp [ns],latency_ms", per processed camera frame
External modes are commands in modes.yaml: vio-core's replay runner as vio_a, vio_b, vio_a_tags and
vio_b_tags.

Built-in baselines (no camera):
  wheel_odometry    odometry0 as recorded (field-frame pose from wheel encoders and the drive's
                    own heading)
  odometry_heading  odometry0 velocities integrated with the IMU's fused heading
                    (imu0/heading.csv), what most FRC robots run; starts at the first odometry pose
AprilTags with an IMU, no wheels (tagodom.py; needs field.json):
  tag_imu           PhotonVision's detector and multi-tag PnP in an IMU filter
  tag_imu_gyro      the same, with the gyro's yaw on frames that measure yaw worse than 1 deg
"""

from __future__ import annotations

import os
import subprocess
import time
from pathlib import Path

import numpy as np

from . import tagodom
from .traj import Trajectory


def _quat_yaw(yaw):
    return np.column_stack([np.cos(yaw / 2), np.zeros_like(yaw), np.zeros_like(yaw), np.sin(yaw / 2)])


def _chassis_to_body(ds, t, x, y, yaw):
    """World poses of the body frame from planar chassis poses (chassis origin on the floor)."""
    from scipy.spatial.transform import Rotation

    from .traj import quat_to_R

    T_BC = ds.T_body_chassis()
    T_CB = np.linalg.inv(T_BC)
    c, s = np.cos(yaw), np.sin(yaw)
    n = len(t)
    T_WC = np.zeros((n, 4, 4))
    T_WC[:, 0, 0], T_WC[:, 0, 1], T_WC[:, 1, 0], T_WC[:, 1, 1] = c, -s, s, c
    T_WC[:, 2, 2] = T_WC[:, 3, 3] = 1
    T_WC[:, 0, 3], T_WC[:, 1, 3] = x, y
    T_WB = T_WC @ T_CB
    R = T_WB[:, :3, :3]
    q = Rotation.from_matrix(R).as_quat()[:, [3, 0, 1, 2]]  # (w, x, y, z); holds at yaw = 180 deg too
    assert np.allclose(quat_to_R(q), R, atol=1e-6)
    return Trajectory(np.asarray(t, float), T_WB[:, :3, 3], q)


def wheel_odometry(ds, out: Path):
    od = ds.odometry()
    if od is None:
        raise RuntimeError(f"{ds.name}: no odometry0")
    _chassis_to_body(ds, od[:, 0] * 1e-9, od[:, 1], od[:, 2], od[:, 3]).write_csv(out / "estimate.csv")


def odometry_heading(ds, out: Path):
    od, hd = ds.odometry(), ds.heading()
    if od is None or hd is None:
        raise RuntimeError(f"{ds.name}: needs odometry0 and imu0/heading.csv")
    t = od[:, 0] * 1e-9
    th = np.unwrap(hd[:, 1])
    yaw = np.interp(t, hd[:, 0] * 1e-9, th)
    yaw = yaw - yaw[0] + od[0, 3]  # the gyro is zeroed at the start pose, as teams do
    vx, vy = od[:, 4], od[:, 5]
    dt = np.diff(t, prepend=t[0])
    vxw = np.cos(yaw) * vx - np.sin(yaw) * vy
    vyw = np.sin(yaw) * vx + np.cos(yaw) * vy
    x = od[0, 1] + np.cumsum(vxw * dt)
    y = od[0, 2] + np.cumsum(vyw * dt)
    _chassis_to_body(ds, t, x, y, yaw).write_csv(out / "estimate.csv")


BUILTIN = {"wheel_odometry": wheel_odometry, "odometry_heading": odometry_heading,
           "tag_imu": tagodom.tag_imu, "tag_imu_gyro": tagodom.tag_imu_gyro}


def load_registry(path=None) -> dict:
    import yaml

    p = Path(path) if path else Path(__file__).resolve().parents[1] / "modes.yaml"
    if not p.exists():
        return {}
    return yaml.safe_load(p.read_text(encoding="utf-8")) or {}


def find_vio_replay() -> str:
    """vio-core's replay executable: $VIO_REPLAY, else the newest one built in this checkout."""
    env = os.environ.get("VIO_REPLAY")
    if env:
        return env
    root = Path(__file__).resolve().parents[3] / "vio-core" / "build" / "install" / "vioReplay"
    built = [p for p in root.glob("*/lib/vioReplay*") if p.suffix in ("", ".exe")]
    if not built:
        raise RuntimeError("vioReplay isn't built: gradlew vio-core:installVioReplay<Platform>Executable, "
                           "or set VIO_REPLAY")
    return str(max(built, key=lambda p: p.stat().st_mtime))


def run(mode: str, ds, out: Path, registry: dict) -> dict:
    """Run one mode; returns its cost (wall and CPU seconds, peak memory where measurable)."""
    out.mkdir(parents=True, exist_ok=True)
    if mode in BUILTIN:
        w0, c0 = time.perf_counter(), time.process_time()
        BUILTIN[mode](ds, out)
        return {"wall_s": time.perf_counter() - w0, "cpu_s": time.process_time() - c0, "measured": "in-process"}
    if mode not in registry:
        raise KeyError(f"unknown mode {mode!r} (built-in: {', '.join(BUILTIN)}; external: modes.yaml)")
    spec = registry[mode]
    known = {"dataset": str(ds.root), "out": str(out)}
    if any("{vioReplay}" in str(a) for a in spec["command"]):
        known["vioReplay"] = find_vio_replay()
    cmd = [str(a).format(**known) for a in spec["command"]]
    presets = Path(__file__).resolve().parents[3] / "vio-core" / "imu-presets.json"
    env = {"VIO_PRESETS": str(presets), **os.environ, **{k: str(v) for k, v in (spec.get("env") or {}).items()}}
    return _measure(cmd, env, out)


def _measure(cmd, env, out: Path) -> dict:
    try:
        import psutil
    except ImportError:
        psutil = None
    w0 = time.perf_counter()
    with open(out / "stdout.log", "w", encoding="utf-8") as so, open(out / "stderr.log", "w", encoding="utf-8") as se:
        proc = subprocess.Popen(cmd, stdout=so, stderr=se, env=env)
        cpu, rss = 0.0, 0
        if psutil is not None:
            ps = psutil.Process(proc.pid)
            seen = {}
            while proc.poll() is None:
                try:
                    for p in [ps, *ps.children(recursive=True)]:
                        ct = p.cpu_times()
                        seen[p.pid] = ct.user + ct.system
                        rss = max(rss, p.memory_info().rss)
                except psutil.Error:
                    pass
                time.sleep(0.05)
            cpu = sum(seen.values())
        rc = proc.wait()
    cost = {"wall_s": time.perf_counter() - w0, "returncode": rc,
            "cpu_s": cpu if psutil is not None else None, "peak_rss_mb": rss / 2**20 if psutil is not None else None,
            "measured": "subprocess, sampled every 50 ms" if psutil is not None else "wall only (no psutil)"}
    if rc != 0:
        raise RuntimeError(f"mode command failed ({rc}): {' '.join(cmd)}; see {out / 'stderr.log'}")
    return cost
