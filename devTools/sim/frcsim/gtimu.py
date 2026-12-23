"""Synthetic IMU from a dataset's ground truth (plan Phase 4, step 3).

Fits splines to the ground-truth positions and orientation (quaternion components) and
differentiates for velocity, acceleration, angular rate and angular acceleration,
and runs the result through a device model from imu_presets.yaml (imu.synthesize): the same noise,
bias, quantization, rate and transport effects as the simulator's own IMUs. The IMU sits at the
ground-truth body frame S (T_BS = identity).

Smoothing: cutoff_hz=None interpolates (exact, noise-free ground truth such as the simulator's);
real motion-capture ground truth is noisy (1 mm at 200 Hz is ~40 m/s^2 of acceleration), so give a
cutoff (a smoothing spline with that -6 dB frequency). Generalized cross-validation was tried and
over-smooths: it removed the robot's 4-22 Hz vibration. Whatever the smoothing, ground truth at
rate r cannot carry motion above r/2: on simulated 200 Hz ground truth the specific force is within
~1 m/s^2 (median) of the simulator's own, the same as finite differences at that rate.

    with_preset(dataset, dst, "pigeon2", seed=0)   # hard-linked copy with a new imu0
"""

from __future__ import annotations

import os
import shutil
from pathlib import Path

import numpy as np
from scipy.interpolate import make_smoothing_spline
from scipy.signal import savgol_filter

from . import geometry as geo
from . import imu as imu_mod
from .trajectory import BodyState


def _qmul(a, b):
    w1, x1, y1, z1 = np.moveaxis(a, -1, 0)
    w2, x2, y2, z2 = np.moveaxis(b, -1, 0)
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], -1)


class GtTrajectory:
    """Ground truth (t [s], p [n x 3], q [n x 4] w-first) as a smooth trajectory with body(t)."""

    def __init__(self, t, p, q, cutoff_hz=None):
        t = np.asarray(t, float)
        keep = np.concatenate([[True], np.diff(t) > 1e-6])
        t, p, q = t[keep], np.asarray(p, float)[keep], np.asarray(q, float)[keep]
        q = q / np.linalg.norm(q, axis=1, keepdims=True)
        flip = np.cumsum(np.concatenate([[0], np.sum(q[1:] * q[:-1], axis=1) < 0])) % 2 == 1
        q[flip] *= -1  # sign-continuous
        self.start_time, self.end_time = float(t[0]), float(t[-1])
        h = float(np.median(np.diff(t)))
        # Smoothing spline sum (y - f)^2 + lam int f''^2 ~ low-pass 1 / (1 + lam w^4 / h).
        lam = 1e-12 if cutoff_hz is None else h / (2 * np.pi * cutoff_hz) ** 4
        self._p = [make_smoothing_spline(t, p[:, k], lam=lam) for k in range(3)]
        self._q = [make_smoothing_spline(t, q[:, k], lam=lam) for k in range(4)]
        self._dt = float(np.median(np.diff(t)))

    def body(self, t) -> BodyState:
        t = np.asarray(t, float)
        p = np.column_stack([s(t) for s in self._p])
        v = np.column_stack([s.derivative(1)(t) for s in self._p])
        a = np.column_stack([s.derivative(2)(t) for s in self._p])
        qr = np.column_stack([s(t) for s in self._q])
        qd = np.column_stack([s.derivative(1)(t) for s in self._q])
        nq = np.linalg.norm(qr, axis=1, keepdims=True)
        q = qr / nq
        qd = qd / nq - q * np.sum(q * qd / nq, axis=1, keepdims=True)  # derivative of the normalized quaternion
        qc = q * [1, -1, -1, -1]
        omega = 2 * _qmul(qc, qd)[:, 1:]  # body rates: 2 q* (x) q_dot
        if len(t) > 7:
            dt = float(np.median(np.diff(t)))
            alpha = savgol_filter(omega, 7, 2, deriv=1, delta=dt, axis=0)
        else:
            alpha = np.zeros_like(omega)
        return BodyState(t, p, geo.quat_to_matrix(q), v, a, omega, alpha)


def load_gt(root: Path):
    a = np.loadtxt(Path(root) / "mav0" / "state_groundtruth_estimate0" / "data.csv", delimiter=",", comments="#", ndmin=2)
    return a[:, 0] * 1e-9, a[:, 1:4], a[:, 4:8]


def _write(path: Path, text: str):
    if path.exists():
        path.unlink()  # never write through a hard link into the source dataset
    path.write_text(text, encoding="utf-8", newline="\n")


def write_imu(stream, params, imu_dir: Path):
    imu_dir.mkdir(parents=True, exist_ok=True)
    for f in ("data.csv", "heading.csv", "sensor.yaml"):
        if (imu_dir / f).exists():
            (imu_dir / f).unlink()
    _write(imu_dir / "sensor.yaml", imu_mod.sensor_yaml(params)
           + "source: synthesized from ground truth (frcsim.gtimu)\n")
    ns = np.round(stream.t_stamp * 1e9).astype(np.int64)
    if stream.gyro is not None:
        rows = ["#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]"]
        rows += [f"{n}," + ",".join(f"{x:.9f}" for x in (*w, *f)) for n, w, f in zip(ns, stream.gyro, stream.accel)]
        _write(imu_dir / "data.csv", "\n".join(rows) + "\n")
    if stream.heading is not None:
        yaw = np.angle(np.exp(1j * stream.heading))
        rows = ["#timestamp [ns],yaw [rad],yaw_rate [rad s^-1]"]
        rows += [f"{n},{y:.9f},{r:.9f}" for n, y, r in zip(ns, yaw, stream.heading_rate)]
        _write(imu_dir / "heading.csv", "\n".join(rows) + "\n")


def with_preset(src, dst, preset: str, seed: int = 0, cutoff_hz=None) -> Path:
    """Hard-linked copy of dataset src at dst whose imu0 is synthesized from ground truth with an
    IMU preset. The source dataset is not modified."""
    src, dst = Path(src), Path(dst)
    if dst.exists():
        shutil.rmtree(dst)

    def link_or_copy(s, d):
        try:
            os.link(s, d)
        except OSError:
            shutil.copy2(s, d)

    shutil.copytree(src, dst, copy_function=link_or_copy)
    t, p, q = load_gt(src)
    traj = GtTrajectory(t, p, q, cutoff_hz=cutoff_hz)
    params = imu_mod.preset(preset)
    rng = np.random.default_rng([seed, sum(map(ord, preset))])
    stream = imu_mod.synthesize(traj, params, traj.start_time, traj.end_time, rng)
    write_imu(stream, params, dst / "mav0" / "imu0")
    meta = dst / "photonvision.json"
    if meta.exists():
        import json

        m = json.loads(meta.read_text(encoding="utf-8"))
        m["imu"] = {**(m.get("imu") or {}), "preset": preset, "synthesized_from_ground_truth": True, "seed": seed,
                    "gt_cutoff_hz": cutoff_hz}
        _write(meta, json.dumps(m, indent=2))
    return dst
