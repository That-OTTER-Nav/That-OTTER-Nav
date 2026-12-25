"""Wheel odometry with slip, for mode (c) and for checking fusion against drivetrain data.

The wheels measure the commanded chassis velocity, not the true one: impacts push the robot
without turning the wheels, and slip events (wheels spinning or skidding under hard acceleration)
scale the measured speed for a short window. Measured velocity also carries a per-dataset scale
error (wheel wear, tread compression) and white noise. Pose is integrated the way WPILib's
odometry does, using the true chassis yaw (impacts included) plus a small gyro error.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

DEFAULT_SLIP = {
    "scale_error_sigma": 0.02,
    "velocity_noise_mps": 0.02,
    "yaw_rate_noise_dps": 0.3,
    "slip_rate_hz": 0.1,  # random slip events
    "slip_duration_s": [0.1, 0.4],
    "slip_gain": [0.1, 0.4],  # measured speed overestimated by this fraction during a slip
    "slip_angle_deg": 0.0,  # 1 sigma: the wheels also point this far off the true motion while slipping
    "traction_limit_g": 1.1,  # commanded accel above this also slips (gain grows with excess)
}

# Measured: wheel odometry against AprilTags in match logs (vioconv.wheelslip). Over 10 s the wheels
# are off by about 5.6 % of the distance driven on a flat field (frc2204 2024, 17 matches) and
# 9.8 % on one with bumps (WHS-FRC-3467 2026, 53 matches). Rate, gain and side slip were fitted to
# the median and 90th percentile over 5, 10 and 20 s; other mixes of the three could fit as well.
SLIP = {
    "flat": {"slip_rate_hz": 0.15, "slip_duration_s": [0.2, 1.0], "slip_gain": [0.0, 1.6], "slip_angle_deg": 45.0},
    "bumps": {"slip_rate_hz": 0.6, "slip_duration_s": [0.2, 1.0], "slip_gain": [0.0, 1.2], "slip_angle_deg": 20.0},
}


@dataclass
class OdometryStream:
    t: np.ndarray
    pose: np.ndarray  # (N, 3) x, y, yaw in the field frame (odometry starts at the true pose)
    vel: np.ndarray  # (N, 3) vx, vy, omega measured, robot frame


def synthesize(trajectory, rate_hz, t0, t1, rng, params=None) -> OdometryStream:
    p = {**DEFAULT_SLIP, **(params or {})}
    dt = 1.0 / rate_hz
    t = t0 + np.arange(int(np.floor((t1 - t0) * rate_hz)) + 1) * dt
    v_cmd, ps, yaw_true = trajectory.chassis_planar_velocity(t)
    n = len(t)
    scale = 1.0 + rng.normal(0, p["scale_error_sigma"])
    noise = rng.normal(0, 1, (n, 3)) * [p["velocity_noise_mps"], p["velocity_noise_mps"], np.radians(p["yaw_rate_noise_dps"])]
    gain, side = np.zeros(n), np.zeros(n)
    tt = t0
    while True:
        tt += rng.exponential(1.0 / p["slip_rate_hz"]) if p["slip_rate_hz"] > 0 else np.inf
        if tt >= t1:
            break
        d = rng.uniform(*p["slip_duration_s"])
        g = rng.uniform(*p["slip_gain"])
        gain[(t >= tt) & (t < tt + d)] += g
        if p["slip_angle_deg"] > 0:  # drawn only when used, so datasets without it stay as they were
            side[(t >= tt) & (t < tt + d)] += np.radians(p["slip_angle_deg"]) * rng.normal()
    a_cmd = np.linalg.norm(ps.axy, axis=1)
    excess = np.maximum(a_cmd - p["traction_limit_g"] * 9.80665, 0) / 9.80665
    gain += excess
    meas = v_cmd.copy()
    meas[:, :2] *= scale * (1.0 + gain)[:, None]
    c, s = np.cos(side), np.sin(side)
    meas[:, 0], meas[:, 1] = c * meas[:, 0] - s * meas[:, 1], s * meas[:, 0] + c * meas[:, 1]
    meas += noise
    # Integrate (WPILib-style, heading from the gyro: here the true chassis yaw + the measured-rate error).
    yaw = yaw_true + np.concatenate([[0], np.cumsum(noise[1:, 2] * dt)])
    pose = np.zeros((n, 3))
    pose[0] = [ps.xy[0, 0], ps.xy[0, 1], yaw[0]]
    c, s = np.cos(yaw), np.sin(yaw)
    vxw = c * meas[:, 0] - s * meas[:, 1]
    vyw = s * meas[:, 0] + c * meas[:, 1]
    pose[1:, 0] = pose[0, 0] + np.cumsum(0.5 * (vxw[1:] + vxw[:-1]) * dt)
    pose[1:, 1] = pose[0, 1] + np.cumsum(0.5 * (vyw[1:] + vyw[:-1]) * dt)
    pose[:, 2] = yaw
    return OdometryStream(t, pose, meas)
