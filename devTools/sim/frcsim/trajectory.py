"""Full 6-DoF robot trajectory: planar motion + disturbances -> chassis, IMU (body S) and cameras.

The ground truth (EuRoC state_groundtruth_estimate0) is the pose of the IMU/body frame S in the
field frame R. The chassis frame C is the WPILib robot frame (origin at the chassis center on the
floor). T_CS places the IMU on the chassis; camera T_BS values are body(S)-from-camera.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import geometry as geo
from .disturbances import DisturbanceState

GRAVITY_W = np.array([0.0, 0.0, -9.80665])


@dataclass
class BodyState:
    t: np.ndarray
    p: np.ndarray  # (N, 3) position of S in R
    R: np.ndarray  # (N, 3, 3) R_RS
    v: np.ndarray  # (N, 3) velocity of S in R
    a: np.ndarray  # (N, 3) acceleration of S in R
    omega_S: np.ndarray  # (N, 3) angular velocity in S
    alpha_S: np.ndarray  # (N, 3) angular acceleration in S

    @property
    def T(self):
        return geo.make_T(self.R, self.p)

    def specific_force_S(self):
        """What an ideal accelerometer in S measures: R^T (a - g)."""
        return np.einsum("nji,nj->ni", self.R, self.a - GRAVITY_W)


class Trajectory:
    def __init__(self, planar, disturbances, T_CS):
        self.planar = planar
        self.disturbances = list(disturbances)
        self.T_CS = np.asarray(T_CS, dtype=float)
        self.start_time = planar.start_time
        self.end_time = planar.end_time

    def chassis(self, t):
        """Chassis pose, velocity, acceleration (world) and body rates (chassis frame)."""
        t = np.atleast_1d(np.asarray(t, dtype=float))
        ps = self.planar.eval(t)
        n = len(t)
        d = DisturbanceState.zeros(n)
        for dist in self.disturbances:
            d += dist.eval(t)
        p = np.zeros((n, 3))
        v = np.zeros((n, 3))
        a = np.zeros((n, 3))
        p[:, :2], v[:, :2], a[:, :2] = ps.xy, ps.vxy, ps.axy
        p += d.dpos
        v += d.dvel
        a += d.dacc
        eul = d.deul.copy()
        eul_d1 = d.deul_d1.copy()
        eul_d2 = d.deul_d2.copy()
        eul[:, 2] += ps.yaw
        eul_d1[:, 2] += ps.dyaw
        eul_d2[:, 2] += ps.ddyaw
        R = geo.euler_zyx_to_matrix(eul[:, 0], eul[:, 1], eul[:, 2])
        w, al = geo.euler_rates_to_body(eul, eul_d1, eul_d2)
        return p, R, v, a, w, al, ps

    def body(self, t) -> BodyState:
        """State of the IMU/body frame S (rigid lever arm from the chassis)."""
        t = np.atleast_1d(np.asarray(t, dtype=float))
        pC, RC, vC, aC, wC, alC, _ = self.chassis(t)
        r = self.T_CS[:3, 3]
        R_CS = self.T_CS[:3, :3]
        wxr = np.cross(wC, r)
        acc_C = np.cross(alC, r) + np.cross(wC, wxr)  # in chassis frame
        p = pC + np.einsum("nij,j->ni", RC, r)
        v = vC + np.einsum("nij,nj->ni", RC, wxr)
        a = aC + np.einsum("nij,nj->ni", RC, acc_C)
        R = RC @ R_CS
        return BodyState(t, p, R, v, a, wC @ R_CS, alC @ R_CS)

    def chassis_planar_velocity(self, t):
        """Commanded chassis velocity in the robot frame (vx, vy, omega): what the wheels drive,
        without disturbance displacement (for wheel odometry). The robot frame is the true chassis
        heading, disturbances included: after an impact turns the robot, its wheels drive the
        commanded path in the turned frame. Also returns that heading."""
        t = np.atleast_1d(np.asarray(t, dtype=float))
        ps = self.planar.eval(t)
        yaw = ps.yaw.copy()
        for dist in self.disturbances:
            yaw += dist.eval(t).deul[:, 2]
        c, s = np.cos(yaw), np.sin(yaw)
        vx = c * ps.vxy[:, 0] + s * ps.vxy[:, 1]
        vy = -s * ps.vxy[:, 0] + c * ps.vxy[:, 1]
        return np.stack([vx, vy, ps.dyaw], 1), ps, yaw

    def speed(self, t):
        ps = self.planar.eval(np.atleast_1d(t))
        return np.linalg.norm(ps.vxy, axis=1)

    def yaw_rate(self, t):
        return self.planar.eval(np.atleast_1d(t)).dyaw
