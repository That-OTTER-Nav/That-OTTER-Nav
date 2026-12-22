"""Rotations and rigid transforms (numpy, vectorized over a leading axis).

Conventions:
- World frame R = WPILib field frame: origin at the blue alliance wall corner, x toward red, z up.
- Robot/chassis frame (WPILib): x forward, y left, z up.
- Camera optical frame (OpenCV): x right, y down, z forward.
- Euler angles are ZYX (yaw psi, pitch theta, roll phi): R = Rz(psi) @ Ry(theta) @ Rx(phi),
  matching WPILib's Rotation3d(roll, pitch, yaw).
- Quaternions are (w, x, y, z), as in EuRoC ground truth.
"""

from __future__ import annotations

import numpy as np

# Columns are the OpenCV camera axes expressed in a WPILib-style camera body frame
# (x forward, y left, z up): x_cv = right = -y, y_cv = down = -z, z_cv = forward = +x.
R_BODY_CV = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def euler_zyx_to_matrix(roll, pitch, yaw):
    """Vectorized R = Rz(yaw) Ry(pitch) Rx(roll). Inputs are scalars or arrays of shape (N,)."""
    roll, pitch, yaw = np.broadcast_arrays(*(np.asarray(v, dtype=float) for v in (roll, pitch, yaw)))
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    R = np.empty(roll.shape + (3, 3))
    R[..., 0, 0] = cy * cp
    R[..., 0, 1] = cy * sp * sr - sy * cr
    R[..., 0, 2] = cy * sp * cr + sy * sr
    R[..., 1, 0] = sy * cp
    R[..., 1, 1] = sy * sp * sr + cy * cr
    R[..., 1, 2] = sy * sp * cr - cy * sr
    R[..., 2, 0] = -sp
    R[..., 2, 1] = cp * sr
    R[..., 2, 2] = cp * cr
    return R


def euler_rates_to_body(eul, eul_d1, eul_d2):
    """Body angular velocity and acceleration from ZYX Euler angles and their derivatives.

    eul, eul_d1, eul_d2: arrays (N, 3) ordered (roll, pitch, yaw). Returns (omega_B, alpha_B), each
    (N, 3), expressed in the rotated (body) frame.
    """
    phi, th = eul[:, 0], eul[:, 1]
    dphi, dth, dpsi = eul_d1[:, 0], eul_d1[:, 1], eul_d1[:, 2]
    ddphi, ddth, ddpsi = eul_d2[:, 0], eul_d2[:, 1], eul_d2[:, 2]
    sphi, cphi, sth, cth = np.sin(phi), np.cos(phi), np.sin(th), np.cos(th)
    w = np.stack(
        [
            dphi - dpsi * sth,
            dth * cphi + dpsi * cth * sphi,
            -dth * sphi + dpsi * cth * cphi,
        ],
        axis=1,
    )
    a = np.stack(
        [
            ddphi - ddpsi * sth - dpsi * dth * cth,
            ddth * cphi
            - dth * dphi * sphi
            + ddpsi * cth * sphi
            - dpsi * dth * sth * sphi
            + dpsi * dphi * cth * cphi,
            -ddth * sphi
            - dth * dphi * cphi
            + ddpsi * cth * cphi
            - dpsi * dth * sth * cphi
            - dpsi * dphi * cth * sphi,
        ],
        axis=1,
    )
    return w, a


def matrix_to_quat(R):
    """Rotation matrices (..., 3, 3) -> unit quaternions (..., 4) as (w, x, y, z), w >= 0."""
    R = np.asarray(R, dtype=float)
    flat = R.reshape(-1, 3, 3)
    q = np.empty((flat.shape[0], 4))
    for i, m in enumerate(flat):
        tr = m[0, 0] + m[1, 1] + m[2, 2]
        if tr > 0:
            s = 2.0 * np.sqrt(tr + 1.0)
            q[i] = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
        elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
            s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
            q[i] = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
        elif m[1, 1] > m[2, 2]:
            s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
            q[i] = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
        else:
            s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
            q[i] = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    q[q[:, 0] < 0] *= -1
    return q.reshape(R.shape[:-2] + (4,))


def quat_to_matrix(q):
    """Quaternions (..., 4) as (w, x, y, z) -> rotation matrices (..., 3, 3)."""
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    R = np.empty(q.shape[:-1] + (3, 3))
    R[..., 0, 0] = 1 - 2 * (y * y + z * z)
    R[..., 0, 1] = 2 * (x * y - w * z)
    R[..., 0, 2] = 2 * (x * z + w * y)
    R[..., 1, 0] = 2 * (x * y + w * z)
    R[..., 1, 1] = 1 - 2 * (x * x + z * z)
    R[..., 1, 2] = 2 * (y * z - w * x)
    R[..., 2, 0] = 2 * (x * z - w * y)
    R[..., 2, 1] = 2 * (y * z + w * x)
    R[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def make_T(R, t):
    """Homogeneous transforms (..., 4, 4) from rotations (..., 3, 3) and translations (..., 3)."""
    R = np.asarray(R, dtype=float)
    t = np.asarray(t, dtype=float)
    T = np.zeros(R.shape[:-2] + (4, 4))
    T[..., :3, :3] = R
    T[..., :3, 3] = t
    T[..., 3, 3] = 1.0
    return T


def inv_T(T):
    T = np.asarray(T, dtype=float)
    R = T[..., :3, :3]
    t = T[..., :3, 3]
    Rt = np.swapaxes(R, -1, -2)
    return make_T(Rt, -np.einsum("...ij,...j->...i", Rt, t))


def transform_points(T, p):
    """Apply T (4, 4) to points (N, 3)."""
    return p @ T[:3, :3].T + T[:3, 3]


def mount_transform(xyz, roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0):
    """WPILib-style Transform3d: translation plus Rotation3d(roll, pitch, yaw) in degrees."""
    R = euler_zyx_to_matrix(np.radians(roll_deg), np.radians(pitch_deg), np.radians(yaw_deg))
    return make_T(R, xyz)


def skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], dtype=float)
