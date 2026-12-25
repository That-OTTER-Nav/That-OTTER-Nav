"""AprilTag odometry as FRC teams run it: PhotonVision's detector, multi-tag PnP, and an estimator.

Per camera and frame (PhotonPoseEstimator's MULTI_TAG_PNP_ON_COPROCESSOR strategy): two or more
known tags give one SQPnP pose over all their corners; one tag gives the better IPPE pose, dropped
when its ambiguity (ratio of reprojection errors) is over 0.2.

Two estimators:

- wheels: WPILib's PoseEstimator: wheel odometry on the gyro's heading, corrected by each tag pose
  with PhotonVision's example standard deviations ((4, 4, 8) for one tag, (0.5, 0.5, 1) for more,
  times 1 + d^2/30; one tag beyond 4 m is dropped);
- imu: no wheels. A 15-state error-state Kalman filter integrates the 6-axis IMU and takes each tag
  pose with the covariance its corners give (0.5 px).

Gyro fallback (the `_gyro` / `_yaw` variants): a frame whose own pose is known to better than 1 deg
in yaw is used as it is; the others (far tags, a lone tag with two possible poses) take the gyro's
yaw and give only a position. Why not trust the gyro on every frame: BENCHMARKS.md, "Gyro yaw and
AprilTags".

Both start at the true pose, as a robot placed on its mark does, with the IMU filter at rest.
"""

from __future__ import annotations

import cv2
import numpy as np

from .traj import Trajectory

AMBIGUITY_MAX = 0.2
SINGLE_TAG_MAX_M = 4.0
SIGMA_PX = 0.5  # as vio-core's TagLocalizer
G = np.array([0, 0, -9.80665])


def _T(rvec, tvec):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cv2.Rodrigues(rvec)[0], np.ravel(tvec)
    return T


def _square(size):
    s = size / 2
    return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])


def _tag_from_object(world, obj):
    """The transform taking IPPE's square to a tag's world corners (listed in the same order)."""
    mu = world.mean(0)
    U, _, Vt = np.linalg.svd(obj.T @ (world - mu))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = Vt.T @ D @ U.T, mu
    return T


def tag_pose(dets, corners_world, size, K, dist):
    """(T_WC, 6x6 covariance [rotation, translation] in the camera frame, tags used, mean distance)
    from [(id, corners (4,2))], or None."""
    dets = [d for d in dets if d[0] in corners_world]
    if not dets:
        return None
    # IPPE wants its square's own corner order; tags are wound the other way round, so reverse both
    W = np.concatenate([corners_world[i] for i, _ in dets])
    px = np.concatenate([c for _, c in dets]).astype(float)
    uv = cv2.undistortPoints(px.reshape(-1, 1, 2), K, dist, P=K).reshape(-1, 2)
    if len(dets) == 1:
        obj = _square(size)
        T_WO = _tag_from_object(W, obj)
        if np.abs((T_WO[:3, :3] @ obj.T).T + T_WO[:3, 3] - W).max() > 1e-6:
            W, uv = W[::-1], uv[::-1]
            T_WO = _tag_from_object(W, obj)
        n, rv, tv, err = cv2.solvePnPGeneric(obj, uv.reshape(-1, 1, 2), K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not n:
            return None
        err = np.ravel(err)
        if n > 1 and err[0] / max(err[1], 1e-12) > AMBIGUITY_MAX:
            return None
        T_CW = _T(rv[0], tv[0]) @ np.linalg.inv(T_WO)
    else:
        ok, rv, tv = cv2.solvePnP(W, uv, K, None, flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            return None
        T_CW = _T(rv, tv)
    X = (T_CW[:3, :3] @ W.T).T + T_CW[:3, 3]
    if np.any(X[:, 2] < 0.05):
        return None
    f = K[0, 0]
    J = np.zeros((2 * len(X), 6))
    for k, (x, y, z) in enumerate(X):
        Jp = f * np.array([[1 / z, 0, -x / z**2], [0, 1 / z, -y / z**2]])
        # camera pose error in its own frame: X' = X - dt - dth x X
        J[2 * k:2 * k + 2] = Jp @ np.hstack([np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]]), -np.eye(3)])
    cov = np.linalg.inv(J.T @ J / SIGMA_PX**2 + 1e-9 * np.eye(6))
    return np.linalg.inv(T_CW), cov, len(dets), float(np.mean(np.linalg.norm(X, axis=1)))


def _yaw(R):
    return np.arctan2(R[1, 0], R[0, 0])


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def _correct(pose, target, k):
    """WPILib 2026: pose + k * (target - pose), the difference taken in the robot's frame."""
    c, s = np.cos(pose[2]), np.sin(pose[2])
    d = target[:2] - pose[:2]
    x, y, th = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], _wrap(target[2] - pose[2])]) * k
    return np.array([pose[0] + c * x - s * y, pose[1] + s * x + c * y, _wrap(pose[2] + th)])


def _exp(pose, tw):
    th = tw[2]
    s, c = (np.sin(th) / th, (1 - np.cos(th)) / th) if abs(th) > 1e-9 else (1.0, th / 2)
    x, y = tw[0] * s - tw[1] * c, tw[0] * c + tw[1] * s
    cy, sy = np.cos(pose[2]), np.sin(pose[2])
    return np.array([pose[0] + cy * x - sy * y, pose[1] + sy * x + cy * y, _wrap(pose[2] + th)])


def fuse_wheels(odometry, heading, measurements, start, state_std=(0.1, 0.1, 0.1)):
    """odometry rows (t_ns, x, y, yaw, vx, vy, omega); heading rows (t_ns, yaw); measurements
    [(t s, (x, y, yaw) of the chassis, tags, distance)] by time; start (x, y, yaw).
    Returns t, poses (n, 3)."""
    t = odometry[:, 0] * 1e-9
    yaw = np.interp(t, heading[:, 0] * 1e-9, np.unwrap(heading[:, 1]))
    pose = np.array(start, float)
    out = np.zeros((len(t), 3))
    q = np.square(state_std)
    m = 0
    for i in range(len(t)):
        if i:
            dt = t[i] - t[i - 1]
            pose = _exp(pose, [odometry[i, 4] * dt, odometry[i, 5] * dt, yaw[i] - yaw[i - 1]])
        while m < len(measurements) and measurements[m][0] <= t[i]:
            tm, z, n, d = measurements[m]
            m += 1
            if n == 1 and d > SINGLE_TAG_MAX_M:
                continue
            std = np.array([0.5, 0.5, 1.0] if n > 1 else [4.0, 4.0, 8.0]) * (1 + d * d / 30)
            r = std**2
            # the pose at the frame's own time, moved back by the odometry since
            back = tm - t[i]
            tw = np.array([odometry[i, 4], odometry[i, 5], odometry[i, 6]]) * back
            then = _exp(pose, tw)
            if z[2] is None:  # trusted yaw: the tags move x and y only
                z = (z[0], z[1], then[2])
            pose = _exp(_correct(then, np.asarray(z), q / (q + np.sqrt(q * r))), -tw)
        out[i] = pose
    return t, out


def _skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def _Exp(v):
    return cv2.Rodrigues(np.asarray(v, float))[0]


def _Log(R):
    return np.ravel(cv2.Rodrigues(R)[0])


def fuse_imu(imu, noise, measurements, T0, t0, inflate=10.0):
    """imu rows (t_ns, gyro, accel); noise (gyro density, gyro walk, accel density, accel walk);
    measurements by time, each (t s, T_WB, 6x6 covariance [rotation, position] in the body frame) or,
    for tags that measure yaw poorly, (t s, solve, None): solve(R_WB) gives (position of the body in
    the world, 3x3 covariance) or None. Those take the rotation from the filter, so from the gyro.
    Returns (Trajectory, measurements used)."""
    a = imu[imu[:, 0] * 1e-9 >= t0 - 1e-9]
    p, v, R = T0[:3, 3].copy(), np.zeros(3), T0[:3, :3].copy()
    bg, ba = np.zeros(3), np.zeros(3)
    gn, gw, an, aw = noise
    P = np.diag(np.repeat([1e-4, 0.25, 1e-4, 1e-4, 0.04], 3))  # p v th bg ba
    t = t0
    T, Q, m, used, last = [], [], 0, 0, t0
    prev = a[0, 1:]

    def step(dt, w, f):
        nonlocal p, v, R, P
        w, f = w - bg, f - ba
        acc = R @ _Exp(w * dt / 2) @ f + G
        F = np.eye(15)
        F[0:3, 3:6] = np.eye(3) * dt
        F[3:6, 6:9] = -R @ _skew(f) * dt
        F[3:6, 12:15] = -R * dt
        F[6:9, 6:9] = _Exp(-w * dt)
        F[6:9, 9:12] = -np.eye(3) * dt
        p, v, R = p + v * dt + acc * dt * dt / 2, v + acc * dt, R @ _Exp(w * dt)
        qd = np.repeat([0, (an * inflate) ** 2, (gn * inflate) ** 2, gw**2, aw**2], 3) * dt
        P = F @ P @ F.T + np.diag(qd)

    from scipy.spatial.transform import Rotation

    for row in a:
        ti, cur = row[0] * 1e-9, row[1:]
        while m < len(measurements) and measurements[m][0] <= ti:
            tm, Z, C = measurements[m]
            m += 1
            if tm < t0:
                continue
            if tm > t:
                x = (prev + cur) / 2
                step(tm - t, x[:3], x[3:])
                t = tm
            if callable(Z):
                got = Z(R)
                if got is None:
                    continue
                z, C = got
                # the position follows the rotation it was solved with: d position / d rotation
                e = 1e-4
                turned = [Z(R @ _Exp(e * np.eye(3)[k])) for k in range(3)]
                if any(g is None for g in turned):
                    continue
                H = np.zeros((3, 15))
                H[:, 0:3] = np.eye(3)
                H[:, 6:9] = -np.column_stack([(g[0] - z) / e for g in turned])
                C = C + np.eye(3) * 0.01**2
                r = z - p
                S = H @ P @ H.T + C
                if r @ np.linalg.solve(S, r) > 16.27:  # chi-square, 3 dof, 99.9 %
                    continue
                K = np.linalg.solve(S, H @ P).T
                dx = K @ r
                p, v, R, bg, ba = p + dx[:3], v + dx[3:6], R @ _Exp(dx[6:9]), bg + dx[9:12], ba + dx[12:15]
                A = np.eye(15) - K @ H
                P = A @ P @ A.T + K @ C @ K.T
                used += 1
                last = tm
                continue
            H = np.zeros((6, 15))
            H[0:3, 6:9] = np.eye(3)
            H[3:6, 0:3] = np.eye(3)
            C = C.copy()
            C[3:, :] = Z[:3, :3] @ C[3:, :]
            C[:, 3:] = C[:, 3:] @ Z[:3, :3].T
            C += np.diag([0.005**2] * 3 + [0.01**2] * 3)
            r = np.concatenate([_Log(R.T @ Z[:3, :3]), Z[:3, 3] - p])
            S = H @ P @ H.T + C
            if r @ np.linalg.solve(S, r) > 22.46:  # chi-square, 6 dof, 99.9 %
                if tm - last < 0.5:
                    continue
                # lost: start again from the tags, as a pose reset
                p, R, v = Z[:3, 3].copy(), Z[:3, :3].copy(), np.zeros(3)
                P[:9, :] = 0
                P[:, :9] = 0
                P[0:3, 0:3], P[6:9, 6:9], P[3:6, 3:6] = C[3:, 3:], C[:3, :3], np.eye(3) * 4.0
            else:
                K = np.linalg.solve(S, H @ P).T
                dx = K @ r
                p, v, R, bg, ba = p + dx[:3], v + dx[3:6], R @ _Exp(dx[6:9]), bg + dx[9:12], ba + dx[12:15]
                A = np.eye(15) - K @ H
                P = A @ P @ A.T + K @ C @ K.T
            used += 1
            last = tm
        if ti > t:
            x = (prev + cur) / 2
            step(ti - t, x[:3], x[3:])
            t = ti
        prev = cur
        T.append(t)
        Q.append((p.copy(), R.copy()))
    q = Rotation.from_matrix(np.array([r for _, r in Q])).as_quat()[:, [3, 0, 1, 2]]
    return Trajectory(np.array(T), np.array([x for x, _ in Q]), q), used


# --- Trusted yaw: the gyro gives the heading, the tags only the position ---------------------------


def tag_position(dets, corners_world, K, dist, R_WC):
    """(camera position in the world, 3x3 covariance, tags, mean distance) with the camera's
    rotation known, from [(id, corners (4,2))]; or None. Every corner counts, one tag is enough and
    there is no two-fold ambiguity."""
    dets = [d for d in dets if d[0] in corners_world]
    if not dets:
        return None
    W = np.concatenate([corners_world[i] for i, _ in dets])
    px = np.concatenate([c for _, c in dets]).astype(float)
    n = cv2.undistortPoints(px.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    R = R_WC.T
    # u * (r3 (X - c)) = r1 (X - c), linear in c; then reweighted by depth, which makes it the
    # reprojection error
    A = np.concatenate([n[:, :1] * R[2] - R[0], n[:, 1:] * R[2] - R[1]])
    b = np.einsum("ij,ij->i", A, np.tile(W, (2, 1)))
    w = np.ones(len(A))
    for _ in range(4):
        c = np.linalg.lstsq(A * w[:, None], b * w, rcond=None)[0]
        z = (W - c) @ R[2]
        if np.any(z < 0.05):
            return None
        w = K[0, 0] / np.tile(z, 2)
    J = A * w[:, None]
    cov = np.linalg.inv(J.T @ J / SIGMA_PX**2 + 1e-12 * np.eye(3))
    return c, cov, len(dets), float(np.mean(np.linalg.norm(W - c, axis=1)))


class YawTrust:
    """Field yaw from the gyro, corrected only when the tags consistently disagree.

    Each PnP pose whose corners pin its yaw to MAX_SIGMA_DEG gives one discrepancy (tags - gyro);
    far or lone tags seen face-on don't qualify. The offset moves only when,
    over the last WINDOW_S, there are at least MIN_COUNT of them, they span at least half the window,
    their median is over MIN_DEG, and 90 % of them lie on the median's side of zero. One bad frame,
    or a flicker between two solutions, therefore never turns the robot."""

    WINDOW_S = 1.0
    MIN_COUNT = 15
    MIN_DEG = 1.0
    MAX_SIGMA_DEG = 1.0

    def __init__(self, correct=True):
        self.offset, self.correct, self.seen, self.corrections = 0.0, correct, [], []

    def observe(self, t, tag_yaw, gyro_yaw, sigma=0.0):
        if not self.correct or sigma > np.radians(self.MAX_SIGMA_DEG):
            return
        self.seen = [(s, d) for s, d in self.seen if s > t - self.WINDOW_S]
        self.seen.append((t, _wrap(tag_yaw - gyro_yaw - self.offset)))
        if len(self.seen) < self.MIN_COUNT or t - self.seen[0][0] < self.WINDOW_S / 2:
            return
        d = np.array([x for _, x in self.seen])
        m = np.median(d)
        if abs(m) > np.radians(self.MIN_DEG) and np.mean(np.sign(d) == np.sign(m)) >= 0.9:
            self.offset = _wrap(self.offset + m)
            self.corrections.append((t, float(m)))
            self.seen = []
