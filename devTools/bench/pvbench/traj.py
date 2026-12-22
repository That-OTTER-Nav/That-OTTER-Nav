"""Trajectories and the accuracy metrics: ATE, RPE, drift per metre.

Poses are the body (IMU) frame S in the world frame R, as in the dataset format: positions in
metres, unit quaternions (w, x, y, z). For FRC data R is the WPILib field frame, so the error
without any alignment is meaningful for estimators that know the field (tags, odometry from a
known start); aligned errors are reported too, for estimators that only know relative motion.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def quat_to_R(q):
    q = np.asarray(q, float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    w, x, y, z = np.moveaxis(q, -1, 0)
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
    ], -2)


def R_angle(R):
    """Rotation angle (rad) of each rotation matrix."""
    c = (np.trace(R, axis1=-2, axis2=-1) - 1) / 2
    return np.arccos(np.clip(c, -1.0, 1.0))


def yaw_of(R):
    return np.arctan2(R[..., 1, 0], R[..., 0, 0])


def _slerp(q0, q1, a):
    d = np.sum(q0 * q1, axis=1)
    q1 = np.where(d[:, None] < 0, -q1, q1)
    d = np.abs(d)
    th = np.arccos(np.clip(d, -1, 1))
    small = th < 1e-8
    s0 = np.where(small, 1 - a, np.sin((1 - a) * th) / np.where(small, 1, np.sin(th)))
    s1 = np.where(small, a, np.sin(a * th) / np.where(small, 1, np.sin(th)))
    q = q0 * s0[:, None] + q1 * s1[:, None]
    return q / np.linalg.norm(q, axis=1, keepdims=True)


@dataclass
class Trajectory:
    t: np.ndarray  # s
    p: np.ndarray  # n x 3
    q: np.ndarray  # n x 4 (w, x, y, z)

    @classmethod
    def from_csv(cls, path):
        a = np.loadtxt(path, delimiter=",", comments="#", ndmin=2)
        if a.shape[0] == 0:
            return cls(np.zeros(0), np.zeros((0, 3)), np.zeros((0, 4)))
        order = np.argsort(a[:, 0], kind="stable")
        a = a[order]
        return cls(a[:, 0] * 1e-9, a[:, 1:4], a[:, 4:8])

    def write_csv(self, path):
        with open(path, "w", newline="\n", encoding="utf-8") as f:
            f.write("#timestamp [ns],p_RS_R_x [m],p_RS_R_y [m],p_RS_R_z [m],q_RS_w [],q_RS_x [],q_RS_y [],q_RS_z []\n")
            for t, p, q in zip(self.t, self.p, self.q):
                f.write(f"{int(round(t * 1e9))}," + ",".join(f"{v:.9f}" for v in (*p, *q)) + "\n")

    @property
    def R(self):
        return quat_to_R(self.q)

    def interp(self, t):
        """Poses at times t (inside [t0, t1]); linear position, slerp orientation."""
        t = np.asarray(t, float)
        i = np.clip(np.searchsorted(self.t, t) - 1, 0, len(self.t) - 2)
        a = np.clip((t - self.t[i]) / np.maximum(self.t[i + 1] - self.t[i], 1e-12), 0, 1)
        p = self.p[i] + (self.p[i + 1] - self.p[i]) * a[:, None]
        return Trajectory(t, p, _slerp(self.q[i], self.q[i + 1], a))

    def path_length(self):
        return float(np.sum(np.linalg.norm(np.diff(self.p, axis=0), axis=1)))


def associate(est: Trajectory, gt: Trajectory, max_gap_s=0.1):
    """Pairs (est_i, gt at est_i's time) for estimates inside the ground truth's span, where the
    ground truth has no gap wider than max_gap_s around the estimate."""
    if len(est.t) == 0:
        return est, est
    m = (est.t >= gt.t[0]) & (est.t <= gt.t[-1])
    j = np.clip(np.searchsorted(gt.t, est.t), 1, len(gt.t) - 1)
    m &= (gt.t[j] - gt.t[j - 1]) <= max_gap_s
    e = Trajectory(est.t[m], est.p[m], est.q[m])
    return e, gt.interp(e.t)


def umeyama(src, dst, with_scale=False):
    """R, t, s minimizing |dst - (s R src + t)|^2."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    U, D, Vt = np.linalg.svd(xd.T @ xs / len(src))
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    s = float(np.trace(np.diag(D) @ S) / xs.var(0).sum()) if with_scale else 1.0
    return R, mu_d - s * R @ mu_s, s


def align_yaw(src, dst):
    """Rotation about z plus translation (4-DoF, what VIO can't observe: gravity fixes roll/pitch)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    a, b = src[:, :2] - mu_s[:2], dst[:, :2] - mu_d[:2]
    th = np.arctan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
    c, s = np.cos(th), np.sin(th)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return R, mu_d - R @ mu_s, 1.0


def _apply(est: Trajectory, R, t, s=1.0):
    return (s * (R @ est.p.T)).T + t, R @ est.R


def _stats(x):
    x = np.asarray(x, float)
    if x.size == 0:
        return None
    return {"rmse": float(np.sqrt(np.mean(x ** 2))), "mean": float(np.mean(x)), "median": float(np.median(x)),
            "p95": float(np.percentile(x, 95)), "max": float(np.max(x))}


def ate(est: Trajectory, gt: Trajectory) -> dict:
    """Absolute errors with no alignment (field frame), 4-DoF (yaw + translation) and SE(3)
    alignment. Orientation errors in degrees, positions in metres."""
    e, g = associate(est, gt)
    if len(e.t) < 3:
        return {"n": int(len(e.t))}
    out = {"n": int(len(e.t))}
    Rg = g.R
    for name, (R, t, s) in [("field", (np.eye(3), np.zeros(3), 1.0)), ("yaw_aligned", align_yaw(e.p, g.p)),
                            ("se3_aligned", umeyama(e.p, g.p))]:
        p, Re = _apply(e, R, t, s)
        dp = np.linalg.norm(p - g.p, axis=1)
        dr = np.degrees(R_angle(np.swapaxes(Rg, 1, 2) @ Re))
        out[name] = {"trans_m": _stats(dp), "rot_deg": _stats(dr)}
    dyaw = np.degrees(np.abs(np.angle(np.exp(1j * (yaw_of(e.R) - yaw_of(Rg))))))
    out["field"]["yaw_deg"] = _stats(dyaw)
    return out


def _rel(T_a_R, T_a_p, T_b_R, T_b_p):
    """Relative motion a -> b expressed in a."""
    Rab = np.swapaxes(T_a_R, 1, 2) @ T_b_R
    pab = np.einsum("nji,nj->ni", T_a_R, T_b_p - T_a_p)
    return Rab, pab


def rpe(est: Trajectory, gt: Trajectory, delta_m=(1.0,), delta_s=(1.0,)) -> dict:
    """Relative errors over pairs a fixed ground-truth distance or time apart. Translation error
    per pair in metres (and as % of the distance for distance deltas), rotation in degrees."""
    e, g = associate(est, gt)
    out = {}
    if len(e.t) < 3:
        return out
    Re, Rg = e.R, g.R
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(g.p, axis=0), axis=1))])
    for kind, deltas, axis in [("m", delta_m, dist), ("s", delta_s, e.t)]:
        for d in deltas:
            j = np.searchsorted(axis, axis + d)
            ok = j < len(axis)
            i, j = np.nonzero(ok)[0], j[ok]
            if kind == "s":
                good = (e.t[j] - e.t[i]) < d * 1.5
                i, j = i[good], j[good]
            if len(i) < 2:
                continue
            Rre, pre = _rel(Re[i], e.p[i], Re[j], e.p[j])
            Rrg, prg = _rel(Rg[i], g.p[i], Rg[j], g.p[j])
            dt = np.linalg.norm(pre - prg, axis=1)
            dr = np.degrees(R_angle(np.swapaxes(Rrg, 1, 2) @ Rre))
            rec = {"pairs": int(len(i)), "trans_m": _stats(dt), "rot_deg": _stats(dr)}
            if kind == "m":
                rec["trans_pct"] = _stats(100 * dt / np.maximum(dist[j] - dist[i], 1e-9))
            out[f"{d:g}{kind}"] = rec
    return out


def drift(est: Trajectory, gt: Trajectory) -> dict:
    """End-point drift after aligning the first estimate to ground truth, per metre travelled."""
    e, g = associate(est, gt)
    if len(e.t) < 3:
        return {}
    L = g.path_length()
    R0 = g.R[0] @ e.R[0].T
    p = (R0 @ (e.p - e.p[0]).T).T + g.p[0]
    end = float(np.linalg.norm(p[-1] - g.p[-1]))
    return {"path_m": L, "end_error_m": end, "pct_per_m": 100 * end / L if L > 0.5 else None}
