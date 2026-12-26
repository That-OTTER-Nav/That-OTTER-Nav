"""The lens model the solver works in, and how far two calibrations are apart.

Kannala-Brandt: the image radius is an odd polynomial of the ray's angle, plus OpenCV's tangential
terms. It fits rectilinear to fisheye lenses with the same few well-behaved parameters, where
OpenCV's rational model has directions that change nothing. `to_opencv` gives PhotonVision's 8
coefficients.

Parameters: f, aspect (fy = f (1 + aspect)), cx, cy, k1..k4, p1, p2. Pixel centers are integers,
as in OpenCV.
"""

from __future__ import annotations

import cv2
import numpy as np
from scipy.optimize import least_squares

N = 10
F, ASPECT, CX, CY, K1, K2, K3, K4, P1, P2 = range(N)


def project(p, pts, jac=False):
    """Pixels of points in the camera's frame (n, 3); with jac, also d/d point (n, 2, 3) and
    d/d parameters (n, 2, 10)."""
    f, asp, cx, cy = p[:4]
    k = p[4:8]
    p1, p2 = p[8:]
    x, y, z = pts.T
    r = np.sqrt(x * x + y * y) + 1e-12
    th = np.arctan2(r, z)
    t2 = th * th
    d = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))
    s = d / r
    a, b = s * x, s * y
    q = a * a + b * b
    u = a + 2 * p1 * a * b + p2 * (q + 2 * a * a)
    v = b + p1 * (q + 2 * b * b) + 2 * p2 * a * b
    fy = f * (1 + asp)
    uv = np.stack([f * u + cx, fy * v + cy], 1)
    if not jac:
        return uv
    n = len(x)
    # (u, v) by (a, b)
    T = np.empty((n, 2, 2))
    T[:, 0, 0] = 1 + 2 * p1 * b + 6 * p2 * a
    T[:, 0, 1] = 2 * p1 * a + 2 * p2 * b
    T[:, 1, 0] = 2 * p1 * a + 2 * p2 * b
    T[:, 1, 1] = 1 + 6 * p1 * b + 2 * p2 * a
    T[:, 0] *= f
    T[:, 1] *= fy
    dd = 1 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])))
    rho2 = r * r + z * z
    ux, uy = x / r, y / r
    dth = np.stack([ux * z / rho2, uy * z / rho2, -r / rho2], 1)
    dr = np.stack([ux, uy, np.zeros(n)], 1)
    ds = (dd[:, None] * dth - s[:, None] * dr) / r[:, None]
    A = np.empty((n, 2, 3))
    A[:, 0] = x[:, None] * ds
    A[:, 1] = y[:, None] * ds
    A[:, 0, 0] += s
    A[:, 1, 1] += s
    J = np.zeros((n, 2, N))
    J[:, 0, F], J[:, 1, F] = u, (1 + asp) * v
    J[:, 1, ASPECT] = f * v
    J[:, 0, CX] = J[:, 1, CY] = 1
    e = np.stack([ux, uy], 1)
    Te = np.einsum("nij,nj->ni", T, e)
    tk = th * t2
    for i in range(4):
        J[:, :, K1 + i] = Te * tk[:, None]
        tk = tk * t2
    J[:, 0, P1], J[:, 1, P1] = f * 2 * a * b, fy * (q + 2 * b * b)
    J[:, 0, P2], J[:, 1, P2] = f * (q + 2 * a * a), fy * 2 * a * b
    return uv, T @ A, J


def unproject(p, uv):
    """Unit rays of pixels."""
    f, asp, cx, cy = p[:4]
    k, p1, p2 = p[4:8], p[8], p[9]
    u, v = (uv[:, 0] - cx) / f, (uv[:, 1] - cy) / (f * (1 + asp))
    u, v = np.clip(u, -4, 4), np.clip(v, -4, 4)  # far outside any image the tangential terms run away
    a, b = u.copy(), v.copy()
    for _ in range(12):
        q = a * a + b * b
        a, b = u - 2 * p1 * a * b - p2 * (q + 2 * a * a), v - p1 * (q + 2 * b * b) - 2 * p2 * a * b
    d = np.sqrt(a * a + b * b)
    th = np.minimum(d, 1.5)
    for _ in range(30):
        t2 = th * th
        g = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3])))) - d
        dg = 1 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])))
        th = np.clip(th - g / np.where(np.abs(dg) < 0.1, 0.1, dg), 0, 1.57)
    s = np.sin(th) / np.maximum(d, 1e-12)
    ray = np.stack([a * s, b * s, np.cos(th)], 1)
    ray[d < 1e-9] = (0, 0, 1)
    return ray


def grid(size, step=40):
    w, h = size
    u, v = np.meshgrid(np.linspace(0, w - 1, max(2, w // step)), np.linspace(0, h - 1, max(2, h // step)))
    return np.stack([u.ravel(), v.ravel()], 1)


def from_opencv(K, dist, size):
    """This model fitted to an OpenCV calibration over the image; returns (parameters, max error px)."""
    uv = grid(size, 32)
    crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-12)
    n = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, dist, R=None, P=None, criteria=crit).reshape(-1, 2)
    rays = np.column_stack([n, np.ones(len(n))])
    p0 = np.array([K[0, 0], K[1, 1] / K[0, 0] - 1, K[0, 2], K[1, 2], 0, 0, 0, 0, 0, 0.0])

    def res(p):
        return (project(p, rays) - uv).ravel()

    def jac(p):
        return project(p, rays, True)[2].reshape(-1, N)

    s = least_squares(res, p0, jac, x_scale="jac", method="lm")
    if np.abs(s.fun).max() > 0.1:
        # Some published models curl over in the corners, where no board was seen: don't let those
        # few pixels bend the rest
        s = least_squares(res, s.x, jac, x_scale="jac", loss="cauchy", f_scale=0.03, max_nfev=300)
    return s.x, float(np.abs(s.fun).max())


def to_opencv(p, size):
    """(K, 8 coefficients, max error px) of the OpenCV rational model nearest to these parameters."""
    uv = grid(size, 32)
    rays = unproject(p, uv)
    n = rays[:, :2] / rays[:, 2:]
    z = np.zeros(3)
    pts = np.column_stack([n, np.ones(len(n))])

    def unpack(q):
        return np.array([[q[0], 0, q[2]], [0, q[1], q[3]], [0, 0, 1]]), q[4:]

    def res(q):
        K, d = unpack(q)
        return np.concatenate([(cv2.projectPoints(pts, z, z, K, d)[0].reshape(-1, 2) - uv).ravel(), 1e-5 * (q[4:] - q0[4:])])

    # The radial part is linear in the coefficients
    q0 = np.zeros(12)
    q0[:4] = p[F], p[F] * (1 + p[ASPECT]), p[CX], p[CY]
    th = np.linspace(1e-3, np.arccos(rays[:, 2].min()), 400)
    ru, t2 = np.tan(th), th * th
    rd = th * (1 + t2 * (p[K1] + t2 * (p[K2] + t2 * (p[K3] + t2 * p[K4]))))
    A = np.column_stack([ru**3, ru**5, ru**7, -rd * ru**2, -rd * ru**4, -rd * ru**6])
    k = np.linalg.lstsq(A, rd - ru, rcond=None)[0]
    q0[4:] = k[0], k[1], p[P1], p[P2], k[2], k[3], k[4], k[5]
    s = least_squares(res, q0, x_scale="jac", max_nfev=200)
    K, d = unpack(s.x)
    return K, d, float(np.abs(s.fun[:-8]).max())


def exp_so3(w):
    return cv2.Rodrigues(np.asarray(w, float))[0]


def compare(p_est, p_true, size, uv=None):
    """How far off a calibration puts what the camera sees, in pixels at each of `uv` (default: a
    grid over the image), after the rotation that hides the most of it. A turned camera is a
    mounting error, not a lens error, and the extrinsics absorb it."""
    uv = grid(size) if uv is None else uv
    rays = unproject(p_true, uv)
    R = np.eye(3)
    for _ in range(8):
        r = rays @ R.T
        q, Jp, _ = project(p_est, r, True)
        e = q - uv
        w = 1 / np.maximum(1, np.linalg.norm(e, axis=1) / 2)  # not led by a few bad corners
        H = np.stack([np.zeros(len(r)), r[:, 2], -r[:, 1], -r[:, 2], np.zeros(len(r)), r[:, 0],
                      r[:, 1], -r[:, 0], np.zeros(len(r))], 1).reshape(-1, 3, 3)  # -hat(r)
        J = (Jp @ H).reshape(-1, 3) * np.repeat(w, 2)[:, None]
        R = exp_so3(-np.linalg.lstsq(J, e.ravel() * np.repeat(w, 2), rcond=None)[0]) @ R
    e = project(p_est, rays @ R.T) - uv
    return np.linalg.norm(e, axis=1), R


def summary(err):
    return {"rms": float(np.sqrt(np.mean(err**2))), "p95": float(np.percentile(err, 95)), "max": float(err.max())}
