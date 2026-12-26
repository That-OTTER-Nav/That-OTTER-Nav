"""Bundle adjustment over a whole recording with the lenses among the unknowns.

Unknown: both lenses, the right camera's pose from the left one, every keyframe's pose, every
tracked point, every tag's pose, and what the gyro gets wrong. Measured: where tracked points and
tag corners appear in the images, how big the tags are and (optionally) where on the field, and
how far the gyro says the rig turned between keyframes.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import scipy.sparse as sp
from scipy.linalg import cho_factor, cho_solve
from scipy.spatial.transform import Rotation

from . import lens

# Unknowns shared by all frames
RIGHT = lens.N                 # the right lens
EXT = 2 * lens.N               # right from left: rotation (right perturbation), translation
G_MOUNT, G_BIAS, G_SCALE, G_TIME = EXT + 6, EXT + 9, EXT + 12, EXT + 15
NG = EXT + 16


def hat(v):
    v = np.asarray(v)
    z = np.zeros(v.shape[:-1])
    return np.stack([z, -v[..., 2], v[..., 1], v[..., 2], z, -v[..., 0], -v[..., 1], v[..., 0], z], -1).reshape(
        v.shape[:-1] + (3, 3))


def exp(w):
    return Rotation.from_rotvec(w).as_matrix()


def log(R):
    return Rotation.from_matrix(R).as_rotvec()


@dataclass
class Gyro:
    """Turn between keyframes i and i + 1 as measured, and how it changes with bias, scale error
    and time offset."""

    i: np.ndarray
    dR: np.ndarray      # (m, 3, 3)
    D_bias: np.ndarray  # (m, 3, 3)
    D_scale: np.ndarray
    D_time: np.ndarray  # (m, 3)
    sigma: float = 1e-3  # rad


def integrate_gyro(t, w, stamps, max_gap=0.05):
    """The gyro's turn between consecutive stamps. t (s), w (n, 3) rad/s."""
    out = [[], [], [], [], []]
    for i in range(len(stamps) - 1):
        a, b = stamps[i], stamps[i + 1]
        inside = (t > a) & (t < b)
        tt = np.concatenate([[a], t[inside], [b]])
        if a < t[0] or b > t[-1] or np.diff(tt).max() > max_gap:
            continue
        ww = np.column_stack([np.interp(tt, t, w[:, k]) for k in range(3)])
        dt = np.diff(tt)
        mid = 0.5 * (ww[1:] + ww[:-1])
        R, Db, Ds = np.eye(3), np.zeros((3, 3)), np.zeros((3, 3))
        for step, h, m in zip(exp(mid * dt[:, None]), dt, mid):
            R = R @ step
            Db = step.T @ Db + h * np.eye(3)
            Ds = step.T @ Ds + h * np.diag(m)
        for o, v in zip(out, (i, R, Db, Ds, ww[-1] - R.T @ ww[0])):
            o.append(v)
    return Gyro(np.array(out[0], int), *(np.array(o) for o in out[1:]))


@dataclass
class Problem:
    size: tuple                      # per camera: (w, h)
    lenses: np.ndarray               # (2, 10)
    ext: tuple                       # right from left: R, t
    R: np.ndarray                    # (n, 3, 3) world from left camera
    t: np.ndarray                    # (n, 3)
    X: np.ndarray                    # (L, 3) tracked points
    cam: np.ndarray                  # observations of them
    frame: np.ndarray
    lm: np.ndarray
    uv: np.ndarray
    sigma: float = 0.5               # px
    # Tags
    tag_R: np.ndarray = field(default_factory=lambda: np.zeros((0, 3, 3)))
    tag_t: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    tag_corners: np.ndarray = field(default_factory=lambda: np.zeros((4, 3)))  # on the tag, m
    tcam: np.ndarray = field(default_factory=lambda: np.zeros(0, int))
    tframe: np.ndarray = field(default_factory=lambda: np.zeros(0, int))
    ttag: np.ndarray = field(default_factory=lambda: np.zeros(0, int))
    tuv: np.ndarray = field(default_factory=lambda: np.zeros((0, 4, 2)))
    tag_sigma: float = 0.5
    layout: tuple | None = None      # (R, t) of the tags where the field drawing has them
    layout_sigma: tuple = (0.01, 0.01)  # rad, m
    # Gyro
    gyro: Gyro | None = None
    mount: np.ndarray = field(default_factory=lambda: np.eye(3))  # IMU from left camera
    gyro_x: np.ndarray = field(default_factory=lambda: np.zeros(7))  # bias, scale, time offset
    # What is known beforehand, as 1 sigma around where the solve starts
    lens_sigma: np.ndarray = field(default_factory=lambda: np.array(
        [0.1, 2e-4, 15, 15, 0.3, 0.3, 0.3, 0.3, 2e-3, 2e-3]))  # f as a fraction; pixels are square
    ext_sigma: tuple = (0.05, 0.005)  # rad, m
    mount_sigma: float = 0.05
    gyro_sigma: tuple = (0.02, 0.005, 0.02)  # rad/s, fraction, s


@dataclass
class Result:
    problem: Problem
    cov: np.ndarray        # of the shared unknowns (NG, NG)
    rms: float             # px, inlier points
    tag_rms: float
    inliers: float         # share of the point observations
    iterations: int
    cost: float
    used: np.ndarray       # observations that count

    def lens_cov(self, c):
        s = slice(c * lens.N, (c + 1) * lens.N)
        return self.cov[s, s]


def _coo(rows, cols, vals, shape):
    return sp.csr_matrix((vals.ravel(), (rows.ravel(), cols.ravel())), shape=shape)


def _blocks(row0, nr, col0, J):
    """Row and column indices for dense blocks J (n, nr, nc) at the given first rows and columns."""
    n, _, nc = J.shape
    r = np.broadcast_to((row0[:, None] + np.arange(nr))[:, :, None], (n, nr, nc))
    c = np.broadcast_to((col0[:, None] + np.arange(nc))[:, None, :], (n, nr, nc))
    return r, c, J


def _visual(P, X_w, cam, frame):
    """Projections of world points, one per observation, with their Jacobians."""
    R, t = P.R[frame], P.t[frame]
    pl = np.einsum("nji,nj->ni", R, X_w - t)
    Rt = np.swapaxes(R, 1, 2)
    n = len(cam)
    uv = np.empty((n, 2))
    J_lens, J_ext = np.empty((n, 2, lens.N)), np.zeros((n, 2, 6))
    J_pose, J_x = np.empty((n, 2, 6)), np.empty((n, 2, 3))
    z = np.empty(n)
    for c in (0, 1):
        m = cam == c
        if not m.any():
            continue
        p = pl[m]
        if c == 1:
            Re, te = P.ext
            q = p @ Re.T + te
        else:
            q = p
        uv[m], Jq, J_lens[m] = lens.project(P.lenses[c], q, True)
        z[m] = q[:, 2] / np.linalg.norm(q, axis=1)
        if c == 1:
            JR = Jq @ Re
            J_ext[m] = np.concatenate([-JR @ hat(p), Jq], 2)
            Jq = JR
        J_pose[m] = np.concatenate([Jq @ hat(p), -Jq @ Rt[m]], 2)
        J_x[m] = Jq @ Rt[m]
    return uv, z, J_lens, J_ext, J_pose, J_x


def _weights(r, sigma, k):
    """Square roots of Cauchy weights over sigma, for residual norms r."""
    return 1 / (sigma * np.sqrt(1 + (r / (k * sigma)) ** 2))


def _rho(r, sigma, k):
    return k * k * np.log1p((r / (k * sigma)) ** 2)


def _tag_points(P):
    X = np.einsum("nij,kj->nki", P.tag_R[P.ttag], P.tag_corners) + P.tag_t[P.ttag][:, None]
    return X.reshape(-1, 3), np.repeat(P.tcam, 4), np.repeat(P.tframe, 4), np.repeat(P.ttag, 4)


CAUCHY = 2.0
# Blur moves a tag's corners inward, all four alike, by a few tenths of a pixel. Trusted as much as
# they scatter, they bend the lens; at this they still give the scale.
TAG_FLOOR = 1.0  # px


def _gyro_residual(P):
    g = P.gyro
    b, s, td = P.gyro_x[:3], P.gyro_x[3:6], P.gyro_x[6]
    Rij = np.swapaxes(P.R[g.i], 1, 2) @ P.R[g.i + 1]
    A = P.mount @ Rij @ P.mount.T
    corr = np.einsum("nij,j->ni", g.D_bias, b) + np.einsum("nij,j->ni", g.D_scale, s) - g.D_time * td
    return log(exp(corr) @ np.swapaxes(g.dR, 1, 2) @ A), A, Rij


def _prior(P, P0):
    """Residuals of the shared unknowns against what was known beforehand; all but the rotations
    are linear in them."""
    r = np.zeros(NG)
    w = np.zeros(NG)
    for c in (0, 1):
        s = P.lens_sigma.copy()
        s[0] *= P0.lenses[c][0]
        i = slice(c * lens.N, (c + 1) * lens.N)
        r[i], w[i] = P.lenses[c] - P0.lenses[c], 1 / s
    r[EXT:EXT + 3], w[EXT:EXT + 3] = log(P0.ext[0].T @ P.ext[0]), 1 / P.ext_sigma[0]
    r[EXT + 3:EXT + 6], w[EXT + 3:EXT + 6] = P.ext[1] - P0.ext[1], 1 / P.ext_sigma[1]
    r[G_MOUNT:G_MOUNT + 3], w[G_MOUNT:G_MOUNT + 3] = log(P.mount @ P0.mount.T), 1 / P.mount_sigma
    r[G_BIAS:] = P.gyro_x
    w[G_BIAS:] = 1 / np.array([P.gyro_sigma[0]] * 3 + [P.gyro_sigma[1]] * 3 + [P.gyro_sigma[2]])
    return r, w


def _cost(P, P0, used):
    r, w = _prior(P, P0)
    c = np.sum((r * w) ** 2)
    if len(P.cam):
        uv, z, *_ = _visual(P, P.X[P.lm], P.cam, P.frame)
        e = np.linalg.norm(uv - P.uv, axis=1)
        c += _rho(e, P.sigma, CAUCHY)[used].sum()
    if len(P.tcam):
        X, cam, fr, _ = _tag_points(P)
        uv, *_ = _visual(P, X, cam, fr)
        c += _rho(np.linalg.norm(uv - P.tuv.reshape(-1, 2), axis=1), P.tag_sigma, CAUCHY).sum()
    if P.gyro is not None:
        c += _rho(np.linalg.norm(_gyro_residual(P)[0], axis=1), P.gyro.sigma, CAUCHY).sum()
    if P.layout is not None:
        c += np.sum((log(np.swapaxes(P.layout[0], 1, 2) @ P.tag_R) / P.layout_sigma[0]) ** 2)
        c += np.sum(((P.tag_t - P.layout[1]) / P.layout_sigma[1]) ** 2)
    return c


def _step(P, P0, used, lam, free, want_cov=False):
    n, m, L = len(P.R), len(P.tag_R), len(P.X)
    D = NG + 6 * n + 6 * m
    H = sp.csr_matrix((D, D))
    b = np.zeros(D)

    # Tracked points, eliminated
    S_sub = None
    if used.any():
        cam, fr, lm = P.cam[used], P.frame[used], P.lm[used]
        uv, _, Jl, Je, Jp, Jx = _visual(P, P.X[lm], cam, fr)
        r = uv - P.uv[used]
        w = _weights(np.linalg.norm(r, axis=1), P.sigma, CAUCHY)[:, None]
        k = len(cam)
        row = 2 * np.arange(k)
        W = w[:, None]
        parts = [_blocks(row, 2, cam * lens.N, Jl * W), _blocks(row, 2, np.full(k, EXT), Je * W),
                 _blocks(row, 2, NG + 6 * fr, Jp * W)]
        A = _coo(*(np.concatenate([p[i].ravel() for p in parts]) for i in range(3)), (2 * k, D))
        B = _coo(*_blocks(row, 2, 3 * lm, Jx * W), (2 * k, 3 * L))
        rw = (r * w).ravel()
        H = H + A.T @ A
        b += A.T @ rw
        # The points' own 3 x 3 blocks
        V = np.zeros((L, 3, 3))
        JW = Jx * W
        np.add.at(V, lm, np.swapaxes(JW, 1, 2) @ JW)
        V += np.eye(3) * (1e-9 + lam * np.einsum("nii->n", V)[:, None, None] / 3)
        Vi = np.linalg.inv(V)
        Vis = sp.bsr_matrix((Vi, np.arange(L), np.arange(L + 1)), shape=(3 * L, 3 * L)).tocsr()
        E = (A.T @ B).tocsr()
        bx = B.T @ rw
        EV = E @ Vis
        H = H - EV @ E.T
        b -= EV @ bx
        S_sub = (E, Vi, bx)
        rows = (A, B, rw, lm)
    H = H.toarray()

    if len(P.tcam):
        X, cam, fr, tg = _tag_points(P)
        uv, _, Jl, Je, Jp, Jx = _visual(P, X, cam, fr)
        r = uv - P.tuv.reshape(-1, 2)
        w = _weights(np.linalg.norm(r, axis=1), P.tag_sigma, CAUCHY)[:, None]
        c = np.tile(P.tag_corners, (len(P.tcam), 1))
        Jt = np.concatenate([-Jx @ P.tag_R[tg] @ hat(c), Jx], 2)
        k = len(cam)
        row, W = 2 * np.arange(k), w[:, None]
        parts = [_blocks(row, 2, cam * lens.N, Jl * W), _blocks(row, 2, np.full(k, EXT), Je * W),
                 _blocks(row, 2, NG + 6 * fr, Jp * W), _blocks(row, 2, NG + 6 * n + 6 * tg, Jt * W)]
        A = _coo(*(np.concatenate([p[i].ravel() for p in parts]) for i in range(3)), (2 * k, D))
        H += (A.T @ A).toarray()
        b += A.T @ (r * w).ravel()
        if P.layout is not None:
            i0 = NG + 6 * n + 6 * np.arange(m)
            s = 1 / np.array([P.layout_sigma[0]] * 3 + [P.layout_sigma[1]] * 3)
            e = np.concatenate([log(np.swapaxes(P.layout[0], 1, 2) @ P.tag_R), P.tag_t - P.layout[1]], 1)
            for j in range(6):
                H[i0 + j, i0 + j] += s[j] ** 2
                b[i0 + j] += s[j] ** 2 * e[:, j]

    if P.gyro is not None and len(P.gyro.i):
        g = P.gyro
        r, Am, Rij = _gyro_residual(P)
        k = len(r)
        w = _weights(np.linalg.norm(r, axis=1), g.sigma, CAUCHY)[:, None]
        M = np.broadcast_to(P.mount, (k, 3, 3))
        Jm = np.swapaxes(Am, 1, 2) - np.eye(3)
        Jg = np.concatenate([Jm, g.D_bias, g.D_scale, -g.D_time[:, :, None]], 2)
        row, W = 3 * np.arange(k), w[:, None]
        parts = [_blocks(row, 3, np.full(k, G_MOUNT), Jg * W),
                 _blocks(row, 3, NG + 6 * g.i, (-M @ np.swapaxes(Rij, 1, 2)) * W),
                 _blocks(row, 3, NG + 6 * (g.i + 1), M * W)]
        A = _coo(*(np.concatenate([p[i].ravel() for p in parts]) for i in range(3)), (3 * k, D))
        H += (A.T @ A).toarray()
        b += A.T @ (r * w).ravel()

    r, w = _prior(P, P0)
    d = np.arange(NG)
    H[d, d] += w * w
    e = np.arange(NG, D)
    H[e, e] += 1e-4  # a keyframe that saw nothing stays where it is (100 m, 100 rad)
    b[:NG] += w * w * r
    keep = np.ones(D, bool)
    keep[:NG] = free
    if P.layout is None:
        keep[NG:NG + 6] = False  # the first keyframe is the world's origin
    H, b = H[np.ix_(keep, keep)], b[keep]
    if want_cov:
        F = cho_factor(H + 1e-12 * np.eye(len(H)))
        ng = int(free.sum())
        I = np.zeros((len(H), ng))
        I[:ng, :ng] = np.eye(ng)
        Y = cho_solve(F, I)
        cov = np.zeros((NG, NG))
        cov[np.ix_(free, free)] = Y[:ng]
        if S_sub is None:
            return cov
        # A track's errors go together (it drifts off the point it started on), so the inverse of
        # the normal equations is too sure of itself. Instead: how much each track as a whole pulls
        # on the answer, squared and summed.
        A, B, rw, lm = rows
        E, Vi, _ = S_sub
        full = np.zeros((D, ng))
        full[keep] = Y
        by_point = np.einsum("nij,njk->nik", Vi, (E.T @ full).reshape(L, 3, ng)).reshape(3 * L, ng)
        pull = (A @ full - B @ by_point) * rw[:, None]
        per = np.zeros((L, ng))
        np.add.at(per, np.repeat(lm, 2), pull)
        known = full[:NG] * w[:, None]
        cov[np.ix_(free, free)] = per.T @ per + known.T @ known
        return cov
    H[np.diag_indices_from(H)] *= 1 + lam
    x = np.zeros(D)
    x[keep] = -cho_solve(cho_factor(H + 1e-12 * np.eye(len(H))), b)
    dX = np.zeros((L, 3))
    if S_sub:
        E, Vi, bx = S_sub
        dX = -np.einsum("nij,nj->ni", Vi, (bx + E.T @ x).reshape(-1, 3))
    return x, dX


def _apply(P, x, dX):
    from dataclasses import replace

    n, m = len(P.R), len(P.tag_R)
    g, f, tg = x[:NG], x[NG:NG + 6 * n].reshape(-1, 6), x[NG + 6 * n:].reshape(-1, 6)
    return replace(
        P,
        lenses=P.lenses + g[:EXT].reshape(2, lens.N),
        ext=(P.ext[0] @ exp(g[EXT:EXT + 3]), P.ext[1] + g[EXT + 3:EXT + 6]),
        R=P.R @ exp(f[:, :3]), t=P.t + f[:, 3:], X=P.X + dX,
        tag_R=P.tag_R @ exp(tg[:, :3]) if m else P.tag_R, tag_t=P.tag_t + tg[:, 3:],
        mount=exp(g[G_MOUNT:G_MOUNT + 3]) @ P.mount, gyro_x=P.gyro_x + g[G_BIAS:])


def _mad_sigma(r):
    """1 sigma per axis from 2D residual norms, whatever their outliers."""
    return float(np.median(r) / 1.1774)


def optimize(P, P0, used, free, max_iter=30, tol=1e-5, verbose=False):
    lam, cost = 1e-4, _cost(P, P0, used)
    it = 0
    for it in range(1, max_iter + 1):
        for _ in range(8):
            try:
                x, dX = _step(P, P0, used, lam, free)
                Q = _apply(P, x, dX)
                c = _cost(Q, P0, used)
            except (np.linalg.LinAlgError, ValueError):
                c = np.inf
            if np.isfinite(c) and c < cost:
                break
            lam = max(lam * 10, 1e-6)
        else:
            break
        gain = (cost - c) / cost
        P, cost = Q, c
        lam = max(lam / 5, 1e-9)
        if verbose:
            print(f"  {it:2d} cost {cost:12.1f} lam {lam:.0e} f {P.lenses[0][0]:.2f} {P.lenses[1][0]:.2f}")
        if gain < tol:
            break
    return P, cost, it


def solve(P0, fix_lens=False, use_gyro=True, verbose=False, max_iter=40, prior=None, start_sigma=3.0):
    """Refines a problem from its starting values; `prior` holds what was known beforehand, if that
    isn't the start. Rejects wrong tracks as it goes: loosely while
    the lenses are still wrong, tightly at the end."""
    from dataclasses import replace

    P = P0 if use_gyro else replace(P0, gyro=None)
    free = np.ones(NG, bool)
    if fix_lens:
        free[:EXT] = False
    if P.gyro is None:
        free[G_MOUNT:] = False
    P0 = prior or P0
    total = 0
    cost = np.nan
    used = np.zeros(len(P.cam), bool)
    # Lens terms join as the fit gets better: focal length first bends everything else otherwise
    for sigma0, gate in ((start_sigma, 12.0), (start_sigma / 2, 6.0), (None, 4.0), (None, 4.0)):
        uv, z, *_ = _visual(P, P.X[P.lm], P.cam, P.frame)
        e = np.linalg.norm(uv - P.uv, axis=1)
        if sigma0 is None:
            s = max(0.03, _mad_sigma(e[used]))
            P = replace(P, sigma=s)
            if len(P.tcam):
                X, cam, fr, _ = _tag_points(P)
                te = np.linalg.norm(_visual(P, X, cam, fr)[0] - P.tuv.reshape(-1, 2), axis=1)
                P = replace(P, tag_sigma=max(TAG_FLOOR, _mad_sigma(te)))
            if P.gyro is not None:
                ge = np.linalg.norm(_gyro_residual(P)[0], axis=1)
                P = replace(P, gyro=replace(P.gyro, sigma=max(1e-4, float(np.median(ge)) / 1.54)))
        else:
            P = replace(P, sigma=sigma0, tag_sigma=sigma0)
        used = (e < gate * P.sigma) & (z > 0.05)
        # A point needs views from at least two places
        count = np.bincount(P.lm[used], minlength=len(P.X))
        used &= count[P.lm] >= 3
        P, cost, it = optimize(P, P0, used, free, max_iter, verbose=verbose)
        total += it
    uv, z, *_ = _visual(P, P.X[P.lm], P.cam, P.frame)
    e = np.linalg.norm(uv - P.uv, axis=1)[used]
    tag_rms = np.nan
    if len(P.tcam):
        X, cam, fr, _ = _tag_points(P)
        te = np.linalg.norm(_visual(P, X, cam, fr)[0] - P.tuv.reshape(-1, 2), axis=1)
        tag_rms = float(np.sqrt(np.mean(np.minimum(te, 5) ** 2)))
    # Points almost at infinity make the normal equations hard to eliminate exactly
    for lam in (0.0, 1e-7, 1e-6, 1e-5, 1e-4):
        try:
            cov = _step(P, P0, used, lam, free, want_cov=True)
            break
        except np.linalg.LinAlgError:
            cov = np.full((NG, NG), np.nan)
    return Result(P, cov, float(np.sqrt(np.mean(e**2))), tag_rms, float(used.mean()) if len(used) else 0.0, total,
                  float(cost), used)


def predicted_error(result, c, samples=40, seed=0):
    """What the solver itself thinks the lens is off by: the same measure as lens.compare, over
    lenses drawn from its covariance."""
    P = result.problem
    rng = np.random.default_rng(seed)
    C = result.lens_cov(c)
    if not np.isfinite(C).all():
        return np.full(1, np.inf)
    v, U = np.linalg.eigh(0.5 * (C + C.T))
    L = U * np.sqrt(np.maximum(v, 0))
    out = [lens.compare(P.lenses[c] + L @ rng.standard_normal(lens.N), P.lenses[c], P.size[c])[0] for _ in range(samples)]
    return np.sqrt(np.mean(np.square(out), axis=0))
