"""Every sighting of a point measured against one picture of it.

Following a corner from frame to frame lets it creep: the patch stretches as the robot nears it,
each step's small error adds to the last, and the creep follows the motion, so it doesn't average
out; it bends the lens. After a first solve the geometry says how the point's patch in its middle
keyframe should look in every other image, lens distortion included. That warped patch is matched
there directly, so no error carries over.
"""

from __future__ import annotations

import hashlib
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

from . import lens

HALF = 7
MAX_SHIFT = 2.5   # px from where the tracker had it
MIN_MATCH = 0.92  # correlation


def _sample(img, x, y):
    n, k = x.shape
    rows = 8000  # cv2.remap's limit is 32767
    out = [cv2.remap(img, x[i:i + rows].astype(np.float32), y[i:i + rows].astype(np.float32), cv2.INTER_CUBIC,
                     borderMode=cv2.BORDER_REPLICATE) for i in range(0, n, rows)]
    return np.concatenate(out) if out else np.zeros((0, k), np.float32)


def _camera_pose(P, cam, frame):
    """World from camera, per observation."""
    R, t = P.R[frame], P.t[frame]
    Re, te = P.ext
    R1 = R @ Re.T
    right = (cam == 1)[:, None]
    return np.where(right[:, :, None], R1, R), np.where(right, t - np.einsum("nij,j->ni", R1, te), t)


def _rays(P, cam, uv):
    out = np.empty((len(uv), 3))
    for c in (0, 1):
        out[cam == c] = lens.unproject(P.lenses[c], uv[cam == c])
    return out


def _pixels(P, cam, pts):
    out = np.empty((len(pts), 2))
    for c in (0, 1):
        out[cam == c] = lens.project(P.lenses[c], pts[cam == c])
    return out


def _warp(P, ref, step=3.0):
    """How a pixel step in each observation's image moves in the image of its point's reference: 2 x 2,
    for a patch that faces the reference camera."""
    X = P.X[P.lm]
    R, t = _camera_pose(P, P.cam, P.frame)
    rr = ref[P.lm]
    Rr, tr = R[rr], t[rr]
    n = X - tr
    n /= np.linalg.norm(n, axis=1)[:, None]
    here = _pixels(P, P.cam, np.einsum("nji,nj->ni", R, X - t))
    A = np.empty((len(X), 2, 2))
    for a in (0, 1):
        ends = []
        for s in (step, -step):
            uv = here.copy()
            uv[:, a] += s
            d = np.einsum("nij,nj->ni", R, _rays(P, P.cam, uv))
            k = np.sum((X - t) * n, 1) / np.sum(d * n, 1)
            ends.append(_pixels(P, P.cam[rr], np.einsum("nji,nj->ni", Rr, t + d * k[:, None] - tr)))
        A[:, :, a] = (ends[0] - ends[1]) / (2 * step)
    return A


def realign(ds, keys, P, used, log=print):
    """The problem with its observations measured again; those that don't match are dropped."""
    h = hashlib.md5(Path(__file__).read_bytes())
    for a in (P.uv, P.lenses, P.t, used, keys):
        h.update(np.ascontiguousarray(a).tobytes())
    cache = Path(__file__).parents[1] / "results/tracks" / f"re_{h.hexdigest()[:16]}.npz"
    if cache.exists():
        z = np.load(cache)
        uv, ok = z["uv"], z["ok"]
    else:
        uv, ok = _match(ds, keys, P, used)
        cache.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(cache, uv=uv, ok=ok)
    moved = np.linalg.norm(uv - P.uv, axis=1)[ok]
    n = np.bincount(P.lm[ok], minlength=len(P.X))
    ok &= n[P.lm] >= 4
    ids, lm = np.unique(P.lm[ok], return_inverse=True)
    log(f"  realigned: {100 * ok.mean():.0f}% of sightings kept, moved {np.median(moved):.2f} px (median), {np.percentile(moved, 95):.2f} (p95)")
    return replace(P, X=P.X[ids], cam=P.cam[ok], frame=P.frame[ok], lm=lm, uv=uv[ok])


def _match(ds, keys, P, used):
    N = len(P.cam)
    # The reference: the left camera's middle sighting among those the solve believed
    ref = np.full(len(P.X), -1)
    k = np.flatnonzero(used & (P.cam == 0))
    k = k[np.lexsort((P.frame[k], P.lm[k]))]
    ids, first, count = np.unique(P.lm[k], return_index=True, return_counts=True)
    ref[ids] = k[first + count // 2]
    ok = ref[P.lm] >= 0
    A = _warp(P, np.maximum(ref, 0))
    det = np.abs(np.linalg.det(A))
    ok &= (det > 0.25) & (det < 4)  # seen at a very different size: another picture altogether

    g = np.arange(-HALF, HALF + 1, dtype=float)
    dx, dy = (a.ravel() for a in np.meshgrid(g, g))
    w = np.exp(-(dx**2 + dy**2) / (2 * (HALF / 1.8) ** 2))
    images = {}
    for f, s in enumerate(keys):
        for c in (0, 1):
            images[c, f] = cv2.GaussianBlur(ds.image(c, s), (0, 0), 0.6).astype(np.float32)
    # The reference patch as this image would show it, with a rim for its slope
    r = ref[P.lm]
    T, Tx, Ty = (np.zeros((N, len(dx)), np.float32) for _ in range(3))
    where = {}
    for i in np.flatnonzero(ok):
        where.setdefault(P.frame[r[i]], []).append(i)
    for f, i in where.items():
        i = np.array(i)
        base = P.uv[r[i]]
        at = lambda ex, ey: _sample(images[0, f], base[:, :1] + A[i, 0, 0, None] * (dx + ex) + A[i, 0, 1, None] * (dy + ey),
                                    base[:, 1:] + A[i, 1, 0, None] * (dx + ex) + A[i, 1, 1, None] * (dy + ey))
        T[i] = at(0, 0)
        Tx[i] = at(0.5, 0) - at(-0.5, 0)
        Ty[i] = at(0, 0.5) - at(0, -0.5)
    mean = lambda a: (a @ w / w.sum())[:, None]
    T0 = T - mean(T)
    uv = P.uv.copy()
    score = np.zeros(N)
    for key, img in images.items():
        i = np.flatnonzero(ok & (P.cam == key[0]) & (P.frame == key[1]))
        if not len(i):
            continue
        gx, gy, t0 = Tx[i], Ty[i], T0[i]
        gx, gy = gx - mean(gx), gy - mean(gy)
        H = np.stack([(gx * gx) @ w, (gx * gy) @ w, (gx * gy) @ w, (gy * gy) @ w], 1).reshape(-1, 2, 2)
        H += np.eye(2) * 1e-3
        Hi = np.linalg.inv(H)
        tt = (t0 * t0) @ w
        p = uv[i].copy()
        for _ in range(12):
            I = _sample(img, p[:, :1] + dx, p[:, 1:] + dy)
            I = I - mean(I)
            gain = ((I * t0) @ w / np.maximum(tt, 1e-6))[:, None]
            e = I / np.where(np.abs(gain) < 0.2, 0.2, gain) - t0
            d = -np.einsum("nij,nj->ni", Hi, np.stack([(e * gx) @ w, (e * gy) @ w], 1))
            p += np.clip(d, -1, 1)
            if np.abs(d).max() < 0.003:
                break
        I = _sample(img, p[:, :1] + dx, p[:, 1:] + dy)
        I = I - mean(I)
        score[i] = ((I * t0) @ w) / np.sqrt(np.maximum(((I * I) @ w) * tt, 1e-6))
        uv[i] = p
    size = np.array(P.size)[P.cam]
    ok &= (score > MIN_MATCH) & (np.linalg.norm(uv - P.uv, axis=1) < MAX_SHIFT)
    ok &= (uv > 3).all(1) & (uv < size - 4).all(1)
    return uv, ok
