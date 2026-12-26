"""The baseline: PhotonVision's ChArUco calibration, on rendered board images.

python -m selfcal.charuco: a person shows an 8 x 8 board (1 in squares) at various places and
angles; the images get the simulated lens's distortion, blur, gamma and noise. Corners come from
OpenCV's CharucoDetector. OpenCV's calibration starts the solve; the final one also finds the
board's bend along x and y, as mrcal does for PhotonVision. `flat` is the result without that.
"""

from __future__ import annotations

import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np

from . import lens

SQUARES, SQUARE, MARKER = 8, 0.0254, 0.01905
PX = 64  # board texture, pixels per square


def presets():
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "sim"))
    from frcsim import optics

    out = {}
    for deg, name in (("70", "standard_70"), ("100", "wide_100"), ("120", "fisheye_120")):
        c = optics.load_presets()["lenses"][name]
        f, d, _ = optics.fit_lens(optics.Lens.from_config(c), 1280, 800)
        K = np.array([[f, 0, 639.5], [0, f, 399.5], [0, 0, 1]])
        out[deg] = lens.from_opencv(K, d, (1280, 800))[0], c["blur_px"]
    return out


def render(tex, p, size, R, t, bow, blur, rng):
    """The board as the camera sees it, 8 bit."""
    w, h = size
    acc = np.zeros((h, w), np.float32)
    ss = 2
    for i in range(ss):
        for j in range(ss):
            u, v = np.meshgrid(np.arange(w) + (i + 0.5) / ss - 0.5, np.arange(h) + (j + 0.5) / ss - 0.5)
            rays = RAYS.setdefault((tuple(p), i, j), None)
            if rays is None:
                rays = RAYS[(tuple(p), i, j)] = lens.unproject(p, np.stack([u.ravel(), v.ravel()], 1))
            d, o = rays @ R, -R.T @ t  # in the board's frame
            z = 0.0
            for _ in range(3):  # a bowed board: z = bow (1 - (2 x / side)^2)
                s = (z - o[2]) / d[:, 2]
                x, y = o[0] + s * d[:, 0], o[1] + s * d[:, 1]
                z = bow * (1 - np.clip(2 * x / (SQUARES * SQUARE), -1.2, 1.2) ** 2)
            hit = s > 0
            k = PX / SQUARE
            mx = np.where(hit, (x + SQUARES * SQUARE / 2) * k + PX - 0.5, -1e4).reshape(h, w).astype(np.float32)
            my = np.where(hit, (y + SQUARES * SQUARE / 2) * k + PX - 0.5, -1e4).reshape(h, w).astype(np.float32)
            acc += cv2.remap(tex, mx, my, cv2.INTER_LINEAR, borderValue=0.18)
    acc /= ss * ss
    a, b = cv2.GaussianBlur(acc, (0, 0), blur[0]), cv2.GaussianBlur(acc, (0, 0), blur[1])
    yy, xx = np.mgrid[0:h, 0:w]
    r = (np.hypot(xx - w / 2, yy - h / 2) / np.hypot(w / 2, h / 2)).astype(np.float32) ** 2
    e = np.maximum(0, (a * (1 - r) + b * r) * 0.8 * 8000)
    e = e + rng.normal(0, 1, e.shape) * np.sqrt(e + 9)
    return (255 * np.clip(e / 8000, 0, 1) ** (1 / 2.2) + 0.5).astype(np.uint8)


RAYS = {}


def refine(p0, obj, img, rv, tv):
    """Lens, board poses and board bend together (mrcal's calobject_warp)."""
    from scipy.optimize import least_squares
    from scipy.sparse import lil_matrix

    half = SQUARES * SQUARE / 2
    n = [len(o) for o in obj]
    O, I = np.concatenate(obj).astype(float), np.concatenate(img).reshape(-1, 2).astype(float)
    k = np.repeat(np.arange(len(obj)), n)
    b = np.stack([1 - (O[:, 0] / half - 1) ** 2, 1 - (O[:, 1] / half - 1) ** 2], 1)

    def res(x):
        R = np.array([cv2.Rodrigues(r)[0] for r in x[12:].reshape(-1, 6)[:, :3]])
        X = O + np.outer(b @ x[10:12], [0, 0, 1])
        return (lens.project(x[:10], np.einsum("nij,nj->ni", R[k], X) + x[12:].reshape(-1, 6)[k, 3:]) - I).ravel()

    S = lil_matrix((2 * len(O), 12 + 6 * len(obj)), dtype=int)
    S[:, :12] = 1
    for i in range(len(obj)):
        rows = np.flatnonzero(np.repeat(k == i, 2))
        S[rows[0]:rows[-1] + 1, 12 + 6 * i:18 + 6 * i] = 1
    x0 = np.concatenate([p0, [0, 0], np.hstack([np.array(rv).reshape(-1, 3), np.array(tv).reshape(-1, 3)]).ravel()])
    s = least_squares(res, x0, jac_sparsity=S, x_scale="jac", loss="soft_l1", f_scale=0.3, max_nfev=100)
    return s.x[:10], s.x[10:12]


def calibrate(kind, seed, views=25, bow=0.0):
    rng = np.random.default_rng(seed)
    size = (1280, 800)
    p, blur = presets()[kind]
    board = cv2.aruco.CharucoBoard((SQUARES, SQUARES), SQUARE, MARKER, cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000))
    tex = board.generateImage(((SQUARES + 2) * PX,) * 2, None, PX).astype(np.float32) / 255 * 0.8 + 0.04
    det = cv2.aruco.CharucoDetector(board)
    grid3 = board.getChessboardCorners()
    obj, img = [], []
    for k in range(views * 3):
        if len(obj) == views:
            break
        # Aim the board at a place in the image, near enough to fill a third to two thirds of its height
        uv = np.array([[rng.uniform(0.12, 0.88) * size[0], rng.uniform(0.15, 0.85) * size[1]]])
        ray = lens.unproject(p, uv)[0]
        dist = SQUARES * SQUARE * p[0] / (rng.uniform(0.35, 0.75) * size[1])
        zb = -ray  # face the camera, then tilt it up to 40 degrees
        xb = np.cross([0, -1.0, 0], zb)
        xb /= np.linalg.norm(xb)
        R = np.stack([xb, np.cross(zb, xb), zb], 1)
        R = R @ cv2.Rodrigues(np.radians(rng.uniform(-40, 40, 3) * [1, 1, 0.5]))[0] @ np.diag([1, -1, -1.0])
        c, ids, _, _ = det.detectBoard(render(tex, p, size, R, ray * dist, bow, blur, rng))
        if ids is None or len(ids) < 12:
            continue
        obj.append(grid3[ids.ravel()].astype(np.float32)), img.append(c.reshape(-1, 1, 2).astype(np.float32))
    K0 = np.array([[p[0] * 1.1, 0, 639.5], [0, p[0] * 1.1, 399.5], [0, 0, 1]])
    rms, K, d, rv, tv = cv2.calibrateCamera(obj, img, size, K0, np.zeros(8), flags=cv2.CALIB_RATIONAL_MODEL | cv2.CALIB_USE_INTRINSIC_GUESS)
    q0, fit = lens.from_opencv(K, d.ravel()[:8], size)
    q, warp = refine(q0, obj, img, rv, tv)
    e = lens.summary(lens.compare(q, p, size)[0])
    uv = np.concatenate(img).reshape(-1, 2)
    return {"lens": kind, "seed": seed, "views": len(obj), "bow_mm": bow * 1e3, "reproj": rms, "fit": fit, "est": q.tolist(), **e,
            "seen": lens.summary(lens.compare(q, p, size, uv)[0])["rms"], "f_err_pct": 100 * (q[0] / p[0] - 1),
            "flat": lens.summary(lens.compare(q0, p, size)[0])["rms"], "warp_mm": (1e3 * warp).tolist()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", default="results/charuco.jsonl")
    a = ap.parse_args()
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    print(f"{'lens':>4s} {'bow mm':>6s} {'views':>5s} {'reproj':>6s} {'rms px':>6s} {'worst':>6s} {'p95':>6s} {'seen':>6s} {'f %':>6s} {'flat':>6s}")
    with ProcessPoolExecutor(a.jobs) as ex, open(a.out, "w") as f:
        jobs = {(k, b, v): [ex.submit(calibrate, k, s, v, b) for s in range(a.seeds)]
                for k in ("70", "100", "120") for b, v in ((0.0, 25), (0.001, 25))}
        for (k, b, v), js in jobs.items():
            r = [j.result() for j in js]
            m = lambda n: np.median([abs(x[n]) for x in r])
            print(f"{k:>4s} {b * 1e3:6.1f} {v:5d} {m('reproj'):6.2f} {m('rms'):6.2f} {max(x['rms'] for x in r):6.2f} {m('p95'):6.2f} "
                  f"{m('seen'):6.2f} {m('f_err_pct'):6.2f} {m('flat'):6.2f}", flush=True)
            for x in r:
                f.write(json.dumps(x) + "\n")


if __name__ == "__main__":
    main()
