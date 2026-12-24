"""Estimate a real dataset's exposure time from its own images (plan item 4.4: tags inserted into a
real dataset should blur like the scene around them).

Real datasets rarely record exposure (EuRoC and PennCOSYVIO don't). Motion blur shows it: a frame
moving at v px/s during an exposure e is smeared over L = v e px along the motion, which weakens the
image gradients along the motion and leaves those across it. Per frame:

- the motion: KLT flow from the frame before to the frame after, its median vector over the image
  (frames whose flow isn't one coherent direction, such as a roll about the optical axis, are
  skipped);
- the anisotropy r = E[g_along^2] / E[g_across^2] of the smoothed image's gradients.

Scenes aren't isotropic frame by frame, so r is compared as an ensemble: the slowest frames,
smeared by known lengths L along random directions, give the mean r(L); the exposure is the e whose
r(v e) best fits the moving frames (a robust least-squares fit over a grid of e). A bootstrap over
frames gives its spread. One exposure per sequence: auto-exposure that changes along the run is
averaged.
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

SMOOTH_SIGMA = 1.0  # before gradients: keeps sensor noise from flattening r
BORDER = 0.1  # fraction of each side left out (vignetting, distortion)


def line_kernel(length_px: float, angle_rad: float) -> np.ndarray:
    """A normalized, antialiased line of the given length (a box blur along the direction)."""
    n = int(np.ceil(length_px)) + 3
    n += 1 - n % 2
    k = np.zeros((n, n), np.float32)
    c = n // 2
    if length_px < 1e-3:
        k[c, c] = 1.0
        return k
    s = np.linspace(-length_px / 2, length_px / 2, max(int(length_px * 8), 8))
    x, y = c + s * np.cos(angle_rad), c + s * np.sin(angle_rad)
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - x0, y - y0
    for dx, dy, w in (
        (0, 0, (1 - fx) * (1 - fy)),
        (1, 0, fx * (1 - fy)),
        (0, 1, (1 - fx) * fy),
        (1, 1, fx * fy),
    ):
        np.add.at(k, (y0 + dy, x0 + dx), w)
    return k / k.sum()


def anisotropy(
    img: np.ndarray, angle_rad: float, mask: np.ndarray | None = None
) -> float:
    """E[g_along^2] / E[g_across^2] over the image's center (and `mask`), along `angle_rad`."""
    f = cv2.GaussianBlur(img.astype(np.float32), (0, 0), SMOOTH_SIGMA)
    gx = cv2.Sobel(f, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(f, cv2.CV_32F, 0, 1, ksize=3)
    h, w = f.shape
    keep = np.zeros((h, w), bool)
    by, bx = int(h * BORDER), int(w * BORDER)
    keep[by : h - by, bx : w - bx] = True
    if mask is not None:
        keep &= mask
    c, s = np.cos(angle_rad), np.sin(angle_rad)
    along = (gx * c + gy * s)[keep]
    across = (-gx * s + gy * c)[keep]
    return float(np.mean(along * along) / max(np.mean(across * across), 1e-9))


def warp_onto(ref: np.ndarray, target: np.ndarray, min_inliers=60):
    """`ref` warped onto `target` by a homography from tracked features, and the mask of pixels it
    covers (eroded off its edge), or None."""
    p0 = cv2.goodFeaturesToTrack(ref, 500, 0.01, 8)
    if p0 is None or len(p0) < min_inliers:
        return None
    p1, st, _ = cv2.calcOpticalFlowPyrLK(
        ref, target, p0, None, winSize=(31, 31), maxLevel=4
    )
    ok = st.ravel() == 1
    if ok.sum() < min_inliers:
        return None
    H, inl = cv2.findHomography(p0[ok], p1[ok], cv2.RANSAC, 1.5)
    if H is None or inl.sum() < min_inliers:
        return None
    h, w = target.shape
    warped = cv2.warpPerspective(
        ref.astype(np.float32), H, (w, h), flags=cv2.INTER_CUBIC
    )
    cover = cv2.warpPerspective(
        np.ones_like(ref, np.uint8), H, (w, h), flags=cv2.INTER_NEAREST
    )
    cover = cv2.erode(cover, np.ones((9, 9), np.uint8)) > 0
    if cover.mean() < 0.4:
        return None
    return warped, cover


def frame_motion(
    prev: np.ndarray, nxt: np.ndarray, dt_s: float, min_points=40, min_coherence=0.9
):
    """(speed px/s, angle rad) of the median flow from `prev` to `nxt`, or None when the flow isn't
    one direction."""
    p0 = cv2.goodFeaturesToTrack(prev, 300, 0.01, 8)
    if p0 is None or len(p0) < min_points:
        return None
    p1, st, _ = cv2.calcOpticalFlowPyrLK(
        prev, nxt, p0, None, winSize=(21, 21), maxLevel=3
    )
    ok = st.ravel() == 1
    if ok.sum() < min_points:
        return None
    d = (p1 - p0).reshape(-1, 2)[ok]
    mag = np.linalg.norm(d, axis=1)
    moving = mag > 0.5
    if moving.sum() < min_points // 2:
        return 0.0, 0.0
    unit = d[moving] / mag[moving, None]
    # Flow is a line direction for blur: fold opposite vectors together before measuring coherence.
    ang2 = 2 * np.arctan2(unit[:, 1], unit[:, 0])
    coherence = np.hypot(np.mean(np.cos(ang2)), np.mean(np.sin(ang2)))
    if coherence < min_coherence:
        return None
    med = np.median(d, axis=0)
    return float(np.linalg.norm(med) / dt_s), float(np.arctan2(med[1], med[0]))


def _frames(root: Path, cam: int):
    rows = [
        ln.split(",")
        for ln in (root / "mav0" / f"cam{cam}" / "data.csv").read_text().splitlines()
        if ln and not ln.startswith("#")
    ]
    return [
        (int(r[0]), root / "mav0" / f"cam{cam}" / "data" / r[1].strip()) for r in rows
    ]


def measure(root, cam=0, max_frames=3000, log=print):
    """Per-frame motion (speed px/s, angle) over a dataset's camera, every frame (up to max_frames,
    evenly spread windows). Frames without one coherent flow direction get NaN."""
    from . import videostore

    root = Path(root)
    frames = _frames(root, cam)
    n = min(len(frames), max_frames) if max_frames else len(frames)
    motion = np.full((len(frames), 2), np.nan)
    prev = None
    for k in range(min(n, len(frames))):
        cur = videostore.imread(frames[k][1], cv2.IMREAD_GRAYSCALE)
        if prev is not None and k + 1 < len(frames):
            m = frame_motion(prev, cur, (frames[k][0] - frames[k - 1][0]) * 1e-9)
            if m is not None:
                motion[k] = (
                    m  # motion of frame k-1 -> k; its own exposure sits in between: close enough
                )
        prev = cur
    ok = np.isfinite(motion[:, 0]).sum()
    log(f"[exposure] {root.name} cam{cam}: {ok} of {n} frames with coherent motion")
    return frames, motion


def noise_sigma(img: np.ndarray) -> float:
    """Sensor noise (grey levels) from the image itself (Immerkaer 1996)."""
    k = np.array([[1, -2, 1], [-2, 4, -2], [1, -2, 1]], np.float32)
    r = cv2.filter2D(img.astype(np.float32), -1, k)[1:-1, 1:-1]
    return float(np.sqrt(np.pi / 2) * np.mean(np.abs(r)) / 6)


def smeared_anisotropy(img, angle_rad, lengths, rng, mask=None, sigma=None):
    """Anisotropy along `angle_rad` of `img` smeared along it by each length. The noise a smear
    removes is added back at the frame's own level: a real frame's noise comes after the blur.
    """
    sigma = noise_sigma(img) if sigma is None else sigma
    f = img.astype(np.float32)
    out = []
    for L in lengths:
        k = line_kernel(L, angle_rad)
        b = cv2.filter2D(f, -1, k, borderType=cv2.BORDER_REFLECT)
        kept = np.sqrt(np.sum(k * k))
        b += rng.normal(0, sigma * np.sqrt(max(1 - kept * kept, 0.0)), b.shape).astype(
            np.float32
        )
        out.append(anisotropy(b, angle_rad, mask))
    return np.array(out)


def pairs(motion, min_speed=60.0, window=12, max_ref_ratio=0.35):
    """(moving frame, sharp reference) index pairs: the reference is the slowest frame within
    `window` frames, at most `max_ref_ratio` of the moving frame's speed. It is warped onto the moving
    frame before comparing, so both measure the same scene."""
    out = []
    speed = motion[:, 0]
    for k in np.flatnonzero(np.isfinite(speed) & (speed >= min_speed)):
        lo, hi = max(k - window, 0), min(k + window + 1, len(speed))
        cand = [j for j in range(lo, hi) if j != k and np.isfinite(speed[j])]
        if not cand:
            continue
        j = min(cand, key=lambda j: speed[j])
        if speed[j] <= max_ref_ratio * speed[k]:
            out.append((int(k), int(j)))
    return out


LENGTHS = np.concatenate(
    [np.linspace(0, 4, 9), np.linspace(5, 20, 16), np.linspace(22, 40, 10)]
)


def fit(r_moving, curves, extra_speed, grid_s=None):
    """The exposure (s): each moving frame's log anisotropy against its reference smeared by
    extra_speed * e (Huber loss)."""
    grid = np.geomspace(2e-4, 4e-2, 300) if grid_s is None else grid_s
    best, best_cost = None, np.inf
    lr = np.log(r_moving)
    for e in grid:
        pred = np.log(
            [np.interp(v * e, LENGTHS, c) for v, c in zip(extra_speed, curves)]
        )
        res = lr - pred
        d = 0.05
        cost = np.sum(
            np.where(np.abs(res) < d, 0.5 * res * res, d * (np.abs(res) - 0.5 * d))
        )
        if cost < best_cost:
            best, best_cost = e, cost
    return float(best)


def estimate(
    root, cam=0, max_frames=3000, max_pairs=200, bootstrap=50, seed=0, log=print
) -> dict:
    """Exposure estimate of a dataset's camera: {exposure_s, spread_s (bootstrap 5-95%), pairs, ...}."""
    from . import videostore

    frames, motion = measure(root, cam, max_frames, log=log)
    pr = pairs(motion)
    if len(pr) < 20:
        raise ValueError(
            f"only {len(pr)} moving frames with a sharp neighbour: too few to estimate exposure"
        )
    rng = np.random.default_rng(seed)
    if len(pr) > max_pairs:
        pr = [pr[i] for i in np.sort(rng.choice(len(pr), max_pairs, replace=False))]
    r_moving, curves, extra = [], [], []
    for k, j in pr:
        ang = motion[k, 1]
        img_k = videostore.imread(frames[k][1], cv2.IMREAD_GRAYSCALE)
        img_j = videostore.imread(frames[j][1], cv2.IMREAD_GRAYSCALE)
        w = warp_onto(img_j, img_k)
        if w is None:
            continue
        warped, cover = w
        r_moving.append(anisotropy(img_k, ang, cover))
        curves.append(
            smeared_anisotropy(
                warped, ang, LENGTHS, rng, cover, sigma=noise_sigma(img_j)
            )
        )
        # The reference's own smear: two boxes along one line add variances, not lengths
        extra.append(np.sqrt(max(motion[k, 0] ** 2 - motion[j, 0] ** 2, 0.0)))
    pr = list(range(len(r_moving)))
    if len(r_moving) < 20:
        raise ValueError(
            f"only {len(r_moving)} moving frames registered to a sharp neighbour"
        )
    r_moving, extra = np.array(r_moving), np.array(extra)
    e = fit(r_moving, curves, extra)
    boot = []
    for _ in range(bootstrap):
        i = rng.integers(0, len(pr), len(pr))
        boot.append(fit(r_moving[i], [curves[t] for t in i], extra[i]))
    lo, hi = np.percentile(boot, [5, 95])
    speed = motion[np.isfinite(motion[:, 0]), 0]
    out = {
        "exposure_s": e,
        "spread_s": [float(lo), float(hi)],
        "pairs": len(pr),
        "speed_px_s_p50_p95": [
            float(np.median(speed)),
            float(np.quantile(speed, 0.95)),
        ],
    }
    log(
        f"[exposure] {Path(root).name} cam{cam}: {e * 1e3:.2f} ms (5-95% {lo * 1e3:.2f}-{hi * 1e3:.2f} ms) "
        f"from {len(pr)} frames, blur at p95 speed {out['speed_px_s_p50_p95'][1] * e:.1f} px"
    )
    return out
