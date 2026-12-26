"""A recorded dataset (devTools/datasets/FORMAT.md) turned into what the solver takes.

Everything here runs with the lens values known beforehand, which may be far off. Ground truth is
read only by `truth`, for scoring.
"""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "sim"))
from frcsim.videostore import video_path  # noqa: E402

from . import lens  # noqa: E402
from .solve import Problem, exp, integrate_gyro  # noqa: E402

GRID = (12, 8)         # cells features are spread over
PER_CELL = 4
KEYFRAME_S = 0.2
TRACK_HZ = 30.0


class Dataset:
    def __init__(self, path):
        self.path = Path(path)
        self.cams = [yaml.safe_load((self.path / f"mav0/cam{i}/sensor.yaml").read_text()) for i in (0, 1)]
        self.size = tuple(tuple(c["resolution"]) for c in self.cams)
        rows = [np.loadtxt(self.path / f"mav0/cam{i}/data.csv", delimiter=",", comments="#", dtype=str)[:, 0].astype(np.int64)
                for i in (0, 1)]
        self.stamps = np.intersect1d(*rows)
        self.imu_t = self.gyro = None  # as with a device that only gives its heading
        if (self.path / "mav0/imu0/data.csv").exists():
            a = np.loadtxt(self.path / "mav0/imu0/data.csv", delimiter=",", comments="#", ndmin=2)
            self.imu_t, self.gyro = a[:, 0] * 1e-9, a[:, 1:4]
        f = self.path / "field.json"
        self.tag_size = 0.1651
        p = self.path / "photonvision.json"
        pv = yaml.safe_load(p.read_text()) if p.exists() else {}
        self.tag_family, self.tag_size = pv.get("tag_family", "tag36h11"), pv.get("tag_size_m") or 0.1651
        self.has_tags = f.exists()

        self.names = [[int(r.split(",")[0]) for r in (self.path / f"mav0/cam{i}/data.csv").read_text().splitlines()
                       if r and r[0] != "#"] for i in (0, 1)]
        self.readers = [None, None]

    def image(self, cam, stamp):
        """A frame. Frames are read in order: skipping ahead in the packed video is quicker than seeking."""
        d = self.path / f"mav0/cam{cam}"
        if (d / f"data/{stamp}.png").exists():
            return cv2.imread(str(d / f"data/{stamp}.png"), cv2.IMREAD_GRAYSCALE)
        k = self.names[cam].index(int(stamp))
        if self.readers[cam] is None or self.readers[cam][1] > k:
            self.readers[cam] = [cv2.VideoCapture(str(video_path(d)), cv2.CAP_FFMPEG), 0]
        r = self.readers[cam]
        while r[1] < k:
            r[0].grab()
            r[1] += 1
        ok, img = r[0].read()
        r[1] += 1
        if not ok:
            raise RuntimeError(f"{d}: cannot decode frame {k}")
        return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img

    def truth(self):
        """(lenses, how well this model fits them, right from left, IMU from left)"""
        out, errs, T = [], [], []
        for c in self.cams:
            f = c["intrinsics"]
            d = [*c["distortion_coefficients"], c.get("distortion_k3", 0), *c.get("distortion_rational", [0, 0, 0])]
            K = np.array([[f[0], 0, f[2]], [0, f[1], f[3]], [0, 0, 1.0]])
            p, e = lens.from_opencv(K, np.array(d, float), c["resolution"])
            out.append(p), errs.append(e), T.append(np.array(c["T_BS"]["data"], float).reshape(4, 4))
        return np.array(out), errs, np.linalg.inv(T[1]) @ T[0], T[0]


def _detect(img, have, mask_r=12):
    """New corners in the grid cells that lack them."""
    h, w = img.shape
    gx, gy = GRID
    cell = np.zeros((gy, gx), int)
    if len(have):
        np.add.at(cell, (np.clip(have[:, 1] * gy // h, 0, gy - 1).astype(int),
                         np.clip(have[:, 0] * gx // w, 0, gx - 1).astype(int)), 1)
    mask = np.full((h, w), 255, np.uint8)
    for x, y in have.astype(int):
        cv2.circle(mask, (int(x), int(y)), mask_r, 0, -1)
    out = []
    for j in range(gy):
        for i in range(gx):
            n = PER_CELL - cell[j, i]
            if n <= 0:
                continue
            x0, x1, y0, y1 = i * w // gx, (i + 1) * w // gx, j * h // gy, (j + 1) * h // gy
            c = cv2.goodFeaturesToTrack(img[y0:y1, x0:x1], n, 0.03, mask_r, mask=mask[y0:y1, x0:x1], blockSize=5)
            if c is None:
                continue
            c = c.reshape(-1, 2) + (x0, y0)
            for x, y in c.astype(int):
                cv2.circle(mask, (int(x), int(y)), mask_r, 0, -1)
            out.append(c)
    out = np.concatenate(out) if out else np.zeros((0, 2))
    if not len(out):
        return out
    lo = cv2.cornerMinEigenVal(cv2.GaussianBlur(img, (3, 3), 0), 5)
    ok = lo[out[:, 1].astype(int), out[:, 0].astype(int)] > 2e-4
    out = out[ok]
    if len(out):
        out = cv2.cornerSubPix(img, out.astype(np.float32).reshape(-1, 1, 2), (4, 4), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.01)).reshape(-1, 2)
    return out.astype(float)


LK = dict(winSize=(17, 17), maxLevel=4, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 0.005))


def _flow(a, b, pa, guess):
    """Points of image a found in b, there and back within half a pixel."""
    if not len(pa):
        return guess, np.zeros(0, bool)
    p = pa.astype(np.float32).reshape(-1, 1, 2)
    q, s1, _ = cv2.calcOpticalFlowPyrLK(a, b, p, guess.astype(np.float32).reshape(-1, 1, 2).copy(),
                                        flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **LK)
    r, s2, _ = cv2.calcOpticalFlowPyrLK(b, a, q, p.copy(), flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **LK)
    ok = (s1.ravel() > 0) & (s2.ravel() > 0) & (np.linalg.norm((r - p).reshape(-1, 2), axis=1) < 0.5)
    return q.reshape(-1, 2).astype(float), ok


def _tag_detector(family):
    import robotpy_apriltag as ra

    d = ra.AprilTagDetector()
    d.addFamily(family)
    cfg = d.getConfig()
    cfg.quadDecimate = 1.0
    cfg.numThreads = 2
    d.setConfig(cfg)
    return d


def track(ds: Dataset, lenses, mount, t_max=None, log=print):
    """Points followed through the left camera and found in the right one, and tags, at keyframes."""
    from scipy.spatial.transform import Rotation

    st = ds.stamps
    step = max(1, round((1 / TRACK_HZ) / (np.median(np.diff(st)) * 1e-9)))
    st = st[::step]
    if t_max:
        st = st[st <= st[0] + int(t_max * 1e9)]
    every = max(1, round(KEYFRAME_S / (np.median(np.diff(st)) * 1e-9)))
    detector = _tag_detector(ds.tag_family) if ds.has_tags else None
    w, h = ds.size[0]
    same = abs(lenses[0][0] / lenses[1][0] - 1) < 0.02 and ds.size[0] == ds.size[1]
    if not same:  # the right image as the left lens would show it, for matching
        u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
        m = lens.project(lenses[1], lens.unproject(lenses[0], np.stack([u.ravel(), v.ravel()], 1)))
        maps = m[:, 0].reshape(h, w).astype(np.float32), m[:, 1].reshape(h, w).astype(np.float32)
    ids, pts, nid = np.zeros(0, int), np.zeros((0, 2)), 0
    obs = {k: [] for k in ("cam", "frame", "lm", "uv")}
    tags = {k: [] for k in ("cam", "frame", "id", "uv")}
    keys, prev, prev_t = [], None, None
    for k, s in enumerate(st):
        img = ds.image(0, s)
        pyr = img
        if prev is not None and len(pts):
            guess = pts
            if ds.gyro is not None:
                m = (ds.imu_t >= prev_t - 0.004) & (ds.imu_t <= s * 1e-9 + 0.004)
                if m.any():
                    turn = Rotation.from_rotvec(mount.T @ ds.gyro[m].mean(0) * (s * 1e-9 - prev_t)).as_matrix()
                    guess = lens.project(lenses[0], lens.unproject(lenses[0], pts) @ turn)
            q, ok = _flow(prev, pyr, pts, guess)
            ok &= (q > 4).all(1) & (q[:, 0] < w - 5) & (q[:, 1] < h - 5)
            ids, pts = ids[ok], q[ok]
        if k % every == 0:
            f = len(keys)
            new = _detect(img, pts)
            ids, pts = np.concatenate([ids, nid + np.arange(len(new))]), np.concatenate([pts, new])
            nid += len(new)
            right = ds.image(1, s)
            r = right if same else cv2.remap(right, *maps, cv2.INTER_CUBIC)
            rp = np.ascontiguousarray(r)
            q, ok = _flow(pyr, rp, pts, pts - (12, 0))
            ok &= (q > 4).all(1) & (q[:, 0] < w - 5) & (q[:, 1] < h - 5)
            if not same and ok.any():
                q = lens.project(lenses[1], lens.unproject(lenses[0], q))
                ok &= (q > 4).all(1) & (q[:, 0] < ds.size[1][0] - 5) & (q[:, 1] < ds.size[1][1] - 5)
            for c, i, p in ((0, ids, pts), (1, ids[ok], q[ok])):
                obs["cam"].append(np.full(len(i), c)), obs["frame"].append(np.full(len(i), f))
                obs["lm"].append(i), obs["uv"].append(p)
            if detector:
                for c, im in ((0, img), (1, right)):
                    for d in detector.detect(np.ascontiguousarray(im)):
                        if d.getHamming() > 0 or d.getDecisionMargin() < 35:
                            continue
                        u = np.array(d.getCorners((0.0,) * 8)).reshape(4, 2) - 0.5
                        if np.linalg.norm(u[0] - u[2]) < 40:
                            continue
                        tags["cam"].append(c), tags["frame"].append(f), tags["id"].append(d.getId()), tags["uv"].append(u)
            keys.append(s)
        prev, prev_t = pyr, s * 1e-9
    out = {k: np.concatenate(v) for k, v in obs.items()}
    log(f"  {len(keys)} keyframes, {len(np.unique(out['lm']))} points, {len(out['cam'])} observations, {len(tags['id'])} tag views")
    return {**out, "keys": np.array(keys), "tcam": np.array(tags["cam"], int), "tframe": np.array(tags["frame"], int),
            "tid": np.array(tags["id"], int), "tuv": np.array(tags["uv"], float).reshape(-1, 4, 2)}


def cut(tr, max_track=None, no_tags=False, min_track=3):
    """Tracks with a point renamed every `max_track` keyframes, and without those under `min_track`."""
    tr = dict(tr)
    if max_track:
        first = np.full(tr["lm"].max() + 1, 1 << 30)
        np.minimum.at(first, tr["lm"], tr["frame"])
        part = (tr["frame"] - first[tr["lm"]]) // max_track
        tr["lm"] = np.unique(tr["lm"] * 10000 + part, return_inverse=True)[1]
    n = np.bincount(tr["lm"][tr["cam"] == 0], minlength=tr["lm"].max() + 1)
    k = n[tr["lm"]] >= min_track
    for a in ("cam", "frame", "lm", "uv"):
        tr[a] = tr[a][k]
    if no_tags:
        for a in ("tcam", "tframe", "tid", "tuv"):
            tr[a] = tr[a][:0]
    return tr


def _stereo(lenses, ext, uvl, uvr):
    """Points in the left camera's frame from both images, and whether they are plausible."""
    a = lens.unproject(lenses[0], uvl)
    b = lens.unproject(lenses[1], uvr) @ ext[0]
    c = -ext[0].T @ ext[1]
    ab, ac, bc = np.sum(a * b, 1), a @ c, b @ c
    den = np.maximum(1 - ab * ab, 1e-9)
    s = (ac - ab * bc) / den
    u = (ab * ac - bc) / den
    miss = np.linalg.norm(a * s[:, None] - b * u[:, None] - c, axis=1) / np.maximum(s, 0.1)
    far = (s < 0) | (s > 25)  # parallel, or past it: the lens values are off
    return a * np.where(far, 25, s)[:, None], (miss < 0.05) & ~((s < 0.25) & ~far), far


def _resect(lenses, X, uv, R, t, iters=15):
    """Pose of the left camera from points it sees, from a nearby guess."""
    from .solve import hat

    for i in range(iters):
        p = (X - t) @ R
        q, J, _ = lens.project(lenses[0], p, True)
        r = q - uv
        e = np.linalg.norm(r, axis=1)
        s = max(1.0, np.median(e))
        w = 1 / (1 + (e / (1.5 * s)) ** 2)
        A = np.concatenate([J @ hat(p), -J @ R.T], 2).reshape(-1, 6)
        W = np.repeat(w, 2)
        d = -np.linalg.solve(A.T @ (A * W[:, None]) + 1e-6 * np.eye(6), A.T @ (r.ravel() * W))
        R, t = R @ exp(d[:3]), t + d[3:]
        if np.linalg.norm(d) < 1e-7:
            break
    return R, t, e, s


def initialize(ds, tr, lenses, ext, mount, log=print):
    """Rough visual-inertial odometry with the starting lens values: poses and points to refine."""
    n = len(tr["keys"])
    t_s = tr["keys"] * 1e-9
    gyro = integrate_gyro(ds.imu_t, ds.gyro, t_s) if ds.gyro is not None else None
    turn = dict(zip(gyro.i, gyro.dR)) if gyro is not None else {}
    L = tr["lm"].max() + 1
    X, have = np.zeros((L, 3)), np.zeros(L, bool)
    R, t = np.tile(np.eye(3), (n, 1, 1)), np.zeros((n, 3))
    order = np.lexsort((tr["lm"], tr["cam"], tr["frame"]))
    cam, frame, lm, uv = (tr[k][order] for k in ("cam", "frame", "lm", "uv"))
    lost = 0
    for f in range(n):
        m = frame == f
        l, r = m & (cam == 0), m & (cam == 1)
        if f:
            Rg = R[f - 1] @ (mount.T @ turn[f - 1] @ mount if f - 1 in turn else np.eye(3))
            v = t[f - 1] - t[f - 2] if f > 1 else np.zeros(3)
            k = l & have[lm]
            if k.sum() >= 8:
                R[f], t[f], e, s = _resect(lenses, X[lm[k]], uv[k], Rg, t[f - 1] + v)
                if np.linalg.norm(t[f] - t[f - 1]) > 3 or s > 60:
                    R[f], t[f], lost = Rg, t[f - 1] + v, lost + 1
                have[lm[k][e > 6 * max(s, 2)]] = False
            else:
                R[f], t[f], lost = Rg, t[f - 1] + v, lost + 1
        ids, il, ir = np.intersect1d(lm[l], lm[r], return_indices=True)
        P, ok, far = _stereo(lenses, ext, uv[l][il], uv[r][ir])
        new = ok & ~have[ids]
        X[ids[new]] = P[new] @ R[f].T + t[f]
        have[ids[new]] = True
    if lost:
        log(f"  odometry lost {lost} of {n} keyframes")
    # Only points with a place, seen at three keyframes or more
    left = np.bincount(lm[cam == 0], minlength=L)
    good = have & (left >= 3)
    m = good[lm]
    ids, lm2 = np.unique(lm[m], return_inverse=True)
    P = Problem(size=ds.size, lenses=np.array(lenses, float), ext=ext, R=R, t=t, X=X[ids], cam=cam[m], frame=frame[m],
                lm=lm2, uv=uv[m], gyro=gyro, mount=mount)
    if len(tr["tid"]):
        _add_tags(P, tr, lenses, ext, ds.tag_size)
    return P


def _add_tags(P, tr, lenses, ext, size):
    from .synthetic import CORNERS, TAG

    c = CORNERS * size / TAG
    # The detector's corners: from bottom left, counterclockwise in the image
    c = c[[3, 2, 1, 0]]
    ids, ttag = np.unique(tr["tid"], return_inverse=True)
    Rs, ts, keep = [], [], np.zeros(len(ids), bool)
    for k in range(len(ids)):
        best = None
        for j in np.flatnonzero(ttag == k):
            a = np.linalg.norm(tr["tuv"][j][0] - tr["tuv"][j][2])
            if best is None or a > best[0]:
                best = (a, j)
        j = best[1]
        rays = lens.unproject(lenses[tr["tcam"][j]], tr["tuv"][j])
        if rays[:, 2].min() < 0.15:
            Rs.append(np.eye(3)), ts.append(np.zeros(3))
            continue
        ok, rv, tv = cv2.solvePnP(c, rays[:, :2] / rays[:, 2:], np.eye(3), None, flags=cv2.SOLVEPNP_IPPE)
        Rc, tc = cv2.Rodrigues(rv)[0], tv.ravel()
        if tr["tcam"][j] == 1:
            Rc, tc = ext[0].T @ Rc, ext[0].T @ (tc - ext[1])
        f = tr["tframe"][j]
        Rs.append(P.R[f] @ Rc), ts.append(P.R[f] @ tc + P.t[f])
        keep[k] = ok
    m = keep[ttag]
    P.tag_R, P.tag_t, P.tag_corners = np.array(Rs)[keep], np.array(ts)[keep], c
    P.tcam, P.tframe, P.tuv = tr["tcam"][m], tr["tframe"][m], tr["tuv"][m]
    P.ttag = np.searchsorted(np.flatnonzero(keep), ttag[m])


def datasheet(hfov_deg, size, off=1.0):
    """The lens a seller describes: a field of view (times `off`), and rectilinear, or f-theta if wide."""
    w, h = size
    a = np.radians(hfov_deg * off) / 2
    c = [(w - 1) / 2, (h - 1) / 2]
    if hfov_deg >= 90:
        return np.array([w / 2 / a, 0, *c, 0, 0, 0, 0, 0, 0])
    f = w / 2 / np.tan(a)
    return lens.from_opencv(np.array([[f, 0, c[0]], [0, f, c[1]], [0, 0, 1.0]]), np.zeros(5), size)[0]
