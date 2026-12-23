"""AprilTags on the real surfaces of a recorded stereo dataset (plan item 4.4).

`place_tags` finds where tags could hang: from stereo depth on sampled frames it keeps patches that
are planar to within a centimeter over a tag's footprint, near vertical, and in front of the
camera at a usable range. It then lifts them into the world frame through the ground-truth pose,
and keeps those whose plane every other view that should see them agrees with (moving people,
glass and reflections fail that). The result is a WPILib layout in the dataset's world frame.

`occlusion_masks` gives insert_tags what real objects hide: per frame, stereo depth in front of the
tag's plane (by more than a margin) hides the tag there. Where stereo has no depth, the tag stays
visible.

Both need stereo images, calibration (sensor.yaml) and ground truth; they work on any FORMAT.md
dataset, simulated or real.
"""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

from . import geometry as geo
from .validate import camera_poses, read_sensor_yaml
from . import videostore


def _frames(root: Path, cam: int):
    rows = [ln.split(",") for ln in (root / "mav0" / f"cam{cam}" / "data.csv").read_text().splitlines()
            if ln and not ln.startswith("#")]
    return [(int(r[0]), r[1].strip()) for r in rows]


def _gray(path: Path):
    img = videostore.imread(path, cv2.IMREAD_UNCHANGED)
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    if img.dtype != np.uint8:
        img = cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
    return img


class StereoDepth:
    """Depth (meters, along the optical axis) on the reference camera's own pixel grid, from
    SGBM disparity on the rectified pair."""

    def __init__(self, ref, other, T_ref_other, min_depth_m=0.4, block=7):
        self.ref = ref
        R_or = geo.inv_T(T_ref_other)  # ref -> other: OpenCV wants p_other = R p_ref + t
        size = (ref.width, ref.height)
        R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(ref.K, ref.distortion, other.K, other.distortion, size,
                                                    np.ascontiguousarray(R_or[:3, :3]), R_or[:3, 3].reshape(3, 1).copy(),
                                                    flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
        self.R1, self.P1, self.Q = R1, P1, Q
        self.maps = [cv2.initUndistortRectifyMap(m.K, m.distortion, R, P, size, cv2.CV_32FC1)
                     for m, R, P in ((ref, R1, P1), (other, R2, P2))]
        # Rectified pairs with the other camera on the left need flipped images for SGBM.
        self.flip = P2[0, 3] > 0
        # Search far enough to see objects min_depth_m away (a robot crossing close in front).
        baseline = abs(P2[0, 3] / P2[0, 0])
        num_disp = int(np.ceil(P1[0, 0] * baseline / min_depth_m / 16.0)) * 16
        self.num_disp = num_disp
        self.sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=num_disp, blockSize=block,
                                          P1=8 * block * block, P2=32 * block * block, uniquenessRatio=10,
                                          speckleWindowSize=100, speckleRange=2, disp12MaxDiff=1,
                                          mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        # For each reference pixel: where it lands in the rectified image.
        u, v = np.meshgrid(np.arange(ref.width, dtype=np.float32), np.arange(ref.height, dtype=np.float32))
        pts = cv2.undistortPoints(np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2), ref.K, ref.distortion, R=R1, P=P1)
        self.rect_uv = pts.reshape(ref.height, ref.width, 2)

    def depth(self, img_ref, img_other):
        a = cv2.remap(img_ref, *self.maps[0], cv2.INTER_LINEAR)
        b = cv2.remap(img_other, *self.maps[1], cv2.INTER_LINEAR)
        if self.flip:
            # Mirrored, the reference (right) camera becomes the left one SGBM measures from.
            d = cv2.flip(self.sgbm.compute(cv2.flip(a, 1), cv2.flip(b, 1)), 1)
        else:
            d = self.sgbm.compute(a, b)
        # The first numDisparities columns stay unmatched: only one camera sees them up close, so
        # stereo can't tell a near object there from the background (padding the images only adds
        # false matches). Tags there stay visible.
        disp = d.astype(np.float32) / 16.0
        disp[disp <= 0.5] = np.nan
        f, B = self.P1[0, 0], abs(1.0 / self.Q[3, 2]) if self.Q[3, 2] else np.nan
        z_rect = f * B / disp  # depth along the rectified axis
        # Sample at each reference pixel, then rotate rectified rays back to the reference frame.
        zr = cv2.remap(z_rect, self.rect_uv[..., 0], self.rect_uv[..., 1], cv2.INTER_NEAREST, borderValue=np.nan)
        x = (self.rect_uv[..., 0] - self.P1[0, 2]) / f * zr
        y = (self.rect_uv[..., 1] - self.P1[1, 2]) / self.P1[1, 1] * zr
        p_rect = np.stack([x, y, zr], -1)
        p_ref = p_rect @ self.R1  # R1 maps reference -> rectified; its transpose maps back
        return p_ref[..., 2], p_ref


def _pair(root: Path, ref: int):
    other = 1 - ref
    m_ref, T_BS_ref = read_sensor_yaml(root / "mav0" / f"cam{ref}" / "sensor.yaml")
    m_oth, T_BS_oth = read_sensor_yaml(root / "mav0" / f"cam{other}" / "sensor.yaml")
    return StereoDepth(m_ref, m_oth, geo.inv_T(T_BS_ref) @ T_BS_oth), other


def _fit_plane(P, u, v, r, min_fill=0.8, min_inliers=0.7):
    """Plane through the 3D points of a (2r+1)^2 window: (center, unit normal facing the camera,
    rms off-plane) or None. The rms is 1.0 (rejected) when fewer than min_inliers of the points lie
    on the plane."""
    h, w = P.shape[:2]
    if u - r < 0 or v - r < 0 or u + r >= w or v + r >= h:
        return None
    win = P[v - r:v + r + 1:2, u - r:u + r + 1:2]
    k = win.shape[0]
    yy, xx = np.mgrid[:k, :k]
    inner = (np.abs(yy - k // 2) <= k // 4) & (np.abs(xx - k // 2) <= k // 4)
    patch, inner = win.reshape(-1, 3), inner.ravel()
    n_all = len(patch)
    fin = np.isfinite(patch).all(1)
    patch, inner = patch[fin], inner[fin]
    if len(patch) < min_fill * n_all or len(patch) < 12 or inner.sum() < 6:
        return None
    # Least squares, then refit without the points farthest off the plane (edges of other objects,
    # stereo mismatches).
    # The surface is the one at the window's center (where the tag's center goes): the first fit uses
    # the inner half. The scale is the median absolute deviation, which a step to another surface
    # can't inflate the way it inflates the rms.
    keep = inner
    for _ in range(3):
        c = patch[keep].mean(0)
        _, sv, vt = np.linalg.svd(patch[keep] - c, full_matrices=False)
        n = vt[2]
        off = np.abs((patch - c) @ n)
        keep = off <= max(3.0 * 1.4826 * np.median(off[keep]), 0.003)
    if n @ c > 0:
        n = -n
    return c, n, float(np.sqrt(np.mean(off[keep] ** 2))) if keep.mean() >= min_inliers else 1.0


def place_tags(root, n_tags=8, tag_size=0.1651, family="tag36h11", stride=10, min_range=0.6, max_range=6.0,
               min_separation=1.0, max_tilt_deg=20.0, up=(0.0, 0.0, 1.0), first_id=1, seed=0, log=print) -> dict:
    """Returns a WPILib AprilTag layout (dict) of tags on real surfaces in the dataset's world frame.
    `up` is the world's up direction (z for EuRoC and FRC; tags hang with their top edge up)."""
    from .fields import _FAMILY_CELLS

    root = Path(root)
    rng = np.random.default_rng(seed)
    black, total = _FAMILY_CELLS[family]
    full = tag_size * total / black
    up = np.asarray(up, float) / np.linalg.norm(up)
    sd, other = _pair(root, 0)
    frames0 = _frames(root, 0)
    frames1 = dict(_frames(root, other))
    T_wc = camera_poses(root, 0, np.array([t for t, _ in frames0], dtype=np.int64))[0]
    m = sd.ref
    cands = []
    keep = [k for k in range(0, len(frames0), stride) if frames0[k][0] in frames1]
    for k in keep:
        t, fn = frames0[k]
        z, P = sd.depth(_gray(root / "mav0" / "cam0" / "data" / fn), _gray(root / "mav0" / f"cam{other}" / "data" / frames1[t]))
        step = 24
        for v in range(step, m.height - step, step):
            for u in range(step, m.width - step, step):
                zc = z[v, u]
                if not (min_range <= zc <= max_range):
                    continue
                r = int(np.ceil(m.fx * full / 2 / zc))  # tag half-footprint, px
                if r < 8:
                    continue
                # The whole tag must sit on one surface: a tag hanging over an edge onto a surface a
                # few cm behind (a board leaning on a wall) fits a plane robustly but leaves the
                # overhang off it.
                fit = _fit_plane(P, u, v, r, min_inliers=0.95)
                if fit is None or fit[2] > 0.01:  # rms off-plane > 1 cm
                    continue
                c, n, _ = fit
                if -n @ c / np.linalg.norm(c) < np.cos(np.radians(60)):
                    continue
                Tw = T_wc[k]
                nw = Tw[:3, :3] @ n
                if abs(nw @ up) > np.sin(np.radians(max_tilt_deg)):
                    continue  # tags hang on (near) vertical surfaces
                cw = geo.transform_points(Tw, c[None])[0]
                cands.append((cw, nw, k))
    if not cands:
        raise RuntimeError(f"{root}: no planar surfaces found for tags")
    log(f"[realtags] {len(cands)} planar candidates from {len(keep)} frames")
    # Tags must agree with the other views: check each candidate's plane against depth in a few
    # other frames that see it.
    order = rng.permutation(len(cands))
    chosen = []
    depth_cache = {}

    def depth_of(k):
        if k not in depth_cache:
            t, fn = frames0[k]
            depth_cache[k] = sd.depth(_gray(root / "mav0" / "cam0" / "data" / fn),
                                      _gray(root / "mav0" / f"cam{other}" / "data" / frames1[t]))
        return depth_cache[k]

    for i in order:
        cw, nw, k0 = cands[i]
        if any(np.linalg.norm(cw - c) < min_separation for c, _, _ in chosen):
            continue
        views, agree, fits = 0, 0, []
        for k in keep:
            if k == k0 or views >= 12:
                continue
            Tcw = geo.inv_T(T_wc[k])
            pc = geo.transform_points(Tcw, cw[None])[0]
            if not (min_range <= pc[2] <= max_range) or (Tcw[:3, :3] @ nw) @ pc > 0:
                continue
            uv, _ = m.project(T_wc[k], cw[None])
            u, v = np.round(uv[0]).astype(int)
            if not (5 <= u < m.width - 5 and 5 <= v < m.height - 5):
                continue
            zk, Pk = depth_of(k)
            zs = zk[v - 2:v + 3, u - 2:u + 3]
            zs = zs[np.isfinite(zs)]
            if not zs.size:
                continue
            views += 1
            ok = abs(np.median(zs) - pc[2]) < 0.03 + 0.01 * pc[2]
            agree += ok
            # The plane again from this view, over 1.5x the tag's footprint.
            fit = _fit_plane(Pk, u, v, int(np.ceil(3 * m.fx * full / 2 / pc[2])), min_fill=0.6) if ok else None
            if fit is not None and fit[2] < 0.01 and abs(fit[1] @ (geo.inv_T(T_wc[k])[:3, :3] @ nw)) > np.cos(np.radians(20)):
                fits.append((geo.transform_points(T_wc[k], fit[0][None])[0], T_wc[k][:3, :3] @ fit[1]))
        if views >= 2 and agree >= 0.75 * views:
            if fits:
                # Average the planes the views agree on; keep the center where it was, on that plane.
                ns = np.array([f[1] for f in fits] + [nw])
                n_avg = ns.mean(0) / np.linalg.norm(ns.mean(0))
                c_avg = np.mean([f[0] for f in fits] + [cw], axis=0)
                cw = cw - ((cw - c_avg) @ n_avg) * n_avg
                nw = n_avg
            chosen.append((cw, nw, k0))
        if len(chosen) >= n_tags:
            break
    log(f"[realtags] placed {len(chosen)} tags (wanted {n_tags})")
    tags = []
    for j, (cw, nw, _) in enumerate(chosen):
        x = nw
        zt = up - (up @ x) * x
        zt /= np.linalg.norm(zt)
        y = np.cross(zt, x)
        R = np.column_stack([x, y, zt])
        q = geo.matrix_to_quat(R)  # w, x, y, z
        p = cw + 0.0005 * x  # just proud of the surface
        tags.append({"ID": first_id + j, "pose": {"translation": {"x": float(p[0]), "y": float(p[1]), "z": float(p[2])},
                                                   "rotation": {"quaternion": {"W": float(q[0]), "X": float(q[1]), "Y": float(q[2]), "Z": float(q[3])}}}})
    return {"tags": tags, "field": {"length": 0.0, "width": 0.0}}


def write_layout(layout: dict, path) -> Path:
    path = Path(path)
    path.write_text(json.dumps(layout, indent=2), encoding="utf-8")
    return path


class OcclusionMasker:
    """Per frame and camera: 1 where the tag is visible, 0 where real geometry is in front of it."""

    def __init__(self, root: Path, cam: int, margin_m=0.05, margin_rel=0.03):
        self.root, self.cam = Path(root), cam
        self.sd, self.other = _pair(self.root, cam)
        self.frames_other = dict(_frames(self.root, self.other))
        self.margin_m, self.margin_rel = margin_m, margin_rel
        m = self.sd.ref
        u, v = np.meshgrid(np.arange(m.width, dtype=np.float64), np.arange(m.height, dtype=np.float64))
        und = m.undistort_pixels(np.stack([u.ravel(), v.ravel()], 1))
        self.rays = np.stack([(und[:, 0] - m.cx) / m.fx, (und[:, 1] - m.cy) / m.fy, np.ones(len(und))], 1).reshape(m.height, m.width, 3)

    def visible(self, t_ns, fname, T_wc, tags):
        """tags: dicts with 'T' (world-from-tag, 16 floats). Returns float32 (H, W) visibility."""
        other = self.frames_other.get(int(t_ns))
        m = self.sd.ref
        vis = np.ones((m.height, m.width), np.float32)
        if other is None:
            return vis
        z_scene = self.sd.depth(_gray(self.root / "mav0" / f"cam{self.cam}" / "data" / fname),
                                _gray(self.root / "mav0" / f"cam{self.other}" / "data" / other))[0]
        Tcw = geo.inv_T(T_wc)
        z_tag = np.full((m.height, m.width), np.inf)
        for tag in tags:
            T = Tcw @ np.asarray(tag["T"]).reshape(4, 4)
            n, p0 = T[:3, 0], T[:3, 3]
            half = tag.get("full_size", 0.3) / 2 + 0.01
            denom = self.rays @ n
            with np.errstate(divide="ignore", invalid="ignore"):
                z = (p0 @ n) / denom
                q = self.rays * z[..., None] - p0  # from the tag center, camera axes
            inside = (np.abs(q @ T[:3, 1]) <= half) & (np.abs(q @ T[:3, 2]) <= half)
            z[(z <= 0) | ~np.isfinite(z) | ~inside] = np.inf
            z_tag = np.minimum(z_tag, z)
        valid = np.isfinite(z_scene)
        with np.errstate(invalid="ignore"):
            front = valid & (z_scene < z_tag - (self.margin_m + self.margin_rel * z_tag))
        # Stereo leaves holes on weak texture; a hole takes the majority of the valid pixels around it.
        k = (31, 31)
        num = cv2.boxFilter(front.astype(np.float32), -1, k, normalize=False)
        den = cv2.boxFilter(valid.astype(np.float32), -1, k, normalize=False)
        with np.errstate(invalid="ignore", divide="ignore"):
            hole_front = (~valid) & (den > 20) & (num / den > 0.5)
        hidden = np.isfinite(z_tag) & (front | hole_front)
        hidden = cv2.morphologyEx(hidden.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        vis[hidden > 0] = 0.0
        return cv2.GaussianBlur(vis, (0, 0), 0.7)
