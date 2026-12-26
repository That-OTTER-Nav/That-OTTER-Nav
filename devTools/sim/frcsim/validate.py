"""Validate a dataset: detect AprilTags with WPILib's detector (the native library PhotonVision's
AprilTag pipeline calls) and compare each detected corner with the corner projected from the
ground-truth camera pose, the field layout and the calibration in sensor.yaml.

Works on any dataset in the FORMAT.md layout that has field.json and ground truth, simulated or
augmented. For simulated data it uses sim/camera_poses.csv (exact pose at each exposure center);
without that file it interpolates the ground truth and applies cam T_BS.

Catches frame-convention, calibration, timestamp and tag-orientation mistakes: any of them shows
up as pixel error far above detector noise.
"""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from . import geometry as geo
from .camera import CameraModel
from .fields import Tag, _FAMILY_CELLS
from . import videostore

# The AprilTag library (and so WPILib's detector and PhotonVision) reports corners with pixel
# centers at +0.5 (the image's top-left corner is (0, 0)); OpenCV calibration and projection put the
# first pixel's center at (0, 0). Measured: a marker whose black border covers pixel columns 60..219
# (geometric edges 59.5 and 219.5 in OpenCV terms) is reported at 60 and 220. Validation compares in
# the detector's convention. (This fork's PhotonVision converts detections to OpenCV's convention in
# AprilTagDetectionPipe; robotpy_apriltag, used here, is the raw library.)
DETECTOR_PIXEL_OFFSET = 0.5


def read_sensor_yaml(path: Path):
    text = path.read_text(encoding="utf-8")
    d = yaml.safe_load("\n".join(line for line in text.splitlines() if not line.startswith("%")))
    fu, fv, cu, cv = d["intrinsics"]
    w, h = d["resolution"]
    dist = list(d.get("distortion_coefficients", [0, 0, 0, 0]))
    dist = dist + [0.0] * (4 - len(dist)) + [float(d.get("distortion_k3", 0.0))]
    dist = dist[:5] + [float(x) for x in d.get("distortion_rational", [])]
    model = CameraModel(int(w), int(h), fu, fv, cu, cv, np.asarray(dist, dtype=float))
    T_BS = np.asarray(d["T_BS"]["data"], dtype=float).reshape(4, 4)
    return model, T_BS


def read_field(path: Path):
    d = json.loads(path.read_text(encoding="utf-8"))
    tags = []
    for t in d["tags"]:
        tr, q = t["pose"]["translation"], t["pose"]["rotation"]["quaternion"]
        R = geo.quat_to_matrix([q["W"], q["X"], q["Y"], q["Z"]])
        tags.append(Tag(int(t["ID"]), geo.make_T(R, [tr["x"], tr["y"], tr["z"]])))
    return tags


def _slerp_poses(t_query, t, p, q):
    """Linear position, quaternion slerp. t sorted (s), p (N,3), q (N,4) wxyz."""
    i = np.clip(np.searchsorted(t, t_query) - 1, 0, len(t) - 2)
    a = np.clip((t_query - t[i]) / (t[i + 1] - t[i]), 0, 1)
    pos = p[i] + (p[i + 1] - p[i]) * a[:, None]
    q0, q1 = q[i].copy(), q[i + 1].copy()
    d = np.sum(q0 * q1, axis=1)
    q1[d < 0] *= -1
    d = np.abs(d)
    th = np.arccos(np.clip(d, -1, 1))
    small = th < 1e-8
    s0 = np.where(small, 1 - a, np.sin((1 - a) * th) / np.where(small, 1, np.sin(th)))
    s1 = np.where(small, a, np.sin(a * th) / np.where(small, 1, np.sin(th)))
    qq = q0 * s0[:, None] + q1 * s1[:, None]
    return geo.make_T(geo.quat_to_matrix(qq), pos)


def camera_poses(root: Path, cam: int, t_ns: np.ndarray):
    """World-from-camera poses (N,4,4) at t_ns, and where they came from. sim/camera_poses.csv has the
    exact poses, but only at frame times: if any time is not in it (e.g. the ends of an exposure), all
    of them are interpolated from the ground truth, so one call never mixes the two sources."""
    exact = root / "sim" / "camera_poses.csv"
    if exact.exists():
        a = np.loadtxt(exact, delimiter=",", comments="#", ndmin=2)
        idx = {int(t): i for i, t in enumerate(a[:, 0].astype(np.int64))}
        off = 1 + 7 * cam
        if all(int(t) in idx for t in t_ns):
            rows = a[[idx[int(t)] for t in t_ns]]
            return geo.make_T(geo.quat_to_matrix(rows[:, off + 3:off + 7]), rows[:, off:off + 3]), "exact"
    gt = np.loadtxt(root / "mav0" / "state_groundtruth_estimate0" / "data.csv", delimiter=",", comments="#", ndmin=2)
    _, T_BS = read_sensor_yaml(root / "mav0" / f"cam{cam}" / "sensor.yaml")
    T_WS = _slerp_poses(t_ns * 1e-9, gt[:, 0] * 1e-9, gt[:, 1:4], gt[:, 4:8])
    return T_WS @ T_BS, "ground-truth interpolation"


def make_detector(family):
    import robotpy_apriltag as ra

    det = ra.AprilTagDetector()
    det.addFamily(family, 1 if family == "tag16h5" else 2)
    cfg = det.getConfig()
    cfg.numThreads = 4
    cfg.quadDecimate = 1.0  # PhotonVision default decimation for 36h11 at this resolution
    cfg.refineEdges = True
    det.setConfig(cfg)
    return det


SIM_SOURCES = ("blender", "isaac-sim", "frcsim-opencv", "frcsim")


def sensor_gamma(meta: dict) -> float:
    """The output transfer curve's gamma of a dataset's cameras: recorded in photonvision.json
    (cameras.gamma); older simulated datasets used 2.2; anything else is taken as linear."""
    g = (meta.get("cameras") or {}).get("gamma")
    if g is not None:
        return float(g)
    return 2.2 if meta.get("source") in SIM_SOURCES else 1.0


def validate(root, cams=(0, 1), stride=1, max_frames=None, border_px=6, min_margin=20.0, min_px_per_cell=4.5,
             as_recorded=False, log=print) -> dict:
    """Detect tags and compare their corners with the ground-truth projection.

    By default each image is first linearized with the sensor's gamma, so the check measures
    geometry. Blur in linear light followed by a gamma curve moves edges toward the dark side, so
    on gamma-encoded images a blurred tag's corners land inward by roughly the blur size (about 1 px
    per px of sigma past 0.3 px) on real cameras too. as_recorded=True detects on the images as
    written, to measure that."""
    root = Path(root)
    meta = json.loads((root / "photonvision.json").read_text(encoding="utf-8"))
    gamma = 1.0 if as_recorded else sensor_gamma(meta)
    lut = np.round(255 * (np.arange(256) / 255.0) ** gamma).astype(np.uint8) if gamma != 1.0 else None
    family = meta.get("tag_family") or "tag36h11"
    size = meta.get("tag_size_m") or 0.1651
    tags = read_field(root / "field.json")
    det = make_detector(family)
    min_edge = min_px_per_cell * _FAMILY_CELLS[family][0]
    report = {"dataset": str(root), "family": family, "detector_pixel_offset": DETECTOR_PIXEL_OFFSET,
              "linearized_gamma": gamma,
              "min_tag_edge_px": min_edge, "cams": {}}
    all_err = []
    for c in cams:
        model, _ = read_sensor_yaml(root / "mav0" / f"cam{c}" / "sensor.yaml")
        rows = [ln.split(",") for ln in (root / "mav0" / f"cam{c}" / "data.csv").read_text().splitlines()
                if ln and not ln.startswith("#")]
        rows = rows[::stride]
        if max_frames:
            rows = rows[:max_frames]
        t_ns = np.array([int(r[0]) for r in rows], dtype=np.int64)
        T_wc, source = camera_poses(root, c, t_ns)
        errs, signed, per_tag, missed, spurious, n_vis = [], [], {}, 0, 0, 0
        for (ts, fname), T in zip(rows, T_wc):
            img = videostore.imread(root / "mav0" / f"cam{c}" / "data" / fname.strip(), cv2.IMREAD_GRAYSCALE)
            if lut is not None:
                img = cv2.LUT(img, lut)
            expected = {}
            in_view = set()  # facing the camera and in front, checked or not
            for tag in tags:
                corners = tag.corners_world(size)
                normal = tag.pose[:3, 0]
                to_cam = T[:3, 3] - tag.pose[:3, 3]
                if np.dot(normal, to_cam) <= 0:
                    continue
                uv, depth = model.project(T, corners)
                if np.any(depth < 0.1):
                    continue
                in_view.add(tag.id)
                if np.any(uv < border_px) or np.any(uv[:, 0] > model.width - 1 - border_px) or np.any(uv[:, 1] > model.height - 1 - border_px):
                    continue
                uv = uv + DETECTOR_PIXEL_OFFSET
                big = min(np.linalg.norm(np.roll(uv, -1, 0) - uv, axis=1)) >= min_edge
                expected[tag.id] = (uv, big)
            n_vis += sum(1 for _, big in expected.values() if big)
            found = set()
            for d in det.detect(img):
                if d.getDecisionMargin() < min_margin:
                    continue
                tid = d.getId()
                if tid not in expected:
                    if tid not in in_view:  # a decode of a tag that can't be in view
                        spurious += 1
                    continue
                found.add(tid)
                got = np.array([[d.getCorner(i).x, d.getCorner(i).y] for i in range(4)])
                d_uv = got - expected[tid][0]
                signed.extend(d_uv.tolist())
                e = np.linalg.norm(d_uv, axis=1)
                errs.extend(e.tolist())
                per_tag.setdefault(tid, []).extend(e.tolist())
            missed += sum(1 for k, (_, big) in expected.items() if big and k not in found)
        e = np.array(errs) if errs else np.array([np.nan])
        res = {
            "frames": len(rows),
            "pose_source": source,
            "decodable_tag_views": n_vis,
            "detected_tag_views": len(errs) // 4,
            "missed_decodable_tag_views": missed,
            "mean_signed_error_px": np.mean(signed, axis=0).tolist() if signed else None,
            "spurious_detections": spurious,
            "corner_error_px": {
                "mean": float(np.nanmean(e)),
                "median": float(np.nanmedian(e)),
                "p95": float(np.nanpercentile(e, 95)),
                "max": float(np.nanmax(e)),
            },
            "per_tag_mean_px": {int(k): float(np.mean(v)) for k, v in sorted(per_tag.items())},
        }
        report["cams"][f"cam{c}"] = res
        all_err.extend(errs)
        ce = res["corner_error_px"]
        log(f"[validate] cam{c}: {res['detected_tag_views']} tag views detected ({missed} of {n_vis} decodable-size "
            f"views missed), corner error "
            f"mean {ce['mean']:.3f} px, median {ce['median']:.3f}, p95 {ce['p95']:.3f}, max {ce['max']:.3f} ({source})")
    e = np.array(all_err) if all_err else np.array([np.nan])
    report["corner_error_px"] = {"mean": float(np.nanmean(e)), "median": float(np.nanmedian(e)),
                                 "p95": float(np.nanpercentile(e, 95)), "max": float(np.nanmax(e))}
    report["detections"] = len(all_err) // 4
    return report


def passes(report, mean_px=0.5, p95_px=1.0, min_detections=1) -> bool:
    ce = report["corner_error_px"]
    return report["detections"] >= min_detections and ce["mean"] <= mean_px and ce["p95"] <= p95_px
