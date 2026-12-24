"""AprilTag detector comparison: PhotonVision's detector against NAPA (github.com/zwatx/NAPA, GPL-3.0,
by Zachary Wilson), on the same frames of FORMAT.md datasets.

    python -m pvbench tags DATASET... [--detectors photonvision napa ...] [--stride N] [--out DIR]

Detectors (every one reports corners in OpenCV's convention, pixel centers at integers):

- photonvision: WPILib's AprilTag detector configured as AprilTagPipeline does by default (decimate 1,
  no blur, refine edges, its quad thresholds), then its filters (decision margin >= 35, hamming 0)
  and this fork's -0.5 px corner shift (AprilTagDetectionPipe).
- photonvision-m0: the same detector without the decision-margin filter (hamming 0 kept): the
  margin filter, not the detector, decides much of the recall on dim images.
- photonvision-d2: the same at decimate 2, a common setting on a coprocessor.
- napa: NapaDetector() defaults. napa-fine: fine_search=True. napa-edges: fit_tag_edges=True.

Scores per dataset and detector:

- exact corners, where the tags were drawn from the ground truth (simulated datasets and tags
  inserted with `frcsim augment tags`): recall over tag views of a decodable size, false IDs,
  corner error against the projection;
- a surveyed map (PennCOSYVIO field.json): a detection is verified when its ID is in the map and
  its center lands within VERIFY_PX of the map's tag projected through the ground truth (~10 cm);
  recall is over every verified view any detector found (the map doesn't know what buildings hide),
  and false IDs count unknown IDs; detections off their projection are counted as unverified;
- stereo, wherever a tag is detected in both cameras of a pair: its corners triangulated, and the
  error of its four edge lengths against the tag's size, for tags within STEREO_MAX_M (farther, the
  baseline can't resolve an edge). This needs no ground truth: it measures corner accuracy (plus the
  stereo calibration, the same for every detector). Also on the tag views every detector found
  ("common": also found by the first detector listed, PhotonVision by default), so one that finds
  more of the hard (small, far, blurred) tags isn't marked down for them;
- time per frame, one thread each, on this machine (compare detectors, not platforms); detectors run
  in a shuffled order per image so none always gets a warm cache.

Real tags hidden behind objects count as missed for every detector alike.
"""

from __future__ import annotations

import json
import time
from pathlib import Path

import cv2
import numpy as np

DETECTORS = (
    "photonvision",
    "photonvision-m0",
    "photonvision-d2",
    "napa",
    "napa-fine",
    "napa-edges",
)
EXACT_SOURCES = ("blender", "isaac-sim", "frcsim-opencv", "frcsim")
STEREO_MAX_M = 4.0
VERIFY_PX = 40.0


class PhotonVisionDetector:
    """AprilTagPipeline's defaults (photon-core AprilTagPipelineSettings / AprilTagPipeline)."""

    def __init__(
        self, family="tag36h11", decimate=1, threads=1, decision_margin=35, hamming=0
    ):
        import robotpy_apriltag as ra

        self.det = ra.AprilTagDetector()
        self.det.addFamily(family)
        cfg = self.det.getConfig()
        cfg.numThreads = threads
        cfg.refineEdges = True
        cfg.quadSigma = 0.0
        cfg.quadDecimate = float(decimate)
        self.det.setConfig(cfg)
        q = self.det.getQuadThresholdParameters()
        q.minClusterPixels = 5
        q.maxNumMaxima = 10
        q.criticalAngle = 45 * np.pi / 180.0
        q.maxLineFitMSE = 10.0
        q.minWhiteBlackDiff = 5
        q.deglitch = False
        self.det.setQuadThresholdParameters(q)
        self.margin, self.hamming = decision_margin, hamming

    def detect(self, img):
        out = []
        for d in self.det.detect(img):
            if d.getDecisionMargin() < self.margin or d.getHamming() > self.hamming:
                continue
            c = np.array([[d.getCorner(i).x, d.getCorner(i).y] for i in range(4)]) - 0.5
            out.append((d.getId(), c))
        return out


# NAPA lists a tag's corners with the opposite winding to WPILib's detector: its corner i is
# WPILib's corner NAPA_TO_WPILIB[i] at every rotation (tests/test_tagdet.py). PhotonVision's tag
# model and multi-tag PnP take WPILib's order.
NAPA_TO_WPILIB = [1, 0, 3, 2]


class NapaAdapter:
    def __init__(self, family="tag36h11", **kw):
        from napa_vision import NapaDetector

        self.det = NapaDetector(family=family, threads=1, **kw)

    def detect(self, img):
        out = []
        for t in self.det.detect(img):
            c = np.asarray(t.corners, float)
            w = np.empty_like(c)
            w[NAPA_TO_WPILIB] = c
            out.append((int(t.tag_id), w))
        return out


def make(name, family="tag36h11"):
    if name == "photonvision":
        return PhotonVisionDetector(family)
    if name == "photonvision-m0":
        return PhotonVisionDetector(family, decision_margin=0)
    if name == "photonvision-d2":
        return PhotonVisionDetector(family, decimate=2)
    if name == "napa":
        return NapaAdapter(family)
    if name == "napa-fine":
        return NapaAdapter(family, fine_search=True)
    if name == "napa-edges":
        return NapaAdapter(family, fit_tag_edges=True)
    raise ValueError(f"unknown detector {name!r}; known: {', '.join(DETECTORS)}")


def _rows(root: Path, cam: int):
    return [
        ln.split(",")
        for ln in (root / "mav0" / f"cam{cam}" / "data.csv").read_text().splitlines()
        if ln and not ln.startswith("#")
    ]


def corner_truth(meta: dict) -> str:
    """'exact' when the tags were drawn from the ground truth, else 'map'."""
    if meta.get("source") in EXACT_SOURCES:
        return "exact"
    if any("inserted" in a.get("step", "") for a in meta.get("augmentations", [])):
        return "exact"
    return "map"


def _expected(tags, size, model, T, border_px=6, min_edge=None):
    """{id: (uv (4,2), decodable)} of tags facing the camera, in front, inside the image."""
    out, in_view = {}, set()
    for tag in tags:
        if np.dot(tag.pose[:3, 0], T[:3, 3] - tag.pose[:3, 3]) <= 0:
            continue
        uv, depth = model.project(T, tag.corners_world(size))
        if np.any(depth < 0.1):
            continue
        in_view.add(tag.id)
        if (
            np.any(uv < border_px)
            or np.any(uv[:, 0] > model.width - 1 - border_px)
            or np.any(uv[:, 1] > model.height - 1 - border_px)
        ):
            continue
        out[tag.id] = (
            uv,
            min(np.linalg.norm(np.roll(uv, -1, 0) - uv, axis=1)) >= min_edge,
        )
    return out, in_view


def _triangulated_edges(c0, c1, m0, m1, T_c1_c0):
    """Edge lengths (m) of a tag from its corners in both cameras."""
    n0 = cv2.undistortPoints(c0.reshape(-1, 1, 2), m0.K, m0.distortion).reshape(-1, 2)
    n1 = cv2.undistortPoints(c1.reshape(-1, 1, 2), m1.K, m1.distortion).reshape(-1, 2)
    X = cv2.triangulatePoints(np.eye(3, 4), T_c1_c0[:3], n0.T, n1.T)
    X = (X[:3] / X[3]).T
    return np.linalg.norm(np.roll(X, -1, 0) - X, axis=1), X[:, 2].mean()


def compare(
    root, detectors=DETECTORS, stride=1, max_frames=None, min_px_per_cell=4.5, log=print
) -> dict:
    from frcsim import videostore
    from frcsim.fields import _FAMILY_CELLS
    from frcsim.validate import camera_poses, read_field, read_sensor_yaml

    root = Path(root)
    meta = json.loads((root / "photonvision.json").read_text(encoding="utf-8"))
    family = meta.get("tag_family") or "tag36h11"
    size = float(meta.get("tag_size_m") or 0.1651)
    truth = corner_truth(meta)
    tags = read_field(root / "field.json")
    ids = {t.id for t in tags}
    tag_by_id = {t.id: t for t in tags}
    min_edge = min_px_per_cell * _FAMILY_CELLS[family][0]
    dets = {n: make(n, family) for n in detectors}
    models, T_BS = zip(
        *(read_sensor_yaml(root / "mav0" / f"cam{c}" / "sensor.yaml") for c in (0, 1))
    )
    T_c1_c0 = np.linalg.inv(T_BS[1]) @ T_BS[0]
    rows = {c: _rows(root, c) for c in (0, 1)}
    t1 = {int(r[0]): r[1].strip() for r in rows[1]}
    sel = rows[0][::stride]
    if max_frames:
        sel = sel[:max_frames]
    t_ns = np.array([int(r[0]) for r in sel], dtype=np.int64)
    poses = {c: camera_poses(root, c, t_ns)[0] for c in (0, 1)}
    st = {
        n: {
            "views": 0,
            "decodable": 0,
            "found_decodable": 0,
            "false_ids": 0,
            "corner_err": [],
            "edge_err_mm": [],
            "ms": [],
            "seen": set(),
            "unverified": 0,
        }
        for n in dets
    }
    rng = np.random.default_rng(0)
    for i, r in enumerate(sel):
        ts = int(r[0])
        frames = {0: r[1].strip(), 1: t1.get(ts)}
        found = {n: {} for n in dets}
        for c in (0, 1):
            if frames[c] is None:
                continue
            img = videostore.imread(
                root / "mav0" / f"cam{c}" / "data" / frames[c], cv2.IMREAD_GRAYSCALE
            )
            T = poses[c][i]
            ok_pose = np.all(np.isfinite(T))
            exp, in_view = (
                _expected(tags, size, models[c], T, min_edge=min_edge)
                if ok_pose
                else ({}, set())
            )
            for n in rng.permutation(list(dets)):
                d = dets[n]
                t0 = time.perf_counter()
                got = d.detect(img)
                st[n]["ms"].append((time.perf_counter() - t0) * 1e3)
                s = st[n]
                got_ids = set()
                for tid, corners in got:
                    s["views"] += 1
                    got_ids.add(tid)
                    found[n][(c, tid)] = corners
                    if tid not in ids or (
                        ok_pose and truth == "exact" and tid not in in_view
                    ):
                        s["false_ids"] += 1
                    elif truth == "map" and ok_pose:
                        uv, z = models[c].project(T, tag_by_id[tid].corners_world(size))
                        if (
                            np.all(z > 0)
                            and np.linalg.norm(uv.mean(0) - corners.mean(0)) < VERIFY_PX
                        ):
                            s["seen"].add((ts, c, tid))
                        else:
                            s["unverified"] += 1
                    elif truth == "exact" and tid in exp:
                        s["corner_err"].extend(
                            np.linalg.norm(corners - exp[tid][0], axis=1).tolist()
                        )
                dec = [k for k, (_, big) in exp.items() if big]
                s["decodable"] += len(dec)
                s["found_decodable"] += sum(k in got_ids for k in dec)
        for n in dets:
            for (c, tid), c0 in found[n].items():
                if c == 0 and (1, tid) in found[n]:
                    edges, z = _triangulated_edges(
                        c0, found[n][(1, tid)], models[0], models[1], T_c1_c0
                    )
                    if 0 < z < STEREO_MAX_M:
                        st[n]["edge_err_mm"].extend(((edges - size) * 1e3).tolist())
                        st[n].setdefault("edge_by_view", {})[(ts, tid)] = (
                            np.abs(edges - size) * 1e3
                        )
        if log and i % 200 == 0:
            log(f"[tags] {root.name}: frame {i + 1}/{len(sel)}")
    verified = set().union(*(s["seen"] for s in st.values())) if st else set()
    first = st[next(iter(dets))].get("edge_by_view", {})
    res = {
        "dataset": str(root),
        "corner_truth": truth,
        "family": family,
        "tag_size_m": size,
        "frames": len(sel),
        "detectors": {},
    }
    for n, s in st.items():
        ce, ee, ms = (
            np.array(s["corner_err"]),
            np.abs(np.array(s["edge_err_mm"])),
            np.array(s["ms"]),
        )
        res["detectors"][n] = {
            "tag_views": s["views"],
            "false_ids": s["false_ids"],
            "recall_decodable": (
                s["found_decodable"] / s["decodable"] if s["decodable"] else None
            ),
            "decodable_views": s["decodable"],
            "recall_verified": len(s["seen"]) / len(verified) if verified else None,
            "verified_views": len(verified),
            "unverified": s["unverified"],
            "corner_err_px": (
                None
                if not len(ce)
                else {
                    "mean": float(ce.mean()),
                    "median": float(np.median(ce)),
                    "p95": float(np.percentile(ce, 95)),
                }
            ),
            "stereo_edge_err_mm": (
                None
                if not len(ee)
                else {
                    "n_tags": len(ee) // 4,
                    "median": float(np.median(ee)),
                    "p95": float(np.percentile(ee, 95)),
                    "signed_median": float(np.median(s["edge_err_mm"])),
                }
            ),
            "stereo_edge_err_mm_common": _common(s.get("edge_by_view", {}), first),
            "ms_per_image": {
                "median": float(np.median(ms)),
                "p95": float(np.percentile(ms, 95)),
            },
        }
    return res


def _common(mine: dict, first: dict):
    views = set(mine) & set(first)
    if not views:
        return None
    e = np.concatenate([mine[v] for v in views])
    return {
        "n_tags": len(views),
        "median": float(np.median(e)),
        "p95": float(np.percentile(e, 95)),
    }


def table(results: list[dict]) -> str:
    # Recall: of decodable-size views where tags were drawn from the ground truth, else of the
    # verified views any detector found.
    lines = [
        "| Dataset | Detector | Tag views | Recall | False IDs | Corner err px (median / p95) | "
        "Stereo edge err mm (median / p95) | Same, on tags all found | ms/image (median) |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for r in results:
        for n, d in r["detectors"].items():
            rec = (
                d["recall_decodable"]
                if r["corner_truth"] == "exact"
                else d["recall_verified"]
            )
            ce, ee, ec = (
                d["corner_err_px"],
                d["stereo_edge_err_mm"],
                d["stereo_edge_err_mm_common"],
            )
            lines.append(
                f"| {Path(r['dataset']).name} | {n} | {d['tag_views']} | "
                f"{'-' if rec is None else f'{rec:.3f}'} | {d['false_ids']} | "
                f"{'-' if ce is None else f'{ce['median']:.3f} / {ce['p95']:.3f}'} | "
                f"{'-' if ee is None else f'{ee['median']:.1f} / {ee['p95']:.1f}'} | "
                f"{'-' if ec is None else f'{ec['median']:.1f} / {ec['p95']:.1f}'} | "
                f"{d['ms_per_image']['median']:.2f} |"
            )
    return "\n".join(lines)
