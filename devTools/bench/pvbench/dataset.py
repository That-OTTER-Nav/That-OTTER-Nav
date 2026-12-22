"""Reading a FORMAT.md dataset for evaluation, and which tags the cameras could see.

Tag visibility is geometric: a tag is in view at a frame when its four corners project inside the
image (6 px border), it faces the camera, and its smallest edge is at least 4.5 px per cell
(36 px for 36h11), the size at which the stock detector decodes it. Occlusion by structures and
other robots is not modelled, and frames a camera dropped are not views. The visibility is used
only to define *when* tags came back into view (tag-reacquisition time); it does not depend on any
estimator.
"""

from __future__ import annotations

import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .traj import Trajectory

SIM = Path(__file__).resolve().parents[2] / "sim"
if str(SIM) not in sys.path:
    sys.path.insert(0, str(SIM))

MIN_PX_PER_CELL = 4.5
FAMILY_CELLS = {"tag36h11": 8, "tag16h5": 6}


def _csv(path):
    return np.loadtxt(path, delimiter=",", comments="#", ndmin=2)


def frame_times(root: Path, cam: int) -> np.ndarray:
    p = Path(root) / "mav0" / f"cam{cam}" / "data.csv"
    if not p.exists():
        return np.zeros(0)
    rows = [ln.split(",")[0] for ln in p.read_text(encoding="utf-8").splitlines() if ln and not ln.startswith("#")]
    return np.array([int(r) for r in rows], dtype=np.int64)


@dataclass
class Dataset:
    root: Path
    meta: dict
    gt: Trajectory | None
    duration_s: float
    frames: dict = field(default_factory=dict)  # cam -> frame times (ns)

    @classmethod
    def load(cls, root):
        root = Path(root)
        meta_p = root / "photonvision.json"
        meta = json.loads(meta_p.read_text(encoding="utf-8")) if meta_p.exists() else {}
        gt_p = root / "mav0" / "state_groundtruth_estimate0" / "data.csv"
        gt = None
        if gt_p.exists():
            a = _csv(gt_p)
            gt = Trajectory(a[:, 0] * 1e-9, a[:, 1:4], a[:, 4:8])
        frames = {c: frame_times(root, c) for c in (0, 1)}
        ts = [f for f in frames.values() if len(f)]
        if ts:
            duration = float(max(f[-1] for f in ts) - min(f[0] for f in ts)) * 1e-9
        else:
            duration = float(gt.t[-1] - gt.t[0]) if gt is not None else 0.0
        return cls(root, meta, gt, duration, frames)

    @property
    def name(self):
        r = self.root
        return f"{r.parent.name}/{r.name}" if r.name.startswith("v") and r.name[1:].isdigit() else r.name

    def odometry(self):
        p = self.root / "mav0" / "odometry0" / "data.csv"
        return _csv(p) if p.exists() else None

    def heading(self):
        p = self.root / "mav0" / "imu0" / "heading.csv"
        return _csv(p) if p.exists() else None

    def T_body_chassis(self):
        """Body (IMU) -> chassis transform from odometry0/sensor.yaml, or identity."""
        import yaml

        p = self.root / "mav0" / "odometry0" / "sensor.yaml"
        if not p.exists():
            return np.eye(4)
        d = yaml.safe_load(p.read_text(encoding="utf-8"))
        return np.asarray(d["T_BS"]["data"], float).reshape(4, 4)

    def visibility(self) -> dict | None:
        """{cam: (frame times s, number of tags in view)}, or None without field.json."""
        if not (self.root / "field.json").exists():
            return None
        from frcsim.validate import camera_poses, read_field, read_sensor_yaml

        tags = read_field(self.root / "field.json")
        size = float(self.meta.get("tag_size_m") or 0.1651)
        min_edge = MIN_PX_PER_CELL * FAMILY_CELLS.get(self.meta.get("tag_family") or "tag36h11", 8)
        out = {}
        for c, tns in self.frames.items():
            if not len(tns):
                continue
            model, _ = read_sensor_yaml(self.root / "mav0" / f"cam{c}" / "sensor.yaml")
            T_wc, _ = camera_poses(self.root, c, tns)
            n = np.zeros(len(tns), int)
            for tag in tags:
                corners = tag.corners_world(size)
                normal, center = tag.pose[:3, 0], tag.pose[:3, 3]
                for k, T in enumerate(T_wc):
                    if np.dot(normal, T[:3, 3] - center) <= 0:
                        continue
                    uv, depth = model.project(T, corners)
                    if np.any(depth < 0.1):
                        continue
                    if (np.any(uv < 6) or np.any(uv[:, 0] > model.width - 7) or np.any(uv[:, 1] > model.height - 7)):
                        continue
                    if min(np.linalg.norm(np.roll(uv, -1, 0) - uv, axis=1)) >= min_edge:
                        n[k] += 1
            out[c] = (tns * 1e-9, n)
        return out
