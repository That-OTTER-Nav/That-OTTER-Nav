"""AprilTags + IMU, no wheels, on any FORMAT.md dataset with a tag map (field.json): two modes.

    tag_imu        PhotonVision's detector and multi-tag PnP in an IMU filter (tagfusion.fuse_imu)
    tag_imu_gyro   the same, but a frame that measures yaw worse than 1 deg takes it from the gyro

Both start at the ground-truth pose at the first frame ground truth covers. Detections are cached in
the results directory (_tags/<dataset>.npz), so the second mode doesn't read the images again.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import cv2
import numpy as np

from . import tagfusion
from .dataset import _csv

NOISE = ("gyroscope_noise_density", "gyroscope_random_walk", "accelerometer_noise_density", "accelerometer_random_walk")


def detections(ds, cache):
    """Rows (t_ns, cam, id, 8 corner px) of PhotonVision's detector over both cameras."""
    cache = Path(cache)
    if cache.exists():
        return np.load(cache)["d"]
    from frcsim import videostore

    from .tagdet import PhotonVisionDetector, _rows

    det = PhotonVisionDetector(ds.meta.get("tag_family") or "tag36h11")
    found = []
    for c in (0, 1):
        for r in _rows(ds.root, c):
            img = videostore.imread(ds.root / "mav0" / f"cam{c}" / "data" / r[1].strip(), cv2.IMREAD_GRAYSCALE)
            if img is None:
                raise RuntimeError(f"{ds.name}: cannot read cam{c} {r[1].strip()}")
            found.extend((int(r[0]), c, i, *px.ravel()) for i, px in det.detect(img))
    d = np.array(found, float).reshape(-1, 11)
    cache.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(cache, d=d)
    return d


def _position_solver(dets, world, m, T_BS):
    def solve(R_WB):
        got = tagfusion.tag_position(dets, world, m.K, m.distortion, R_WB @ T_BS[:3, :3])
        return None if got is None else (got[0] - R_WB @ T_BS[:3, 3], got[1])

    return solve


def measurements(ds, d, gyro_fallback):
    """fuse_imu's measurements from detection rows, and how many took their yaw from the gyro."""
    from frcsim.validate import read_field, read_sensor_yaml

    size = float(ds.meta.get("tag_size_m") or 0.1651)
    world = {t.id: t.corners_world(size) for t in read_field(ds.root / "field.json")}
    out, by_gyro = [], 0
    for c in (0, 1):
        path = ds.root / "mav0" / f"cam{c}" / "sensor.yaml"
        if "equidistant" in path.read_text(encoding="utf-8"):
            raise RuntimeError(f"{ds.name}: equidistant lenses are not supported here")
        m, T_BS = read_sensor_yaml(path)
        R = T_BS[:3, :3]
        Ad = np.block([[R, np.zeros((3, 3))], [tagfusion._skew(T_BS[:3, 3]) @ R, R]])
        e = d[d[:, 1] == c]
        for ts in np.unique(e[:, 0]):
            dets = [(int(r[2]), r[3:].reshape(4, 2)) for r in e[e[:, 0] == ts] if int(r[2]) in world]
            if not dets:
                continue
            got = tagfusion.tag_pose(dets, world, size, m.K, m.distortion)
            if got:
                X, C = got[0] @ np.linalg.inv(T_BS), Ad @ got[1] @ Ad.T
                up = X[2, :3]  # the world's vertical in the body frame: yaw is the rotation about it
                sigma = np.sqrt(up @ C[:3, :3] @ up)
                if not gyro_fallback or sigma < np.radians(tagfusion.YawTrust.MAX_SIGMA_DEG):
                    out.append((ts * 1e-9, X, C))
                    continue
            if gyro_fallback:
                out.append((ts * 1e-9, _position_solver(dets, world, m, T_BS), None))
                by_gyro += 1
    out.sort(key=lambda r: r[0])
    return out, by_gyro


def _run(ds, out, gyro_fallback):
    imu = ds.root / "mav0" / "imu0"
    if not (ds.root / "field.json").exists() or not (imu / "data.csv").exists():
        raise RuntimeError(f"{ds.name}: needs field.json and imu0/data.csv")
    out = Path(out)
    d = detections(ds, out.parent / "_tags" / f"{ds.name.replace('/', '__')}.npz")
    ms, by_gyro = measurements(ds, d, gyro_fallback)
    text = (imu / "sensor.yaml").read_text(encoding="utf-8")
    noise = [float(re.search(rf"^{k}:\s*(\S+)", text, re.M)[1]) for k in NOISE]
    t0 = max(min(f[0] for f in ds.frames.values() if len(f)) * 1e-9, ds.gt.t[0])
    g = ds.gt.interp([t0])
    T0 = np.eye(4)
    T0[:3, :3], T0[:3, 3] = g.R[0], g.p[0]
    est, used = tagfusion.fuse_imu(_csv(imu / "data.csv"), noise, ms, T0, t0)
    est.write_csv(out / "estimate.csv")
    (out / "tags.json").write_text(json.dumps({"measurements": len(ms), "yaw_from_gyro": by_gyro, "used": used}))


def tag_imu(ds, out):
    _run(ds, out, False)


def tag_imu_gyro(ds, out):
    _run(ds, out, True)
