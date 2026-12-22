"""EuRoC MAV -> internal format (FORMAT.md). EuRoC is the ASL layout the internal format is based on,
so conversion checks the sequence, hard-links its files (no second copy; falls back to copying
across filesystems), and adds photonvision.json.

ETH now serves EuRoC as one zip per environment (machine hall, Vicon room 1, Vicon room 2); a
bundle may hold the sequences as folders or as per-sequence zips. `unpack` handles both.
"""

from __future__ import annotations

import csv
import json
import os
import shutil
import zipfile
from pathlib import Path

import numpy as np
import yaml

from .registry import sequence_source


SKIP = (".bag",)  # ETH's bundles also carry each sequence as a ROS bag; the ASL zip is enough


def _wanted(name: str) -> bool:
    base = name.rstrip("/").rsplit("/", 1)[-1]
    return not (name.endswith(SKIP) or "__MACOSX" in name or base == ".DS_Store" or base.startswith("._"))


def unpack(bundle: Path, out_dir: Path, log=print) -> list[Path]:
    """Extract a bundle (and any per-sequence zips inside it), skipping ROS bags and macOS
    metadata; returns the sequence folders found."""
    bundle, out_dir = Path(bundle), Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    root = out_dir.resolve()
    with zipfile.ZipFile(bundle) as z:
        members = [i for i in z.infolist() if _wanted(i.filename)]
        for info in members:
            target = (out_dir / info.filename).resolve()
            if target != root and root not in target.parents:
                raise RuntimeError(f"unsafe path in {bundle}: {info.filename}")
        for info in members:
            if not (out_dir / info.filename).exists() or info.is_dir():
                z.extract(info, out_dir)
    for inner in sorted(out_dir.rglob("*.zip")):
        dest = inner.with_suffix("")
        if not dest.exists():
            log(f"[euroc] unpacking {inner.name}")
            unpack(inner, dest, log=log)
        inner.unlink()
    return find_sequences(out_dir)


def find_sequences(root: Path) -> list[Path]:
    """Folders that hold an ASL sequence (<seq>/mav0/cam0/data.csv)."""
    return sorted({p.parents[2] for p in Path(root).rglob("mav0/cam0/data.csv")})


def _read_csv(path: Path) -> np.ndarray:
    rows = [r for r in csv.reader(path.read_text(encoding="utf-8").splitlines()) if r and not r[0].startswith("#")]
    return rows


def _link_tree(src: Path, dst: Path):
    dst.mkdir(parents=True, exist_ok=True)
    for p in src.iterdir():
        q = dst / p.name
        if p.is_dir():
            _link_tree(p, q)
        elif not q.exists():
            try:
                os.link(p, q)
            except OSError:
                shutil.copy2(p, q)


def _sensor_yaml(path: Path) -> dict:
    text = path.read_text(encoding="utf-8")
    return yaml.safe_load("\n".join(ln for ln in text.splitlines() if not ln.startswith("%")))


def convert(seq_dir, dst, name: str | None = None, log=print) -> dict:
    """Convert one EuRoC sequence folder; returns a summary (also stored in photonvision.json)."""
    seq_dir, dst = Path(seq_dir), Path(dst)
    name = name or seq_dir.name
    mav = seq_dir / "mav0"
    for need in ("cam0/data.csv", "cam1/data.csv", "cam0/sensor.yaml", "cam1/sensor.yaml", "imu0/data.csv"):
        if not (mav / need).exists():
            raise RuntimeError(f"{seq_dir}: missing mav0/{need}")
    cams = {}
    for c in ("cam0", "cam1"):
        rows = _read_csv(mav / c / "data.csv")
        missing = [r[1] for r in rows if not (mav / c / "data" / r[1].strip()).exists()]
        if missing:
            raise RuntimeError(f"{seq_dir}: {len(missing)} {c} images listed but missing, e.g. {missing[:3]}")
        cams[c] = np.array([int(r[0]) for r in rows], dtype=np.int64)
    both = np.intersect1d(cams["cam0"], cams["cam1"])
    imu = np.array([[float(x) for x in r] for r in _read_csv(mav / "imu0" / "data.csv")])
    gt_path = mav / "state_groundtruth_estimate0" / "data.csv"
    gt = np.array([[float(x) for x in r[:8]] for r in _read_csv(gt_path)]) if gt_path.exists() else None
    if dst.exists():
        shutil.rmtree(dst)
    _link_tree(mav, dst / "mav0")
    T = [np.array(_sensor_yaml(mav / c / "sensor.yaml")["T_BS"]["data"], float).reshape(4, 4) for c in ("cam0", "cam1")]
    baseline = float(np.linalg.norm(T[0][:3, 3] - T[1][:3, 3]))
    t0, t1 = cams["cam0"][0], cams["cam0"][-1]
    covered = None
    if gt is not None:
        g0, g1 = int(gt[0, 0]), int(gt[-1, 0])
        covered = float(np.mean((cams["cam0"] >= g0) & (cams["cam0"] <= g1)))
    try:
        src = sequence_source(name)
        license_, cam_meta = src.license, dict(src.camera)
    except KeyError:
        license_, cam_meta = "see the EuRoC MAV dataset terms", {"color": "gray", "gamma": 1.0}
    summary = {
        "frames": {"cam0": int(len(cams["cam0"])), "cam1": int(len(cams["cam1"])), "stereo_pairs": int(len(both))},
        "duration_s": float((t1 - t0) * 1e-9),
        "camera_rate_hz": float((len(cams["cam0"]) - 1) / ((t1 - t0) * 1e-9)),
        "imu_rate_hz": float((len(imu) - 1) / ((imu[-1, 0] - imu[0, 0]) * 1e-9)),
        "gt_rate_hz": float((len(gt) - 1) / ((gt[-1, 0] - gt[0, 0]) * 1e-9)) if gt is not None else None,
        "gt_covers_frames": covered,
    }
    meta = {
        "format": "photonvision-vio-dataset",
        "version": 1,
        "source": "euroc",
        "license": license_,
        "seed": None,
        "field_year": None,
        "stereo": {"trigger": "hardware", "baseline_m": baseline},
        "imu_model": None,
        "notes": f"EuRoC MAV {name}; ground truth: Vicon/Leica in its own world frame (z up)",
        "sequence": name,
        "cameras": cam_meta,
        "conversion": summary,
    }
    (dst / "photonvision.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    log(f"[euroc] {name}: {summary['frames']['stereo_pairs']} stereo pairs, {summary['duration_s']:.1f} s, "
        f"cam {summary['camera_rate_hz']:.1f} Hz, imu {summary['imu_rate_hz']:.0f} Hz, "
        f"gt {summary['gt_rate_hz'] or 0:.0f} Hz covering {100 * (covered or 0):.0f}% of frames -> {dst}")
    return meta
