"""TUM-VI (512x512 EuRoC/DSO export) -> internal format (FORMAT.md).

TUM serves each sequence as dataset-<name>_512_16.tar with an ASL `mav0` folder (cam0, cam1,
imu0, mocap0) but no sensor.yaml files: the calibration is in `dso/camchain.yaml` (Kalibr,
T_cam_imu, equidistant fisheye) and `dso/imu_config.yaml`. Conversion hard-links mav0, writes
the sensor.yaml files, and copies mocap0 to state_groundtruth_estimate0. TUM's mocap0 already
gives the IMU's pose (it equals dso/gt_imu.csv), so the body frame is the IMU, as in EuRoC.

Only the room sequences have motion capture over the whole run; the corridor, magistrale,
outdoors and slides sequences have it only at the start and end.
"""

from __future__ import annotations

import json
import shutil
import tarfile
from pathlib import Path

import numpy as np
import yaml

from .euroc import _link_tree, _read_csv

# Python 3.12+: also refuse links and special files when extracting
_SAFE = {"filter": "data"} if hasattr(tarfile, "data_filter") else {}
LICENSE = "CC BY 4.0 (TUM Computer Vision Group)"
URL = "https://cdn2.vision.in.tum.de/tumvi/exported/euroc/512_16/dataset-{}_512_16.tar"
ROOMS = tuple(f"room{i}" for i in range(1, 7))
# The 512x512 export's cameras: uEye UI-3241LE-M-GL, global shutter, 16-bit PNGs of 8-bit
# linear data (TUM also ships a photometric calibration; it is not used here).
CAMERA = {
    "sensor": "UI-3241LE-M-GL",
    "color": "gray",
    "gamma": 1.0,
    "bit_depth": 16,
    "resolution": [512, 512],
}
_KEEP = ("mav0/", "dso/camchain.yaml", "dso/imu_config.yaml")


def unpack(tar_path: Path, out_dir: Path) -> Path:
    """Extract the parts conversion needs (mav0 and the two calibration files); returns the
    sequence folder."""
    tar_path, out_dir = Path(tar_path), Path(out_dir)
    root = out_dir.resolve()
    with tarfile.open(tar_path) as t:
        members = []
        for m in t:
            rel = m.name.split("/", 1)[1] if "/" in m.name else ""
            if not rel.startswith(_KEEP) or not (m.isfile() or m.isdir()):
                continue
            target = (out_dir / m.name).resolve()
            if root not in target.parents:
                raise RuntimeError(f"unsafe path in {tar_path}: {m.name}")
            members.append(m)
        t.extractall(out_dir, members=members, **_SAFE)
    return out_dir / members[0].name.split("/", 1)[0]


def sequence_name(seq_dir: Path) -> str:
    """dataset-room1_512_16 -> room1."""
    return Path(seq_dir).name.removeprefix("dataset-").removesuffix("_512_16")


def _camera_yaml(cam: dict) -> str:
    T_BS = np.linalg.inv(np.array(cam["T_cam_imu"], float))  # camera -> IMU (body)
    model = {"equidistant": "equidistant", "radtan": "radial-tangential"}[
        cam["distortion_model"]
    ]
    rows = ",\n         ".join(", ".join(f"{v:.17g}" for v in r) for r in T_BS)
    return (
        "sensor_type: camera\n"
        f"comment: TUM-VI {cam.get('rostopic', '')}\n"
        f"T_BS:\n  cols: 4\n  rows: 4\n  data: [{rows}]\n"
        "rate_hz: 20\n"
        f"resolution: {list(cam['resolution'])}\n"
        f"camera_model: {cam['camera_model']}\n"
        f"intrinsics: [{', '.join(f'{v:.17g}' for v in cam['intrinsics'])}]\n"
        f"distortion_model: {model}\n"
        f"distortion_coefficients: [{', '.join(f'{v:.17g}' for v in cam['distortion_coeffs'])}]\n"
    )


def _imu_yaml(cfg: dict) -> str:
    return (
        "sensor_type: imu\n"
        "comment: TUM-VI IMU (BMI160); noise from dso/imu_config.yaml (TUM's inflated Allan values)\n"
        "T_BS:\n  cols: 4\n  rows: 4\n  data: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, "
        "0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]\n"
        f"rate_hz: {cfg.get('update_rate', 200.0)}\n"
        f"gyroscope_noise_density: {cfg['gyroscope_noise_density']}\n"
        f"gyroscope_random_walk: {cfg['gyroscope_random_walk']}\n"
        f"accelerometer_noise_density: {cfg['accelerometer_noise_density']}\n"
        f"accelerometer_random_walk: {cfg['accelerometer_random_walk']}\n"
    )


def convert(seq_dir, dst, log=print) -> dict:
    """Convert one extracted TUM-VI sequence (dataset-<name>_512_16); returns photonvision.json."""
    seq_dir, dst = Path(seq_dir), Path(dst)
    name = sequence_name(seq_dir)
    mav = seq_dir / "mav0"
    for need in ("cam0/data.csv", "cam1/data.csv", "imu0/data.csv", "mocap0/data.csv"):
        if not (mav / need).exists():
            raise RuntimeError(f"{seq_dir}: missing mav0/{need}")
    chain = yaml.safe_load(
        (seq_dir / "dso" / "camchain.yaml").read_text(encoding="utf-8")
    )
    imu_cfg = yaml.safe_load(
        (seq_dir / "dso" / "imu_config.yaml").read_text(encoding="utf-8")
    )
    cams = {}
    for c in ("cam0", "cam1"):
        rows = _read_csv(mav / c / "data.csv")
        missing = [r[1] for r in rows if not (mav / c / "data" / r[1].strip()).exists()]
        if missing:
            raise RuntimeError(
                f"{seq_dir}: {len(missing)} {c} images listed but missing"
            )
        cams[c] = np.array([int(r[0]) for r in rows], dtype=np.int64)
    both = np.intersect1d(cams["cam0"], cams["cam1"])
    imu_t = np.array(
        [int(r[0]) for r in _read_csv(mav / "imu0" / "data.csv")], dtype=np.int64
    )
    gt_t = np.array(
        [int(r[0]) for r in _read_csv(mav / "mocap0" / "data.csv")], dtype=np.int64
    )

    if dst.exists():
        shutil.rmtree(dst)
    for sub in ("cam0", "cam1", "imu0"):
        _link_tree(mav / sub, dst / "mav0" / sub)
    (dst / "mav0" / "state_groundtruth_estimate0").mkdir(parents=True)
    shutil.copy2(
        mav / "mocap0" / "data.csv",
        dst / "mav0" / "state_groundtruth_estimate0" / "data.csv",
    )
    for c in ("cam0", "cam1"):
        (dst / "mav0" / c / "sensor.yaml").write_text(
            _camera_yaml(chain[c]), encoding="utf-8"
        )
    (dst / "mav0" / "imu0" / "sensor.yaml").write_text(
        _imu_yaml(imu_cfg), encoding="utf-8"
    )

    T0 = np.linalg.inv(np.array(chain["cam0"]["T_cam_imu"], float))
    T1 = np.linalg.inv(np.array(chain["cam1"]["T_cam_imu"], float))
    t0, t1 = cams["cam0"][0], cams["cam0"][-1]
    summary = {
        "frames": {
            "cam0": int(len(cams["cam0"])),
            "cam1": int(len(cams["cam1"])),
            "stereo_pairs": int(len(both)),
        },
        "duration_s": float((t1 - t0) * 1e-9),
        "camera_rate_hz": float((len(cams["cam0"]) - 1) / ((t1 - t0) * 1e-9)),
        "imu_rate_hz": float((len(imu_t) - 1) / ((imu_t[-1] - imu_t[0]) * 1e-9)),
        "gt_rate_hz": float((len(gt_t) - 1) / ((gt_t[-1] - gt_t[0]) * 1e-9)),
        "gt_covers_frames": float(
            np.mean((cams["cam0"] >= gt_t[0]) & (cams["cam0"] <= gt_t[-1]))
        ),
    }
    meta = {
        "format": "photonvision-vio-dataset",
        "version": 1,
        "source": "tum-vi",
        "license": LICENSE,
        "seed": None,
        "field_year": None,
        "stereo": {
            "trigger": "hardware",
            "baseline_m": float(np.linalg.norm(T0[:3, 3] - T1[:3, 3])),
        },
        "imu_model": None,
        "notes": f"TUM-VI {name} (512x512 export); ground truth: OptiTrack, IMU pose, own world frame (z up)",
        "sequence": name,
        "cameras": CAMERA,
        "conversion": summary,
    }
    (dst / "photonvision.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    log(
        f"[tumvi] {name}: {summary['frames']['stereo_pairs']} stereo pairs, {summary['duration_s']:.1f} s, "
        f"gt {summary['gt_rate_hz']:.0f} Hz covering {100 * summary['gt_covers_frames']:.0f}% of frames -> {dst}"
    )
    return meta
