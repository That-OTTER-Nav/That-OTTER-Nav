"""PennCOSYVIO (VI-sensor stereo + IMU) -> internal format (FORMAT.md).

The VI-sensor tar holds, per sequence (as, af, bs, bf), left/right PNG frames with a timestamps
file, imu.txt (t, accel xyz, gyro xyz) and a ROS bag. Ground truth (pose.txt, ~30 Hz, from
AprilTags seen by the GoPro rig) is in the project's GitHub repo. Times are seconds from the
start of the recording on one clock; frame times are nominal (exactly 50 ms apart).

Frames: the ground truth is the pose of the rig body B (= GoPro C2), written as T^B_W, which
in the dataset's own notation maps B coordinates to world ones (so it is T_world_B). The site's
extrinsics T^B_X map B coordinates to sensor X's (T_X_B). The body frame here is the IMU, as in
EuRoC, so the ground truth becomes T_world_imu = T_world_B T_B_imu. A cross-correlation of the
ground truth's rotation rate with the gyro (devTools/datasets/README.md) finds zero lag and the
IMU axes within ~1 deg of these extrinsics.

Cameras: the site says its stereo calibration is poor and offers a Kalibr one (cam0/cam1
intrinsics, radial-tangential, and T_c1_c0); that is used for the stereo pair, with the site's
T_VL_B for where the left camera sits relative to the IMU.
"""

from __future__ import annotations

import json
import shutil
import tarfile
from pathlib import Path

import numpy as np
import yaml

# Python 3.12+: also refuse links and special files when extracting
_SAFE = {"filter": "data"} if hasattr(tarfile, "data_filter") else {}
LICENSE = "no license stated; cite Pfrommer et al., ICRA 2017 (PennCOSYVIO)"
URL = "https://visiondata.cis.upenn.edu/penncosyvio/tarfiles/visensor.tar"
CALIB_URL = "https://daniilidis-group.github.io/penncosyvio/docs/visensor_calib.zip"
GT_URL = "https://raw.githubusercontent.com/daniilidis-group/penncosyvio/master/data/ground_truth/{}/pose.txt"
# The site's tag map. One row per tag: ID, edge length (mm), center x y z (mm) in the ground
# truth's world frame, rotation as axis (3) and angle (rad). Corners are center + R (+-1, +-1, 0)
# edge / 2 (tools/matlab/find_points3d.m). Checked by projection through the ground-truth poses.
TAGS_URL = "https://raw.githubusercontent.com/daniilidis-group/penncosyvio/master/tools/misc/tags.txt"
TAG_FAMILY = "tag36h11"
SEQUENCES = ("as", "af", "bs", "bf")
CAMERA = {
    "sensor": "MT9V034",
    "color": "gray",
    "gamma": 1.0,
    "bit_depth": 8,
    "resolution": [752, 480],
}
# Frame times start at 0; shift everything by 1 s so no timestamp is 0.
T_OFFSET_NS = 1_000_000_000
# ADIS16448, as in EuRoC's VI-sensor (the site does not list noise figures).
IMU_NOISE = {
    "gyroscope_noise_density": 1.6968e-04,
    "gyroscope_random_walk": 1.9393e-05,
    "accelerometer_noise_density": 2.0e-3,
    "accelerometer_random_walk": 3.0e-3,
}

# From https://daniilidis-group.github.io/penncosyvio/extrinsic_calib/ : [R | t] of T^B_X,
# which maps rig-body (B) coordinates to sensor X's.
T_VL_B = np.array(
    [
        [0.9991687124, -0.0059124048, -0.0403351908, 0.0427],
        [0.0050322682, 0.9997477793, -0.0218873038, -0.1168],
        [0.0404544240, 0.0216661317, 0.9989464542, -0.0199],
    ]
)
T_VI_B = np.array(
    [
        [0.9989551739, -0.0016800380, -0.0456698809, -0.0310],
        [0.0005817624, 0.9997105684, -0.0240508012, -0.1257],
        [0.0456970689, 0.0239991032, 0.9986670221, -0.0171],
    ]
)


def _se3(m34) -> np.ndarray:
    T = np.eye(4)
    T[:3, :] = m34
    u, _, vt = np.linalg.svd(
        T[:3, :3]
    )  # the printed rotations carry 10 digits; re-orthonormalize
    T[:3, :3] = u @ vt
    return T


def quat_wxyz(R: np.ndarray) -> np.ndarray:
    """Rotation matrix -> unit quaternion (w, x, y, z), w >= 0."""
    m = R
    tr = np.trace(m)
    if tr > 0:
        s = 2 * np.sqrt(tr + 1)
        q = [
            0.25 * s,
            (m[2, 1] - m[1, 2]) / s,
            (m[0, 2] - m[2, 0]) / s,
            (m[1, 0] - m[0, 1]) / s,
        ]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0] * 4
        q[0] = (m[k, j] - m[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (m[j, i] + m[i, j]) / s
        q[1 + k] = (m[k, i] + m[i, k]) / s
    q = np.array(q)
    return q * (1 if q[0] >= 0 else -1) / np.linalg.norm(q)


def body_extrinsics(T_c1_c0: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """T_BS (camera -> IMU) for the left and right cameras."""
    T_imu_B = _se3(T_VI_B)
    T_imu_c0 = T_imu_B @ np.linalg.inv(_se3(T_VL_B))
    return T_imu_c0, T_imu_c0 @ np.linalg.inv(T_c1_c0)


def ground_truth(pose_txt: np.ndarray) -> np.ndarray:
    """pose.txt rows (t, 3x4 T_world_B row-major) -> rows (t_ns, p_xyz, q_wxyz) of the IMU pose."""
    T_B_imu = np.linalg.inv(_se3(T_VI_B))
    out = []
    for row in np.atleast_2d(pose_txt):
        T = np.eye(4)
        T[:3, :] = row[1:13].reshape(3, 4)
        T = T @ T_B_imu
        out.append(
            [round(row[0] * 1e9) + T_OFFSET_NS, *T[:3, 3], *quat_wxyz(T[:3, :3])]
        )
    return np.array(out)


# The map's tag frame to WPILib's (x out of the tag's face, y left, z up). The map lists corners in
# the reverse of the detector's order: detector corner k is the map's corner 3 - k.
_M_WPILIB_FROM_MAP = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]])


def tag_layout(tags_txt) -> tuple[dict, float]:
    """WPILib AprilTagFieldLayout (dict) of the site's tags in the world frame, and the tag size (m)."""
    rows = np.loadtxt(tags_txt, ndmin=2)
    sizes = np.unique(rows[:, 1])
    if len(sizes) != 1:
        raise ValueError(f"tags of several sizes: {sizes} mm")
    if len(np.unique(rows[:, 0])) != len(rows):
        raise ValueError("duplicate tag IDs")
    tags = []
    for r in rows:
        a = r[5:8] / np.linalg.norm(r[5:8])
        k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        R_map = np.eye(3) + np.sin(r[8]) * k + (1 - np.cos(r[8])) * (k @ k)
        w, x, y, z = quat_wxyz(R_map @ _M_WPILIB_FROM_MAP).tolist()
        px, py, pz = (r[2:5] * 1e-3).tolist()
        tags.append(
            {
                "ID": int(r[0]),
                "pose": {
                    "translation": {"x": px, "y": py, "z": pz},
                    "rotation": {"quaternion": {"W": w, "X": x, "Y": y, "Z": z}},
                },
            }
        )
    lo, hi = rows[:, 2:5].min(0) * 1e-3, rows[:, 2:5].max(0) * 1e-3
    field = {"length": float(hi[0] - lo[0]), "width": float(hi[1] - lo[1])}
    return {"tags": tags, "field": field}, float(sizes[0]) * 1e-3


def unpack(tar_path: Path, out_dir: Path) -> Path:
    """Extract the VI-sensor frames, IMU and timestamps (not the ROS bags or videos)."""
    tar_path, out_dir = Path(tar_path), Path(out_dir)
    root = out_dir.resolve()
    with tarfile.open(tar_path) as t:
        members = [
            m
            for m in t
            if (m.isfile() or m.isdir()) and not m.name.endswith((".bag", ".mp4"))
        ]
        for m in members:
            if root not in (out_dir / m.name).resolve().parents:
                raise RuntimeError(f"unsafe path in {tar_path}: {m.name}")
        t.extractall(out_dir, members=members, **_SAFE)
    return out_dir / "visensor"


def _camera_yaml(cam: dict, T_BS: np.ndarray, side: str) -> str:
    rows = ",\n         ".join(", ".join(f"{v:.17g}" for v in r) for r in T_BS)
    model = {"radtan": "radial-tangential", "equidistant": "equidistant"}[
        cam["distortion_model"]
    ]
    return (
        "sensor_type: camera\n"
        f"comment: PennCOSYVIO VI-sensor {side} (Kalibr intrinsics; site extrinsics)\n"
        f"T_BS:\n  cols: 4\n  rows: 4\n  data: [{rows}]\n"
        "rate_hz: 20\n"
        f"resolution: {list(cam['resolution'])}\n"
        f"camera_model: {cam['camera_model']}\n"
        f"intrinsics: [{', '.join(f'{v:.17g}' for v in cam['intrinsics'])}]\n"
        f"distortion_model: {model}\n"
        f"distortion_coefficients: [{', '.join(f'{v:.17g}' for v in cam['distortion_coeffs'])}]\n"
    )


def _link(src: Path, dst: Path):
    try:
        dst.hardlink_to(src)
    except OSError:
        shutil.copy2(src, dst)


def convert(seq_dir, gt_file, calib_yaml, dst, tags_txt=None, log=print) -> dict:
    """Convert one sequence folder (visensor/<as|af|bs|bf>) with its pose.txt and Kalibr
    visensor_calib.yaml; returns photonvision.json. With the site's tags.txt it also writes
    field.json, the tag map as a WPILib layout."""
    seq_dir, dst = Path(seq_dir), Path(dst)
    name = seq_dir.name
    calib = yaml.safe_load(Path(calib_yaml).read_text(encoding="utf-8"))
    T_c1_c0 = np.array(calib["cam1"]["T_cn_cnm1"], float)
    T_BS = body_extrinsics(T_c1_c0)
    if dst.exists():
        shutil.rmtree(dst)
    mav = dst / "mav0"
    stamps = {}
    for c, side in (("cam0", "left"), ("cam1", "right")):
        src = seq_dir / f"{side}_cam_frames"
        t = np.atleast_1d(np.loadtxt(src / "timestamps.txt"))
        (mav / c / "data").mkdir(parents=True)
        lines = ["#timestamp [ns],filename"]
        for k, tk in enumerate(t):
            f = f"frame_{k + 1:04d}.png"
            if not (src / f).exists():
                raise RuntimeError(f"{src}: {len(t)} timestamps but no {f}")
            ns = round(tk * 1e9) + T_OFFSET_NS
            _link(src / f, mav / c / "data" / f)
            lines.append(f"{ns},{f}")
        (mav / c / "data.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
        (mav / c / "sensor.yaml").write_text(
            _camera_yaml(calib[c], T_BS[int(c[-1])], side), encoding="utf-8"
        )
        stamps[c] = t
    imu = np.loadtxt(seq_dir / "imu.txt")
    (mav / "imu0").mkdir(parents=True)
    with open(mav / "imu0" / "data.csv", "w", encoding="utf-8", newline="\n") as f:
        f.write(
            "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
            "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n"
        )
        for r in imu:  # imu.txt: t, accel xyz, gyro xyz; ASL: t, gyro, accel
            f.write(
                f"{round(r[0] * 1e9) + T_OFFSET_NS},{r[4]:.9g},{r[5]:.9g},{r[6]:.9g},"
                f"{r[1]:.9g},{r[2]:.9g},{r[3]:.9g}\n"
            )
    (mav / "imu0" / "sensor.yaml").write_text(
        "sensor_type: imu\ncomment: PennCOSYVIO VI-sensor IMU (ADIS16448 noise figures, as EuRoC)\n"
        "T_BS:\n  cols: 4\n  rows: 4\n  data: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, "
        "0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]\nrate_hz: 200\n"
        + "".join(f"{k}: {v}\n" for k, v in IMU_NOISE.items()),
        encoding="utf-8",
    )
    gt = ground_truth(np.loadtxt(gt_file))
    (mav / "state_groundtruth_estimate0").mkdir(parents=True)
    with open(
        mav / "state_groundtruth_estimate0" / "data.csv",
        "w",
        encoding="utf-8",
        newline="\n",
    ) as f:
        f.write(
            "#timestamp [ns], p_RS_R_x [m], p_RS_R_y [m], p_RS_R_z [m], q_RS_w [], q_RS_x [], q_RS_y [], q_RS_z []\n"
        )
        for r in gt:
            f.write(f"{int(r[0])}," + ",".join(f"{v:.10f}" for v in r[1:]) + "\n")

    t = stamps["cam0"]
    gt_s = (gt[:, 0] - T_OFFSET_NS) * 1e-9
    summary = {
        "frames": {
            "cam0": int(len(t)),
            "cam1": int(len(stamps["cam1"])),
            "stereo_pairs": int(len(np.intersect1d(t, stamps["cam1"]))),
        },
        "duration_s": float(t[-1] - t[0]),
        "camera_rate_hz": float((len(t) - 1) / (t[-1] - t[0])),
        "imu_rate_hz": float((len(imu) - 1) / (imu[-1, 0] - imu[0, 0])),
        "gt_rate_hz": float((len(gt) - 1) / (gt_s[-1] - gt_s[0])),
        "gt_covers_frames": float(np.mean((t >= gt_s[0]) & (t <= gt_s[-1]))),
    }
    meta = {
        "format": "photonvision-vio-dataset",
        "version": 1,
        "source": "penncosyvio",
        "license": LICENSE,
        "seed": None,
        "field_year": None,
        "stereo": {
            "trigger": "hardware",
            "baseline_m": float(np.linalg.norm(T_c1_c0[:3, 3])),
        },
        "imu_model": None,
        "notes": (
            f"PennCOSYVIO {name}, VI-sensor; ground truth: AprilTags seen by the GoPro rig "
            "(about 10 cm), moved to the IMU; frame times nominal; times shifted +1 s"
        ),
        "sequence": name,
        "cameras": CAMERA,
        "conversion": summary,
    }
    if tags_txt is not None:
        layout, size = tag_layout(tags_txt)
        text = json.dumps(layout, indent=2)
        (dst / "field.json").write_text(text, encoding="utf-8")
        meta.update(tag_family=TAG_FAMILY, tag_size_m=size)
        meta["notes"] += f"; field.json: the site's {len(layout['tags'])} tags"
    (dst / "photonvision.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    log(
        f"[penncosyvio] {name}: {summary['frames']['stereo_pairs']} stereo pairs, {summary['duration_s']:.1f} s, "
        f"gt {summary['gt_rate_hz']:.0f} Hz covering {100 * summary['gt_covers_frames']:.0f}% of frames -> {dst}"
    )
    return meta
