"""FRC robot log collections and a uniform view of the channels the tools need.

The collections live outside the repository (default `D:/frc-log-collection`, override with the
FRC_LOG_ROOT environment variable), split by license:

    <root>/licensed/<owner>_<repo>   explicit license: may provide examples committed to the repo
    <root>/local/<owner>_<repo>      no license: used locally to learn parameters, never redistributed

`channels(path)` reads one log and returns whatever it has of: enabled/auto state, yaw (highest
rate available), pitch, roll, accelerometer, and the robot pose, in SI units and seconds.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .wpilog import WpiLog

G = 9.80665


def root() -> Path:
    return Path(os.environ.get("FRC_LOG_ROOT", "D:/frc-log-collection"))


@dataclass(frozen=True)
class Collection:
    name: str
    repo: str
    season: int
    license: str      # SPDX id, or "none"
    use: str          # "example" (explicit license) or "local" (learning parameters only)
    imu: str          # imu_presets.yaml name of the device the logs come from
    imu_source: str   # where the device was identified
    accel_unit: str = "g"  # unit of the logged accelerometer values ("g" or "m/s^2")

    @property
    def path(self) -> Path:
        return root() / ("licensed" if self.use == "example" else "local") / self.repo.replace("/", "_")

    def logs(self) -> list[Path]:
        # AdvantageKit replay outputs (*_sim.wpilog) duplicate the real log they replay.
        return sorted(p for p in self.path.rglob("*") if p.name.endswith((".wpilog", ".wpilog.gz"))
                      and not p.name.endswith(("_sim.wpilog", "_sim.wpilog.gz")))


COLLECTIONS = {c.name: c for c in [
    Collection("frc1257_2024", "FRC1257/2024-Logs", 2024, "Unlicense", "example", "navx_mxp",
               "FRC1257/2024-Robot GyroIOReal.java: navX-MXP (AHRS), polled by a 250 Hz odometry thread"),
    Collection("frc2204_2024", "frc2204/frc-2204-matches", 2024, "MIT", "example", "adis16470",
               "frc2204/frc-2024 GyroIO_ADIS.java: WPILib ADIS16470_IMU integrated yaw"),
    Collection("rar1741_2024", "RAR1741/RA24_LogFileArchive", 2024, "MIT", "example", "navx_mxp",
               "RAR1741/RA24_RobotCode SwerveDrive.java: navX (AHRS)"),
    Collection("rar1741_2023", "RAR1741/RA23_LogFileArchive", 2023, "BSD-3-Clause", "example", "navx_mxp",
               "RAR1741/RA23_RobotCode: navX (AHRS)"),
    Collection("whs3467_2026", "WHS-FRC-3467/logs-2026", 2026, "none", "local", "pigeon2",
               "WHS-FRC-3467 code: Pigeon2; yaw step 0.00275 deg = 360/2^17 (Pigeon 2 resolution)",
               accel_unit="m/s^2"),
    Collection("team2151_2026", "Team-2151-Progrraming-Room/Logs-2026-2027-Robot", 2026, "none", "local", "pigeon2",
               "Team 2151 2026 code has Pigeon2 and AHRS; yaw step 0.00275 deg = Pigeon 2 resolution"),
    Collection("stuypulse_2024", "StuyPulse/2024-robot-logs", 2024, "none", "local", "navx_mxp",
               "inferred: yaw step 0.01 deg and still-drift auto-zeroing match the navX logs"),
]}


@dataclass
class Channel:
    t: np.ndarray
    v: np.ndarray
    key: str = ""


@dataclass
class Channels:
    path: Path
    enabled: Channel | None = None   # 0/1 steps
    auto: Channel | None = None
    yaw: Channel | None = None       # rad, unwrapped, as logged (sample-and-hold where deduplicated)
    pitch: Channel | None = None     # rad
    roll: Channel | None = None
    accel: Channel | None = None     # (n, 3) m/s^2, NaN for axes the log lacks
    pose: Channel | None = None      # (n, 3) x, y, theta
    notes: list = field(default_factory=list)


def _deg(v):
    return np.radians(v)


# Candidate keys in order of preference: (key, kind, transform). The first one present wins.
YAW_HIGH = [("/Drive/Gyro/OdometryYawPositions", "/Drive/Gyro/OdometryYawTimestamps")]
YAW = [("/Drive/Gyro/YawPosition", None), ("/RealOutputs/SwerveDrive/GyroYaw", _deg),
       ("NT:/SmartDashboard/Swerve/Gyro/Angle (deg)", _deg), ("NT:/SmartDashboard/Drivetrain/Gyro/AngleDegrees", _deg)]
PITCH = [("/Drive/Gyro/PitchPosition", None), ("/RealOutputs/SwerveDrive/GyroPitch", _deg),
         ("NT:/SmartDashboard/Swerve/Gyro/Pitch (deg)", _deg)]
ROLL = [("/Drive/Gyro/RollPosition", None), ("NT:/SmartDashboard/Swerve/Gyro/Roll (deg)", _deg)]
ACCEL = [  # per axis (x, y, z) key lists, values in g
    ["/Drive/Gyro/XAcceleration", "NT:/SmartDashboard/Swerve/X Acceleration (Gs)"],
    ["/Drive/Gyro/YAcceleration", "NT:/SmartDashboard/Swerve/Y Acceleration (Gs)"],
    ["/Drive/Gyro/ZAcceleration", "NT:/SmartDashboard/Swerve/Z Acceleration (Gs)"],
]
POSE = ["/RealOutputs/Odometry/Odometry", "/RealOutputs/Odometry/Drive", "/RealOutputs/Odometry/Robot",
        "/RealOutputs/Odometry/PoseEstimation", "/RealOutputs/SwerveDrive/Pose",
        "NT:/SmartDashboard/Field/Odometry Pose", "NT:/SmartDashboard/Field/Odometry Pose2d",
        "NT:/SmartDashboard/Drivetrain/Pose"]
ENABLED = ["/DriverStation/Enabled", "DS:enabled"]
AUTO = ["/DriverStation/Autonomous", "DS:autonomous"]
FMS_CONTROL = ["NT:/FMSInfo/FMSControlData", "/FMSInfo/FMSControlData"]


def collection_of(path) -> Collection | None:
    p = Path(path).resolve()
    return next((c for c in COLLECTIONS.values() if c.path.resolve() in p.parents), None)


def channels(path) -> Channels:
    log = WpiLog(path)
    col = collection_of(path)
    accel_scale = 1.0 if col is not None and col.accel_unit == "m/s^2" else G
    have = log.entries
    want = set()
    for k, ts in YAW_HIGH:
        want |= {k, ts}
    for lst in (YAW, PITCH, ROLL):
        want |= {k for k, _ in lst}
    for lst in ACCEL:
        want |= set(lst)
    want |= set(POSE) | set(ENABLED) | set(AUTO) | set(FMS_CONTROL)
    s = log.read([k for k in want if k in have])
    out = Channels(Path(path))

    def scalar(key, tf=None):
        x = s[key]
        v = np.asarray(x.v, dtype=float).reshape(len(x.t), -1)[:, 0] if len(x.t) else np.zeros(0)
        return Channel(x.t, tf(v) if tf else v, key)

    def first(cands):
        for k, tf in cands:
            if k in s and len(s[k].t) > 1:
                return scalar(k, tf)
        return None

    # Yaw: prefer the high-rate odometry samples when their timestamps are logged.
    for k, ts in YAW_HIGH:
        if k in s and ts in s and len(s[ts].t) > 1:
            tt, vv = [], []
            for a, b in zip(_aligned(s[ts]), _aligned(s[k], s[ts].t)):
                if a is None or b is None:
                    continue
                a = np.atleast_1d(a).astype(float)
                b = np.atleast_1d(b).astype(float).reshape(-1)
                if len(a) == len(b):
                    tt.append(a)
                    vv.append(b)
            if tt:
                t = np.concatenate(tt)
                v = np.concatenate(vv)
                o = np.argsort(t, kind="stable")
                keep = np.r_[True, np.diff(t[o]) > 0]
                if keep.sum() > 100:
                    out.yaw = Channel(t[o][keep], v[o][keep], k)
    if out.yaw is None:
        out.yaw = first(YAW)
    if out.yaw is not None:
        out.yaw.v = np.unwrap(out.yaw.v)
    out.pitch = first(PITCH)
    out.roll = first(ROLL)

    axes = []
    for lst in ACCEL:
        axes.append(next((s[k] for k in lst if k in s and len(s[k].t) > 1), None))
    if any(a is not None for a in axes):
        t = max((a for a in axes if a is not None), key=lambda a: len(a.t)).t
        cols = []
        for a in axes:
            if a is None:
                cols.append(np.full(len(t), np.nan))
            else:
                cols.append(np.interp(t, a.t, np.asarray(a.v, dtype=float)) * accel_scale)
        out.accel = Channel(t, np.stack(cols, 1), ",".join(a.name for a in axes if a is not None))

    # Pose: the first candidate (wheel odometry before fused estimates) unless it is logged much
    # more sparsely than another candidate.
    poses = [k for k in POSE if k in s and len(s[k].t) > 1 and isinstance(s[k].v, np.ndarray)
             and s[k].v.ndim == 2 and s[k].v.shape[1] >= 3]
    if poses:
        most = max(len(s[k].t) for k in poses)
        k = next(k for k in poses if len(s[k].t) >= 0.5 * most)
        v = s[k].v[:, :3].copy()
        if np.nanmax(np.abs(v[:, 2])) > 2 * np.pi + 0.1:  # SmartDashboard Field2d: degrees
            v[:, 2] = np.radians(v[:, 2])
        out.pose = Channel(s[k].t, v, k)

    out.enabled = next((scalar(k) for k in ENABLED if k in s and len(s[k].t)), None)
    out.auto = next((scalar(k) for k in AUTO if k in s and len(s[k].t)), None)
    if out.enabled is None:
        k = next((k for k in FMS_CONTROL if k in s and len(s[k].t)), None)
        if k:
            c = scalar(k).v.astype(int)
            out.enabled = Channel(s[k].t, (c & 1).astype(float), k)
            out.auto = Channel(s[k].t, ((c >> 1) & 1).astype(float), k)
            out.notes.append("enabled/auto from FMSControlData")
    return out


def _aligned(series, t_ref=None):
    """Values of `series`, one per timestamp of t_ref (or its own), held from the latest sample at
    or before each time (None before the first). AdvantageKit logs a value only when it differs
    from the previous one, so a cycle with no record repeats the last value."""
    if t_ref is None:
        return list(series.v)
    i = np.searchsorted(series.t, np.asarray(t_ref) + 1e-9, side="right") - 1
    return [series.v[j] if j >= 0 else None for j in i]


def held(ch: Channel, t: np.ndarray) -> np.ndarray:
    """Sample-and-hold value of a step channel (e.g. enabled) at times t."""
    if ch is None or len(ch.t) == 0:
        return np.zeros(len(t))
    i = np.searchsorted(ch.t, t, side="right") - 1
    return np.where(i >= 0, ch.v[np.clip(i, 0, None)], 0.0)
