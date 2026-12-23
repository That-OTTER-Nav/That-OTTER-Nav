"""Read FRC robot logs (WPILib DataLog `.wpilog`, plain or gzipped): AdvantageKit logs and
NetworkTables captures alike.

    log = WpiLog(path)                         # lists entries, reads nothing else
    log.find(r"gyro|yaw")                       # entry names matching a regex
    s = log.read(["/Drive/Gyro/YawVelocityRadPerSec", "/RealOutputs/Odometry/Robot"])
    s["/RealOutputs/Odometry/Robot"].t          # seconds (log timestamps)
    s["/RealOutputs/Odometry/Robot"].v          # (n, 3) x, y, theta for struct:Pose2d

Values come back as numpy arrays: numbers (n,), number arrays (n, k) when every sample has the
same length (else a list), WPILib structs decoded to (n, fields) or (n, count, fields) for struct
arrays. Strings and raw values stay lists.
"""

from __future__ import annotations

import gzip
import re
import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# WPILib struct layouts as flat float64 fields (all are doubles, little endian).
STRUCT_FIELDS = {
    "Rotation2d": ["rad"],
    "Translation2d": ["x", "y"],
    "Pose2d": ["x", "y", "rad"],
    "Twist2d": ["dx", "dy", "dtheta"],
    "Transform2d": ["x", "y", "rad"],
    "ChassisSpeeds": ["vx", "vy", "omega"],
    "SwerveModuleState": ["speed", "rad"],
    "SwerveModulePosition": ["distance", "rad"],
    "Translation3d": ["x", "y", "z"],
    "Quaternion": ["w", "x", "y", "z"],
    "Rotation3d": ["qw", "qx", "qy", "qz"],
    "Pose3d": ["x", "y", "z", "qw", "qx", "qy", "qz"],
    "Transform3d": ["x", "y", "z", "qw", "qx", "qy", "qz"],
}


@dataclass
class Series:
    name: str
    type: str
    t: np.ndarray  # seconds
    v: object      # np.ndarray or list
    fields: list | None = None


class WpiLog:
    def __init__(self, path):
        from wpiutil.log import DataLogReader

        self.path = Path(path)
        data = self.path.read_bytes()
        if self.path.suffix == ".gz":
            data = gzip.decompress(data)
        self._data = data
        self._reader = DataLogReader(data, str(self.path))
        if not self._reader.isValid():
            raise ValueError(f"{path}: not a WPILib data log")
        self.entries = {}  # name -> type
        self._ids = {}     # entry id -> name
        for rec in self._reader:
            if rec.isStart():
                s = rec.getStartData()
                self.entries[s.name] = s.type
                self._ids[s.entry] = s.name

    def find(self, pattern: str) -> list[str]:
        rx = re.compile(pattern, re.I)
        return sorted(n for n in self.entries if rx.search(n) and "/.schema/" not in n)

    def read(self, names) -> dict[str, Series]:
        names = [n for n in names if n in self.entries]
        want = {i: n for i, n in self._ids.items() if n in names}
        ts = {n: [] for n in names}
        vs = {n: [] for n in names}
        get = {n: _getter(self.entries[n]) for n in names}
        for rec in self._reader:
            if rec.isControl():
                continue
            n = want.get(rec.getEntry())
            if n is None:
                continue
            try:
                v = get[n](rec)
            except (TypeError, ValueError, struct.error):
                continue
            ts[n].append(rec.getTimestamp())
            vs[n].append(v)
        out = {}
        for n in names:
            typ = self.entries[n]
            t = np.asarray(ts[n], dtype=np.float64) * 1e-6
            v, fields = _stack(typ, vs[n])
            out[n] = Series(n, typ, t, v, fields)
        return out


def _getter(typ: str):
    base = typ.removeprefix("struct:").removesuffix("[]")
    if typ.startswith("struct:") and base in STRUCT_FIELDS:
        k = len(STRUCT_FIELDS[base])
        many = typ.endswith("[]")

        def f(rec):
            raw = bytes(rec.getRaw())
            a = np.frombuffer(raw, dtype="<f8")
            if many:
                return a[: len(a) // k * k].reshape(-1, k)
            if len(a) != k:
                raise ValueError("size")
            return a
        return f
    return {
        "double": lambda r: r.getDouble(), "float": lambda r: r.getFloat(), "int64": lambda r: r.getInteger(), "int": lambda r: r.getInteger(),
        "boolean": lambda r: r.getBoolean(), "string": lambda r: r.getString(), "json": lambda r: r.getString(),
        "double[]": lambda r: np.asarray(r.getDoubleArray()), "float[]": lambda r: np.asarray(r.getFloatArray()),
        "int64[]": lambda r: np.asarray(r.getIntegerArray()), "int[]": lambda r: np.asarray(r.getIntegerArray()), "boolean[]": lambda r: np.asarray(r.getBooleanArray()),
        "string[]": lambda r: list(r.getStringArray()),
    }.get(typ, lambda r: bytes(r.getRaw()))


def _stack(typ: str, vals):
    base = typ.removeprefix("struct:").removesuffix("[]")
    fields = STRUCT_FIELDS.get(base) if typ.startswith("struct:") else None
    if typ in ("double", "float", "int64", "int", "boolean"):
        return np.asarray(vals, dtype=np.float64), None
    if vals and isinstance(vals[0], np.ndarray):
        shapes = {a.shape for a in vals}
        if len(shapes) == 1:
            return np.stack(vals).astype(np.float64), fields
    return vals, fields
