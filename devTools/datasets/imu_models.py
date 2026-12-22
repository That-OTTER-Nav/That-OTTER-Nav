"""FRC/FTC IMU device models for synthesizing imu0 streams (Phase 3, step 4).

The Python twin of vio-core's ``vio/imu/Imu.h``: it reads the same
``vio-core/imu-presets.json`` and draws the same random stream, so a dataset
built here with a seed matches what the C++ simulator gives for that seed, on
every platform. See the "about" block of the presets file for units.

    from imu_models import ImuSimulator, load_preset
    sim = ImuSimulator(load_preset("systemcore"), seed=1)
    sample = sim.sample(t_ns, gyro_true, accel_true, yaw_true)
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

PRESETS_PATH = Path(__file__).resolve().parents[2] / "vio-core" / "imu-presets.json"
GRAVITY = 9.80665

MODEL_FIELDS = (
    "rate_hz",
    "latency_s",
    "gyro_range",
    "gyro_lsb",
    "gyro_noise_density",
    "gyro_bias_random_walk",
    "gyro_initial_bias",
    "gyro_scale_error",
    "gyro_misalignment",
    "accel_range",
    "accel_lsb",
    "accel_noise_density",
    "accel_bias_random_walk",
    "accel_initial_bias",
    "accel_scale_error",
    "yaw_drift",
    "yaw_noise",
)


@dataclass
class ImuOutputs:
    raw_gyro: bool = False
    raw_accel: bool = False
    fused_yaw: bool = False
    fused_quaternion: bool = False
    timestamped: bool = False
    gyro_z_only: bool = False


@dataclass
class ImuPreset:
    name: str
    device: str
    transport: str
    outputs: ImuOutputs
    model: dict[str, float]
    provenance: dict[str, dict] = field(default_factory=dict)


def _parse(p: dict) -> ImuPreset:
    o = p["outputs"]
    outputs = ImuOutputs(
        raw_gyro=bool(o["raw_gyro"]),
        raw_accel=bool(o["raw_accel"]),
        fused_yaw=bool(o["fused_yaw"]),
        fused_quaternion=bool(o["fused_quaternion"]),
        timestamped=bool(o["timestamped"]),
        gyro_z_only=o.get("gyro_axes") == "z",
    )
    name = p["name"]
    model, prov = p["model"], p["provenance"]
    for f in MODEL_FIELDS:
        if f not in model:
            raise ValueError(f"preset {name}: model lacks {f}")
        if name != "ideal" and f not in prov:
            raise ValueError(f"preset {name}: no provenance for {f}")
    if model["rate_hz"] <= 0:
        raise ValueError(f"preset {name}: rate_hz must be > 0")
    return ImuPreset(
        name=name,
        device=p["device"],
        transport=p["transport"],
        outputs=outputs,
        model={f: float(model[f]) for f in MODEL_FIELDS},
        provenance=prov,
    )


def load_presets(path: Path | str = PRESETS_PATH) -> list[ImuPreset]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("format") != "photonvision-vio-imu-presets":
        raise ValueError(f"{path}: not a photonvision-vio-imu-presets file")
    return [_parse(p) for p in data["presets"]]


def load_preset(name: str, path: Path | str = PRESETS_PATH) -> ImuPreset:
    for p in load_presets(path):
        if p.name == name:
            return p
    raise KeyError(f"{path}: no IMU preset named {name}")


_MASK64 = (1 << 64) - 1


class Rng:
    """splitmix64 + Box-Muller: the same stream as vio::Rng in C++."""

    def __init__(self, seed: int):
        self._state = seed & _MASK64
        self._spare: float | None = None

    def next_u64(self) -> int:
        self._state = (self._state + 0x9E3779B97F4A7C15) & _MASK64
        z = self._state
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & _MASK64
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & _MASK64
        return z ^ (z >> 31)

    def uniform(self) -> float:
        return (self.next_u64() >> 11) * 2.0**-53

    def normal(self) -> float:
        if self._spare is not None:
            s, self._spare = self._spare, None
            return s
        u1 = self.uniform()
        while u1 <= 0.0:
            u1 = self.uniform()
        u2 = self.uniform()
        r = math.sqrt(-2.0 * math.log(u1))
        a = 2.0 * 3.14159265358979323846 * u2
        self._spare = r * math.sin(a)
        return r * math.cos(a)

    def normal3(self) -> np.ndarray:
        x = self.normal()
        y = self.normal()
        z = self.normal()
        return np.array([x, y, z])


def _hat(v: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def exp_so3(w: np.ndarray) -> np.ndarray:
    theta = float(np.linalg.norm(w))
    W = _hat(w)
    if theta < 1e-12:
        return np.eye(3) + W
    return (
        np.eye(3)
        + math.sin(theta) / theta * W
        + (1.0 - math.cos(theta)) / theta**2 * (W @ W)
    )


def wrap_angle(a: float) -> float:
    # As vio::WrapAngle, to the last bit: [-pi, pi)
    k_pi = 3.14159265358979323846
    a = math.fmod(a + k_pi, 2.0 * k_pi)
    if a < 0.0:
        a += 2.0 * k_pi
    return a - k_pi


def _round_half_away(x: float) -> float:
    # std::round, not Python's round-half-to-even
    return math.copysign(math.floor(abs(x) + 0.5), x)


def _quantize(v: float, lsb: float) -> float:
    return _round_half_away(v / lsb) * lsb if lsb > 0 else v


def _saturate(v: float, rng: float) -> float:
    return max(-rng, min(rng, v)) if rng > 0 else v


def specific_force(R_world_body: np.ndarray, accel_world: np.ndarray) -> np.ndarray:
    """What an accelerometer reads: R^T (a_world - g), g = (0, 0, -9.80665)."""
    return R_world_body.T @ (np.asarray(accel_world) + np.array([0.0, 0.0, GRAVITY]))


@dataclass
class ImuSample:
    timestamp_ns: int
    gyro: np.ndarray | None  # rad/s, body frame, or None
    accel: np.ndarray | None  # m/s^2, body frame, or None
    yaw: float | None  # rad, or None


class ImuSimulator:
    """Mirror of vio::ImuSimulator. Draws in exactly the same order."""

    def __init__(self, preset: ImuPreset, seed: int):
        self.preset = preset
        m = preset.model
        self._rng = Rng(seed)
        self._gyro_error = self._sensor_error(
            m["gyro_scale_error"], m["gyro_misalignment"]
        )
        self._accel_error = self._sensor_error(m["accel_scale_error"], 0.0)
        self.gyro_bias = m["gyro_initial_bias"] * self._rng.normal3()
        self.accel_bias = m["accel_initial_bias"] * self._rng.normal3()
        self._yaw_rate_error = m["yaw_drift"] * self._rng.normal()
        self._yaw_scale = 1.0 + m["gyro_scale_error"] * self._rng.normal()
        self._yaw_error = 0.0
        self._unwrapped_yaw = 0.0
        self._last_yaw: float | None = None
        self._last_ns: int | None = None

    def _sensor_error(self, scale_sigma: float, misalignment_sigma: float):
        scale = np.eye(3)
        for i in range(3):
            scale[i, i] += scale_sigma * self._rng.normal()
        return scale @ exp_so3(misalignment_sigma * self._rng.normal3())

    def arrival_ns(self, t_ns: int) -> int:
        return t_ns + int(self.preset.model["latency_s"] * 1e9)

    def sample(self, t_ns: int, gyro_true, accel_true, yaw_true: float) -> ImuSample:
        m, out = self.preset.model, self.preset.outputs
        dt = (t_ns - self._last_ns) * 1e-9 if self._last_ns is not None else 0.0
        self._last_ns = t_ns
        if dt > 0.0:
            root = math.sqrt(dt)
            self.gyro_bias = (
                self.gyro_bias + m["gyro_bias_random_walk"] * root * self._rng.normal3()
            )
            self.accel_bias = (
                self.accel_bias
                + m["accel_bias_random_walk"] * root * self._rng.normal3()
            )
            self._yaw_error += self._yaw_rate_error * dt
        root_rate = math.sqrt(m["rate_hz"])

        gyro = accel = yaw = None
        if out.raw_gyro:
            g = (
                self._gyro_error @ np.asarray(gyro_true, dtype=float)
                + self.gyro_bias
                + m["gyro_noise_density"] * root_rate * self._rng.normal3()
            )
            if out.gyro_z_only:
                g[0] = g[1] = 0.0
            gyro = np.array(
                [_quantize(_saturate(x, m["gyro_range"]), m["gyro_lsb"]) for x in g]
            )
        if out.raw_accel:
            a = (
                self._accel_error @ np.asarray(accel_true, dtype=float)
                + self.accel_bias
                + m["accel_noise_density"] * root_rate * self._rng.normal3()
            )
            accel = np.array(
                [_quantize(_saturate(x, m["accel_range"]), m["accel_lsb"]) for x in a]
            )
        if out.fused_yaw:
            if self._last_yaw is None:
                self._unwrapped_yaw = yaw_true
            else:
                self._unwrapped_yaw += wrap_angle(yaw_true - self._last_yaw)
            self._last_yaw = yaw_true
            yaw = wrap_angle(
                self._unwrapped_yaw * self._yaw_scale
                + self._yaw_error
                + m["yaw_noise"] * self._rng.normal()
            )
        stamp = t_ns if out.timestamped else self.arrival_ns(t_ns)
        return ImuSample(stamp, gyro, accel, yaw)
