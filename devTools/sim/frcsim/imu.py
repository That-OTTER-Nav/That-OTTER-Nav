"""IMU synthesis from a trajectory: per-device noise, bias random walk, scale and misalignment,
saturation, quantization and transport (timestamp jitter, dropped samples).

Discrete model (Kalibr/EuRoC): at period dt,
    w_meas = M_g (w + b_g) + n_g,   n_g ~ N(0, sigma_g^2 / dt),  b_g += sigma_bg sqrt(dt) N(0, 1)
    f_meas = M_a (f + b_a) + n_a,   likewise
where M = (I + scale) * (I + misalignment). Saturation and quantization apply last. The true
biases are written into the ground truth (b_w, b_a columns), as in EuRoC.
"""

from __future__ import annotations

from dataclasses import dataclass
from importlib import resources

import numpy as np
import yaml

from .geometry import skew


def load_presets() -> dict:
    with resources.files(__package__).joinpath("imu_presets.yaml").open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def preset(name: str, overrides: dict | None = None) -> dict:
    presets = load_presets()
    if name not in presets:
        raise ValueError(f"unknown IMU preset {name!r}; have {sorted(presets)}")
    p = dict(presets[name])
    p["name"] = name
    # PyYAML (YAML 1.1) reads exponents without a dot, like 1e9, as strings.
    for k, v in list(p.items()):
        if isinstance(v, str) and k not in ("name", "description"):
            try:
                p[k] = float(v)
            except ValueError:
                pass
    for k, v in (overrides or {}).items():
        if isinstance(v, dict) and isinstance(p.get(k), dict):
            p[k] = {**p[k], **v}
        else:
            p[k] = v
    return p


@dataclass
class ImuStream:
    t_true: np.ndarray  # (N,) true sample times [s]
    t_stamp: np.ndarray  # (N,) stated timestamps [s] (after jitter), drops removed
    gyro: np.ndarray | None  # (N, 3) rad/s, or None when the device has no raw output
    accel: np.ndarray | None  # (N, 3) m/s^2
    heading: np.ndarray | None  # (N,) fused yaw [rad]
    heading_rate: np.ndarray | None
    bias_gyro: np.ndarray  # (N, 3) true biases at the samples
    bias_accel: np.ndarray
    params: dict


def _misalign(rng, sigma_deg, scale_sigma):
    m = np.eye(3) + skew(rng.normal(0, np.radians(sigma_deg), 3)) if sigma_deg else np.eye(3)
    s = np.diag(1.0 + rng.normal(0, scale_sigma, 3)) if scale_sigma else np.eye(3)
    return s @ m


def _bias_walk(rng, n, dt, sigma0, rw):
    b0 = rng.normal(0, sigma0, 3) if sigma0 else np.zeros(3)
    steps = rng.normal(0, rw * np.sqrt(dt), (n, 3)) if rw else np.zeros((n, 3))
    steps[0] = 0
    return b0 + np.cumsum(steps, axis=0)


def _quantize(x, lsb):
    return np.round(x / lsb) * lsb if lsb else x


def synthesize(trajectory, p: dict, t0: float, t1: float, rng: np.random.Generator) -> ImuStream:
    rate = float(p["rate_hz"])
    dt = 1.0 / rate
    phase = rng.uniform(0, dt)  # device clock phase relative to the cameras
    t = t0 + phase + np.arange(int(np.floor((t1 - t0 - phase) * rate)) + 1) * dt
    t = t[t <= t1]
    n = len(t)
    st = trajectory.body(t)
    outputs = set(p.get("outputs", ["raw"]))

    # Draw every random stream unconditionally, in a fixed order, so changing an output option
    # doesn't change the other streams for the same seed.
    Mg = _misalign(rng, p["misalignment_sigma_deg"], p["scale_sigma"])
    Ma = _misalign(rng, p["misalignment_sigma_deg"], p["scale_sigma"])
    bg = _bias_walk(rng, n, dt, p["gyro_bias_sigma"], p["gyro_random_walk"])
    ba = _bias_walk(rng, n, dt, p["accel_bias_sigma"], p["accel_random_walk"])
    ng = rng.normal(0, 1, (n, 3)) * p["gyro_noise_density"] / np.sqrt(dt)
    na = rng.normal(0, 1, (n, 3)) * p["accel_noise_density"] / np.sqrt(dt)
    nh = rng.normal(0, 1, n) * np.radians(p.get("heading_noise_deg", 0.0))
    tr = p.get("transport", {})
    jit = rng.normal(0, 1, n) * tr.get("timestamp_jitter_ms", 0.0) * 1e-3
    keep = rng.uniform(size=n) >= tr.get("drop_rate", 0.0)

    w = (st.omega_S + bg) @ Mg.T + ng
    f = (st.specific_force_S() + ba) @ Ma.T + na
    gmax = np.radians(p["gyro_range_dps"])
    amax = p["accel_range_g"] * 9.80665
    w = np.clip(_quantize(w, p["gyro_lsb"]), -gmax, gmax)
    f = np.clip(_quantize(f, p["accel_lsb"]), -amax, amax)

    heading = heading_rate = None
    if "heading" in outputs:
        # Fused yaw: true yaw plus the integral of the gyro bias about world-up, plus output noise.
        up_S = st.R[:, 2, :]  # world z expressed in S
        rate_err = np.einsum("ni,ni->n", bg, up_S)
        drift = np.concatenate([[0], np.cumsum(0.5 * (rate_err[1:] + rate_err[:-1]) * dt)])
        yaw_true = np.unwrap(np.arctan2(st.R[:, 1, 0], st.R[:, 0, 0]))
        heading = yaw_true + drift + nh
        heading = _quantize(heading, np.radians(p.get("heading_lsb_deg", 0.0)))
        heading_rate = np.einsum("ni,ni->n", w, up_S)

    order = np.argsort(t[keep] + jit[keep], kind="stable")
    sel = np.flatnonzero(keep)[order]
    return ImuStream(
        t_true=t[sel],
        t_stamp=(t + jit)[sel],
        gyro=w[sel] if "raw" in outputs else None,
        accel=f[sel] if "raw" in outputs else None,
        heading=heading[sel] if heading is not None else None,
        heading_rate=heading_rate[sel] if heading_rate is not None else None,
        bias_gyro=bg[sel],
        bias_accel=ba[sel],
        params=p,
    )


def sensor_yaml(p: dict) -> str:
    tr = p.get("transport", {})
    note = ("# Noise values partly measured from FRC robot logs; sources in imu_presets.yaml." if p.get("sources")
            else "# Placeholder noise values until the Phase 3 device models land (see imu_presets.yaml).")
    return (
        f"# IMU preset {p['name']}: {p.get('description', '')}\n"
        f"{note}\n"
        "sensor_type: imu\n"
        f"comment: {p['name']}\n"
        "T_BS:\n  cols: 4\n  rows: 4\n  data: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]\n"
        f"rate_hz: {p['rate_hz']:g}\n"
        f"gyroscope_noise_density: {p['gyro_noise_density']:g}\n"
        f"gyroscope_random_walk: {p['gyro_random_walk']:g}\n"
        f"accelerometer_noise_density: {p['accel_noise_density']:g}\n"
        f"accelerometer_random_walk: {p['accel_random_walk']:g}\n"
        f"outputs: [{', '.join(p.get('outputs', ['raw']))}]\n"
        f"gyro_range_dps: {p['gyro_range_dps']:g}\n"
        f"accel_range_g: {p['accel_range_g']:g}\n"
        f"transport_latency_ms: {tr.get('latency_ms', 0.0):g}\n"
        f"transport_timestamp_jitter_ms: {tr.get('timestamp_jitter_ms', 0.0):g}\n"
        f"transport_drop_rate: {tr.get('drop_rate', 0.0):g}\n"
    )
