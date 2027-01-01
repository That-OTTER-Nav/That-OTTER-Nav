"""Every FRC IMU on a rendered dataset's own motion.

The library's motion is rebuilt from its saved scenario (sim/scenario.yaml), exactly: planar path,
drivetrain vibration and impacts are analytic, so nothing is differentiated from sampled ground
truth. Each device of vio-core/imu-presets.json then reads that motion:

1. the true angular rate and specific force at INNER_HZ (the grid vibration is synthesized on),
   with vibration held to VIBRATION_LIMIT times its designed level (see BoundedVibration). Impacts
   are left as they are. Speed jumps where a match trace is cut mid-motion are felt as a push
   (see SpeedJumps);
2. clipped at the device's range, sample by sample: a collision saturates the sensor itself;
3. averaged over the device's output period, centered on its time stamp. The parts' real filters
   aren't published; averaging stands in for them, and keeps vibration above the output rate from
   aliasing as it would if the motion were only sampled;
4. the preset's scale, misalignment, bias, noise, quantization, fused yaw and time stamps
   (devTools/datasets/imu_models.py, the Python twin of vio-core's simulator).

    python -m frcsim.imudevices DATASET --device pigeon2 --out DIR
"""

from __future__ import annotations

import argparse
import sys
import zlib
from pathlib import Path

import numpy as np
import yaml
from scipy.interpolate import make_interp_spline
from scipy.ndimage import gaussian_filter1d
from scipy.signal import butter, sosfiltfilt

from . import disturbances as dist
from . import scenario as sc

DATASETS = Path(__file__).resolve().parents[2] / "datasets"
if str(DATASETS) not in sys.path:
    sys.path.insert(0, str(DATASETS))

import imu_models  # noqa: E402

INNER_HZ = 2000.0
RAW_DEVICES = ("systemcore", "pigeon3", "pigeon2", "pigeon1", "canandgyro", "navx3", "navx2-mxp",
               "navx-mxp", "adis16470", "adis16448")
HEADING_DEVICES = ("adxrs450",)
# The library's own preset names (frcsim/imu_presets.yaml) -> vio-core's
LIBRARY_NAMES = {"navx_mxp": "navx-mxp", "navx2_mxp": "navx2-mxp"}
MAX_REBUILD_ERROR_M = 1e-6
VIBRATION_LIMIT = 5.0  # x the designed RMS at the current speed
VIBRATION_FLOOR = 0.2  # of the level at 3 m/s, so a slow robot's own vibration is never clipped
# How hard the accelerometer shakes, as a share of the designed level at 3 m/s, and the speed (m/s) over
# which it builds up. The renders' motion has it grow with speed. In the logs of two swerve teams it does not:
# it is the same from 0.5 to 5 m/s (README, *IMU characterization*). Drivetrains not named here keep the
# renders' level: no log of a tank drive has an accelerometer.
VIBRATION_LEVEL = {"swerve": (0.55, 0.3)}


class BoundedVibration:
    """The dataset's vibration without its start/stop artifact.

    The tones' displacement follows speed through an envelope that is not smooth where the robot
    starts, stops or a match trace begins: the chassis moves by about a millimeter within 1-2 ms.
    The cameras can't see it, but as acceleration it is hundreds of g. Changing the generator would
    change the frozen library's motion, so only what the IMU feels is bounded.

    The accelerometer's shaking also gets the level of real robots (VIBRATION_LEVEL). What that adds is
    the acceleration of a motion of about a millimeter, so it adds up to no speed. The turning stays as
    rendered, as the images show it."""

    def __init__(self, inner, preset, scale, speed_fn, yaw_rate_fn):
        spec = dist.VIBRATION_PRESETS[preset] if isinstance(preset, str) else preset
        parts = [*spec["tones"], *spec["broadband"]]
        self.rms = {c: scale * np.sqrt(sum(p.get(c, 0.0) ** 2 for p in parts)) for c in dist._CHANNELS}
        # angular rate: each part's acceleration over its lowest angular frequency
        lo = [2 * np.pi * (p["band_hz"][0] if "band_hz" in p else p["hz_per_mps"]) for p in parts]
        self.rate = {c: scale * np.sqrt(sum((p.get(c, 0.0) / w) ** 2 for p, w in zip(parts, lo)))
                     for c in ("roll", "pitch", "yaw")}
        self.scrub = spec.get("scrub_gain", 0.0)
        self.inner, self.speed, self.yaw_rate = inner, speed_fn, yaw_rate_fn
        level = VIBRATION_LEVEL.get(preset) if isinstance(preset, str) else None
        self.added = self._added(*level) if level else None

    def _added(self, top, rise, rate_hz=500.0, below_hz=25.0):
        """Spline of the motion [m] between the rendered shaking and the one a real robot feels."""
        t = np.arange(self.inner.t0, self.inner.t_end, 1 / rate_hz)
        v = self.speed(t)
        ratio = top * -np.expm1(-v / rise) / np.clip(v / dist._REF_SPEED, 1e-3, 2.0)
        ratio = np.minimum(ratio, 3.0)  # or a robot about to start shakes too much
        pos = (gaussian_filter1d(ratio, 0.05 * rate_hz) - 1)[:, None] * self.inner.eval(t).dpos
        # Without the artifact above, which is far faster than the measured band of 4 to 22 Hz
        sos = butter(4, below_hz, fs=rate_hz, output="sos")
        return make_interp_spline(t, sosfiltfilt(sos, pos, axis=0), k=5)

    def eval(self, t):
        st = self.inner.eval(t)
        env = np.clip(self.speed(t) / dist._REF_SPEED, 0, 2.0)
        env = np.maximum(env + self.scrub * np.clip(np.abs(self.yaw_rate(t)), 0, 3.0), VIBRATION_FLOOR)
        for i, c in enumerate(("x", "y", "z")):
            lim = VIBRATION_LIMIT * self.rms[c] * env
            st.dacc[:, i] = np.clip(st.dacc[:, i], -lim, lim)
        if self.added:
            st.dacc += self.added(np.clip(t, self.inner.t0, self.inner.t_end), 2)
        for i, c in enumerate(("roll", "pitch", "yaw")):
            lim = VIBRATION_LIMIT * self.rms[c] * env
            st.deul_d2[:, i] = np.clip(st.deul_d2[:, i], -lim, lim)
            lim = VIBRATION_LIMIT * self.rate[c] * env
            st.deul_d1[:, i] = np.clip(st.deul_d1[:, i], -lim, lim)
        return st


class SpeedJumps:
    """The push behind each instant change of the planar speed.

    A replayed match window can start or end with the robot moving (up to 1.6 m/s). The video and
    the ground truth show that jump, but the motion's acceleration doesn't contain it, so an IMU
    would miss it. It is felt here over JUMP_S, about three camera frames."""

    JUMP_S = 0.05
    MIN_MPS = 0.02

    def __init__(self, planar, t0, t1, h=1.0 / INNER_HZ):
        t = np.arange(t0, t1, h)
        e = planar.eval(t)
        dv = np.diff(e.vxy, axis=0) - (e.axy[1:] + e.axy[:-1]) / 2 * h
        k = np.flatnonzero(np.linalg.norm(dv, axis=1) > self.MIN_MPS)
        self.jumps = [(t[i] + h / 2, dv[i]) for i in k]

    def eval(self, t):
        st = dist.DisturbanceState.zeros(len(t))
        for tj, dv in self.jumps:
            x = (t - tj) / self.JUMP_S
            st.dacc[:, :2] += np.where(np.abs(x) < 0.5, (1 + np.cos(2 * np.pi * x)) / self.JUMP_S, 0.0)[:, None] * dv
        return st


def rebuild(dataset) -> sc.Sim:
    """The dataset's simulation, checked against its ground truth."""
    dataset = Path(dataset)
    raw = yaml.safe_load((dataset / "sim" / "scenario.yaml").read_text(encoding="utf-8"))
    cams = raw["robot"]["cameras"]
    # A saved scenario holds the lens and what it resolved to; either defines the camera, and the
    # motion doesn't depend on it.
    if cams.get("lens") is not None:
        cams.pop("lens")
    cams.pop("cam1", None)
    sim = sc.build(sc.load(raw))
    g = ground_truth(dataset)
    st = sim.trajectory.body(g[:, 0] * 1e-9)
    err = float(np.abs(st.p - g[:, 1:4]).max())
    if err > MAX_REBUILD_ERROR_M:
        raise RuntimeError(f"{dataset}: the rebuilt motion is {err:.2g} m off the ground truth")
    tr = sim.trajectory
    vib = sim.cfg["disturbances"].get("vibration") or {}
    preset = vib.get("preset", "auto")
    if preset == "auto":
        preset = sim.cfg["robot"]["drivetrain"]
    tr.disturbances = [BoundedVibration(d, preset, float(vib.get("scale", 1.0)), tr.speed, tr.yaw_rate)
                       if isinstance(d, dist.Vibration) else d for d in tr.disturbances] + [SpeedJumps(tr.planar, sim.t0, sim.t1)]
    return sim


def ground_truth(dataset) -> np.ndarray:
    return np.loadtxt(Path(dataset) / "mav0" / "state_groundtruth_estimate0" / "data.csv", delimiter=",")


def true_readings(trajectory, t, period, gyro_range, accel_range):
    """Mean angular rate and specific force over [t - period/2, t + period/2], clipped inside, and
    the fraction of inner samples past the accelerometer's range."""
    m = max(1, int(round(period * INNER_HZ)))
    off = ((np.arange(m) + 0.5) / m - 0.5) * period
    st = trajectory.body((t[:, None] + off).ravel())
    w, f = st.omega_S, st.specific_force_S()
    over = float(np.mean(np.any(np.abs(f) > accel_range, axis=1))) if accel_range > 0 else 0.0
    if gyro_range > 0:
        w = np.clip(w, -gyro_range, gyro_range)
    if accel_range > 0:
        f = np.clip(f, -accel_range, accel_range)
    return w.reshape(len(t), m, 3).mean(1), f.reshape(len(t), m, 3).mean(1), over


def simulate(sim, device: str, seed: int):
    """(rows for imu0/data.csv or None, rows for imu0/heading.csv or None, preset, saturated share)."""
    preset = imu_models.load_preset(device)
    m, out = preset.model, preset.outputs
    rng = np.random.default_rng([seed & 0xFFFFFFFF, zlib.crc32(device.encode())])
    dt = 1.0 / m["rate_hz"]
    t = np.arange(sim.t0 + rng.uniform(0, dt), sim.t1, dt)  # the device's clock phase is its own
    w, f, over = true_readings(sim.trajectory, t, dt, m["gyro_range"], m["accel_range"])
    R = sim.trajectory.body(t).R
    yaw = np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0]))
    dev = imu_models.ImuSimulator(preset, seed=int(rng.integers(1 << 62)))
    raw, heading = [], []
    for k, tk in enumerate(t):
        s = dev.sample(int(round(tk * 1e9)), w[k], f[k], float(yaw[k]))
        if out.raw_gyro and out.raw_accel:
            raw.append((s.timestamp_ns, *s.gyro, *s.accel))
        if out.fused_yaw:
            heading.append((s.timestamp_ns, s.yaw))
    return raw or None, heading or None, preset, over


def write(sim, device: str, dst, seed: int) -> dict:
    """Write DST/{sensor.yaml, data.csv, heading.csv} for one device."""
    raw, heading, preset, over = simulate(sim, device, seed)
    dst = Path(dst)
    dst.mkdir(parents=True, exist_ok=True)
    m = preset.model
    (dst / "sensor.yaml").write_text(
        f"# {preset.device}: vio-core/imu-presets.json on the dataset's exact motion (frcsim/imudevices.py)\n"
        f"sensor_type: imu\ncomment: {device}\n"
        "T_BS:\n  cols: 4\n  rows: 4\n  data: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]\n"
        f"rate_hz: {m['rate_hz']:g}\n"
        f"gyroscope_noise_density: {m['gyro_noise_density']:g}\n"
        f"gyroscope_random_walk: {m['gyro_bias_random_walk']:g}\n"
        f"accelerometer_noise_density: {m['accel_noise_density']:g}\n"
        f"accelerometer_random_walk: {m['accel_bias_random_walk']:g}\n", encoding="utf-8")
    for name, rows, head in (
        ("data.csv", raw, "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                          "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]"),
        ("heading.csv", heading, "#timestamp [ns],yaw [rad]"),
    ):
        if rows is not None:
            with open(dst / name, "w", encoding="utf-8", newline="\n") as fh:
                fh.write(head + "\n")
                fh.writelines(f"{r[0]}," + ",".join(f"{x:.9f}" for x in r[1:]) + "\n" for r in rows)
    return {"device": device, "samples": len(raw or heading), "accel_saturated": over}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("dataset")
    ap.add_argument("--device", nargs="+", default=[*RAW_DEVICES, *HEADING_DEVICES])
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    sim = rebuild(a.dataset)
    for d in a.device:
        print(write(sim, d, Path(a.out) / d, seed=int(sim.cfg["seed"])))


if __name__ == "__main__":
    main()
