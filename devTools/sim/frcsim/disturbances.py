"""Chassis disturbances: drivetrain vibration and impacts.

Both add to the chassis position (world frame) and ZYX Euler angles, with analytic first and
second derivatives, so the IMU sees exactly the motion the ground truth and cameras see.

Vibration is synthesized on a 2 kHz grid (tonal components locked to wheel and motor speed, plus
broadband carpet/structure noise), then fitted with a quintic interpolating spline. The spline is
the definition of the vibration, so its derivatives are consistent by construction.

Impacts have a closed form: a velocity change dv that rises over a few milliseconds (the "high-g
spike", peak acceleration peak_g) and decays with recover_s as the robot recovers, plus
angular-rate kicks of the same shape.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.interpolate import make_interp_spline

G = 9.80665

# Vibration presets. Tonal components: frequency per (m/s) of chassis speed (wheel or motor
# rotation) and the RMS acceleration they reach at 3 m/s; channels: z [m/s^2], roll/pitch/yaw
# [rad/s^2], x/y [m/s^2] (horizontal translation). Broadband: a band [Hz] with RMS at 3 m/s.
# The swerve 4-22 Hz band is fitted to robot logs; the rest are starting points (the logs sample
# at 50 Hz and cannot see above 25 Hz).
VIBRATION_PRESETS = {
    "none": {"tones": [], "broadband": []},
    "swerve": {
        # 4 in wheels: 1 / (pi * 0.1016 m) = 3.13 Hz per m/s; L3-ish 6.12:1 -> motor 19 Hz per m/s.
        "tones": [
            {"hz_per_mps": 3.13, "z": 0.4, "roll": 0.5, "pitch": 0.5, "yaw": 0.2},
            {"hz_per_mps": 19.2, "z": 1.5, "roll": 2.0, "pitch": 2.0, "yaw": 1.0},
            {"hz_per_mps": 38.4, "z": 0.8, "roll": 1.0, "pitch": 1.0, "yaw": 0.5},
        ],
        "broadband": [
            {"band_hz": [60, 250], "z": 2.0, "roll": 4.0, "pitch": 4.0, "yaw": 2.0},
            # Fitted to FRC robot logs (Phase 4): accelerometer PSD while driving, 2-25 Hz, after
            # the device filter, is ~3.1 m/s^2 RMS per horizontal axis (WHS-FRC-3467 2026 Pigeon 2,
            # StuyPulse 2024) and ~6.4 m/s^2 vertical (StuyPulse only), spread evenly over
            # 4-22 Hz. These amplitudes reproduce that on the busiest 30 s of a real teleop trace
            # (traces/frc2204_2024_cada_q59_teleop.csv, 1-31 s, smooth_s 0.5). Real vibration
            # grows less than linearly with speed, so slow scenarios get somewhat less than measured.
            {"band_hz": [4, 22], "x": 4.0, "y": 4.0, "z": 9.8},
        ],
    },
    "tank": {
        # 6 in wheels, chain or belt, drop-center scrub when turning (see scrub_gain).
        "tones": [
            {"hz_per_mps": 2.09, "z": 0.6, "roll": 0.8, "pitch": 1.0, "yaw": 0.3},
            {"hz_per_mps": 16.0, "z": 1.2, "roll": 1.5, "pitch": 1.5, "yaw": 0.8},
        ],
        "broadband": [{"band_hz": [30, 200], "z": 2.5, "roll": 4.0, "pitch": 5.0, "yaw": 2.0}],
        "scrub_gain": 1.5,
    },
}

_CHANNELS = ("z", "roll", "pitch", "yaw", "x", "y")
_REF_SPEED = 3.0


@dataclass
class DisturbanceState:
    dpos: np.ndarray
    dvel: np.ndarray
    dacc: np.ndarray
    deul: np.ndarray
    deul_d1: np.ndarray
    deul_d2: np.ndarray

    @classmethod
    def zeros(cls, n):
        z = np.zeros((n, 3))
        return cls(z, z.copy(), z.copy(), z.copy(), z.copy(), z.copy())

    def __iadd__(self, o):
        for k in ("dpos", "dvel", "dacc", "deul", "deul_d1", "deul_d2"):
            setattr(self, k, getattr(self, k) + getattr(o, k))
        return self


class Vibration:
    def __init__(self, preset, scale, t0, t1, speed_fn, yaw_rate_fn, rng, rate_hz=2000.0):
        spec = VIBRATION_PRESETS[preset] if isinstance(preset, str) else preset
        self.t0 = t0
        n = int(np.ceil((t1 - t0) * rate_hz)) + 8
        t = t0 + np.arange(n) / rate_hz
        dt = 1.0 / rate_hz
        speed = speed_fn(t)
        dist = np.concatenate([[0], np.cumsum(0.5 * (speed[1:] + speed[:-1]) * dt)])
        env = np.clip(speed / _REF_SPEED, 0, 2.0)
        scrub = spec.get("scrub_gain", 0.0) * np.clip(np.abs(yaw_rate_fn(t)), 0, 3.0)
        pos = np.zeros((n, 6))  # z [m], roll, pitch, yaw [rad], x, y [m]
        for tone in spec["tones"]:
            phase0 = rng.uniform(0, 2 * np.pi, 4)
            if tone.get("x") or tone.get("y"):
                phase0 = np.r_[phase0, rng.uniform(0, 2 * np.pi, 2)]
            else:
                phase0 = np.r_[phase0, 0.0, 0.0]
            k = tone["hz_per_mps"]
            ph = 2 * np.pi * k * dist
            w = np.maximum(2 * np.pi * k * speed, 2 * np.pi * 1.0)
            for c, ch in enumerate(_CHANNELS):
                amp = scale * tone.get(ch, 0.0) * np.sqrt(2) * env  # RMS -> peak
                pos[:, c] += -amp / w**2 * np.sin(ph + phase0[c])
        for band in spec["broadband"]:
            lo, hi = band["band_hz"]
            f = np.fft.rfftfreq(n, dt)
            sel = (f >= lo) & (f <= hi)
            for c, ch in enumerate(_CHANNELS):
                rms = scale * band.get(ch, 0.0)
                if rms == 0:
                    continue
                spec_c = np.zeros(len(f), complex)
                spec_c[sel] = rng.normal(size=sel.sum()) + 1j * rng.normal(size=sel.sum())
                a = np.fft.irfft(spec_c, n)
                a *= rms / max(np.std(a), 1e-12)
                x = np.fft.irfft(np.where(sel, np.fft.rfft(a) / -((2 * np.pi * np.maximum(f, 1e-9)) ** 2), 0), n)
                pos[:, c] += x * (env + scrub)
        self.spline = make_interp_spline(t, pos, k=5)
        self.t_end = t[-1]

    def eval(self, t) -> DisturbanceState:
        tc = np.clip(t, self.t0, self.t_end)
        p, d1, d2 = self.spline(tc), self.spline(tc, 1), self.spline(tc, 2)
        st = DisturbanceState.zeros(len(t))
        st.dpos[:, 2], st.dvel[:, 2], st.dacc[:, 2] = p[:, 0], d1[:, 0], d2[:, 0]
        st.dpos[:, :2], st.dvel[:, :2], st.dacc[:, :2] = p[:, 4:6], d1[:, 4:6], d2[:, 4:6]
        st.deul[:] = p[:, 1:4]
        st.deul_d1[:] = d1[:, 1:4]
        st.deul_d2[:] = d2[:, 1:4]
        return st


@dataclass
class Impact:
    t: float
    dv_mps: float = 0.5  # horizontal velocity change
    direction_deg: float = 0.0  # world-frame direction of the push
    peak_g: float = 8.0
    recover_s: float = 0.25
    # Angular-rate kicks [deg/s] about (roll, pitch, yaw), same rise and recovery.
    kick_dps: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    vertical_mps: float = 0.0  # small bounce
    # The driver steers back onto the path over about this long (0: the robot stays displaced).
    return_s: float = 0.0
    hop_mps: float = 0.0  # upward speed of the wheels on the side that is hit (terrain.Ride)
    tip_mps: float = 0.0  # the same for the far side: a low blow tips the robot over the wheels it lands on
    rise_s: float | None = None  # rise time of the push; default: what reaches peak_g

    def _shape(self, t):
        """The push (see _pulse) and, with return_s, a slow opposite one that undoes its displacement."""
        tr = self.rise_s or 0.5 * max(abs(self.dv_mps), 1e-3) / (self.peak_g * G)
        h = self._pulse(t, tr, self.recover_s)
        if self.return_s > 0:
            area = lambda tr, td: td - 2 / (1 / tr + 1 / td) + 1 / (2 / tr + 1 / td)
            back = (0.5 * self.return_s, 0.5 * self.return_s)
            k = area(tr, self.recover_s) / area(*back)
            h = tuple(a - k * b for a, b in zip(h, self._pulse(t, *back)))
        return h

    def _pulse(self, t, tr, td):
        """h, its integral H and dh/dt for h(tau) = (1 - exp(-tau/tr))^2 exp(-tau/td), tau >= 0.

        The squared rise makes the acceleration continuous (it starts at zero and peaks at about
        0.5 / tr near tau = tr ln 2), so a sampled IMU sees the spike without a discontinuity.
        Expanded: h = sum_i c_i exp(-tau / T_i) with c = (1, -2, 1), 1/T = (1/td, 1/tr + 1/td,
        2/tr + 1/td).
        """
        tau = np.maximum(t - self.t, 0.0)
        on = t >= self.t
        h = np.zeros_like(tau)
        H = np.zeros_like(tau)
        dh = np.zeros_like(tau)
        for c, inv in ((1.0, 1 / td), (-2.0, 1 / tr + 1 / td), (1.0, 2 / tr + 1 / td)):
            e = np.exp(-tau * inv)
            h += c * e
            H += c * (1 - e) / inv
            dh += -c * inv * e
        return h * on, H * on, dh * on

    def eval(self, t) -> DisturbanceState:
        h, H, dh = self._shape(t)
        d = np.radians(self.direction_deg)
        dirv = np.array([np.cos(d) * self.dv_mps, np.sin(d) * self.dv_mps, self.vertical_mps])
        k = np.radians(np.asarray(self.kick_dps, dtype=float))
        st = DisturbanceState.zeros(len(t))
        st.dpos[:] = H[:, None] * dirv
        st.dvel[:] = h[:, None] * dirv
        st.dacc[:] = dh[:, None] * dirv
        st.deul[:] = H[:, None] * k
        st.deul_d1[:] = h[:, None] * k
        st.deul_d2[:] = dh[:, None] * k
        return st


class HandTilt:
    """Someone tips the robot (or holds the camera rig) while recording: slow roll and pitch swings up
    to about `deg`, and a lift of up to `lift_m`, starting and ending level over `ease_s`."""

    def __init__(self, deg, lift_m, t0, t1, rng, ease_s=1.5):
        t = np.arange(t0, t1 + 0.02, 0.02)
        u = np.clip(np.minimum(t - t0, t1 - t) / ease_s, 0, 1)
        env = u**3 * (10 - 15 * u + 6 * u**2)
        f, ph = rng.uniform([0.18, 0.31, 0.15, 0.27, 0.12], [0.24, 0.39, 0.21, 0.35, 0.18]), rng.uniform(0, 2 * np.pi, 5)
        w = np.sin(2 * np.pi * f * (t - t0)[:, None] + ph)
        a = np.radians(deg)
        cols = [a * (0.65 * w[:, 0] + 0.35 * w[:, 1]), a * (0.65 * w[:, 2] + 0.35 * w[:, 3]), lift_m * 0.5 * (1 + w[:, 4])]
        self.t0, self.t1 = t[0], t[-1]
        self.spline = make_interp_spline(t, env[:, None] * np.stack(cols, 1), k=5)

    def eval(self, t) -> DisturbanceState:
        tc = np.clip(t, self.t0, self.t1)
        st = DisturbanceState.zeros(len(t))
        for k, (pos, eul) in enumerate(((st.dpos, st.deul), (st.dvel, st.deul_d1), (st.dacc, st.deul_d2))):
            v = self.spline(tc, k)
            eul[:, :2] = v[:, :2]
            pos[:, 2] = v[:, 2]
        return st


def random_impacts(rng, t0, t1, rate_hz, dv_range=(0.2, 1.0), peak_g_range=(3.0, 12.0), kick_dps=60.0,
                   return_s=0.0, hop_range=None):
    """Poisson impacts over [t0, t1) with random direction and strength. With hop_range, a hit rocks
    the robot by throwing up its wheels (terrain.Ride) and only its yaw is kicked."""
    out = []
    t = t0
    while True:
        t += rng.exponential(1.0 / rate_hz)
        if t >= t1:
            return out
        out.append(
            Impact(
                t=float(t),
                dv_mps=float(rng.uniform(*dv_range)),
                direction_deg=float(rng.uniform(0, 360)),
                peak_g=float(rng.uniform(*peak_g_range)),
                kick_dps=[float(x) for x in rng.normal(0, kick_dps, 3) * ([0, 0, 1.0] if hop_range else [0.2, 0.2, 1.0])],
                return_s=return_s,
                hop_mps=float(rng.uniform(*hop_range)) if hop_range else 0.0,
            )
        )
