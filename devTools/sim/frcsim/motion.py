"""Planar robot motion: scripted paths and replayed teleop traces, with swerve or tank heading.

Every motion source evaluates position, velocity and acceleration analytically (no numerical
differentiation of positions), so the synthesized IMU stream integrates back to the ground truth.

A scripted path is a list of segments; the robot stops at the end of each segment. Within a
segment, waypoints are joined by a C2 cubic spline reparameterized by arc length, and the speed
profile respects max speed, max acceleration and a lateral-acceleration (curvature) limit. The
profile is piecewise constant-acceleration in arc length, integrated exactly, so s, s' and s''
are mutually consistent.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline, make_interp_spline


MIN_TURN_S = 0.2  # the least time to turn in place between two segments


def wrap_angle(a):
    """Wrap radians to [-pi, pi)."""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


@dataclass
class PlanarState:
    """Arrays of shape (N, 2) for xy and (N,) for yaw, with first and second time derivatives."""

    xy: np.ndarray
    vxy: np.ndarray
    axy: np.ndarray
    yaw: np.ndarray
    dyaw: np.ndarray
    ddyaw: np.ndarray


class _Segment:
    def __init__(self, waypoints, v_max, a_max, a_lat, ds=0.01, reverse=False):
        w = np.asarray(waypoints, dtype=float)
        if w.ndim != 2 or w.shape[1] != 2 or len(w) < 2:
            raise ValueError("a segment needs at least two [x, y] waypoints")
        self.reverse = reverse
        chord = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(w, axis=0), axis=1))])
        if np.any(np.diff(chord) <= 0):
            raise ValueError("repeated waypoint in segment")
        sp = CubicSpline(chord, w, bc_type="natural")
        # Arc length by dense quadrature, then refit x(s), y(s) on ~5 cm knots.
        u = np.linspace(0, chord[-1], max(2000, int(chord[-1] / 0.002)))
        speed = np.linalg.norm(sp(u, 1), axis=1)
        s_of_u = np.concatenate([[0], np.cumsum(0.5 * (speed[1:] + speed[:-1]) * np.diff(u))])
        self.length = float(s_of_u[-1])
        n_knots = max(4, int(np.ceil(self.length / 0.05)) + 1)
        s_k = np.linspace(0, self.length, n_knots)
        u_k = np.interp(s_k, s_of_u, u)
        self.curve = CubicSpline(s_k, sp(u_k))

        # Speed profile on a uniform s grid.
        n = max(2, int(np.ceil(self.length / ds)) + 1)
        s = np.linspace(0, self.length, n)
        h = s[1] - s[0]
        kappa = np.abs(self._curvature(s))
        vlim = np.minimum(v_max, np.sqrt(a_lat / np.maximum(kappa, 1e-9)))
        v = vlim.copy()
        v[0] = v[-1] = 0.0
        for i in range(n - 1):
            v[i + 1] = min(v[i + 1], np.sqrt(v[i] ** 2 + 2 * a_max * h))
        for i in range(n - 2, -1, -1):
            v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * a_max * h))
        self.s_grid = s
        self.v_grid = v
        self.a_cell = (v[1:] ** 2 - v[:-1] ** 2) / (2 * h)  # constant accel per cell
        dt = 2 * h / np.maximum(v[1:] + v[:-1], 1e-12)
        self.t_grid = np.concatenate([[0], np.cumsum(dt)])
        self.duration = float(self.t_grid[-1])
        # Continuous tangent: 2*pi offsets per s-grid cell, so heading never jumps.
        d1 = self.curve(s, 1)
        raw = np.arctan2(d1[:, 1], d1[:, 0])
        self._tan_unwrapped = np.unwrap(raw)
        self.chain_offset = 0.0  # set by ScriptedPath so consecutive segments join smoothly
        self.start_tangent = float(raw[0]) + (np.pi if reverse else 0.0)
        self.end_tangent = float(np.unwrap(raw)[-1]) + (np.pi if reverse else 0.0)

    def _curvature(self, s):
        d1, d2 = self.curve(s, 1), self.curve(s, 2)
        return (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.maximum(np.linalg.norm(d1, axis=1) ** 3, 1e-12)

    def s_of_t(self, t):
        """Exact piecewise-quadratic arc length, speed and acceleration at local times t."""
        t_raw = np.asarray(t, dtype=float)
        t = np.clip(t_raw, 0, self.duration)
        i = np.clip(np.searchsorted(self.t_grid, t, side="right") - 1, 0, len(self.a_cell) - 1)
        tau = t - self.t_grid[i]
        a = self.a_cell[i]
        v0 = self.v_grid[i]
        s = self.s_grid[i] + v0 * tau + 0.5 * a * tau**2
        sd = v0 + a * tau
        # At rest before the start and after the end.
        a = np.where((t_raw < 0) | (t_raw >= self.duration), 0.0, a)
        return np.minimum(s, self.length), np.maximum(sd, 0.0), a

    def eval(self, t):
        s, sd, sdd = self.s_of_t(t)
        c0, c1, c2, c3 = (self.curve(s, k) for k in range(4))
        xy = c0
        vxy = c1 * sd[:, None]
        axy = c2 * (sd**2)[:, None] + c1 * sdd[:, None]
        # Tangent heading and its derivatives (curve is unit speed in s up to refit error).
        raw = np.arctan2(c1[:, 1], c1[:, 0])
        approx = np.interp(s, self.s_grid, self._tan_unwrapped)
        tangent = raw + 2 * np.pi * np.round((approx - raw) / (2 * np.pi)) + self.chain_offset
        cross = c1[:, 0] * c2[:, 1] - c1[:, 1] * c2[:, 0]
        n2 = np.maximum(np.sum(c1 * c1, axis=1), 1e-12)
        kappa = cross / n2  # d(tangent)/ds
        dcross = c1[:, 0] * c3[:, 1] - c1[:, 1] * c3[:, 0]
        dn2 = 2 * np.sum(c1 * c2, axis=1)
        dkappa = (dcross * n2 - cross * dn2) / n2**2
        if self.reverse:
            tangent = tangent + np.pi
        return xy, vxy, axy, tangent, kappa * sd, dkappa * sd**2 + kappa * sdd


class ScriptedPath:
    """Segments driven in order, stopping (and optionally pausing) between them."""

    def __init__(self, segments, drivetrain, heading, max_speed, max_accel, max_lateral_accel, pause_s=0.0,
                 start_time_s=0.0):
        if drivetrain not in ("swerve", "tank"):
            raise ValueError(f"drivetrain must be swerve or tank, not {drivetrain}")
        self.drivetrain = drivetrain
        self.segments = []
        self.starts = []
        t = float(start_time_s)
        for seg in segments:
            wp = seg["waypoints"] if isinstance(seg, dict) else seg
            rev = bool(seg.get("reverse", False)) if isinstance(seg, dict) else False
            sg = _Segment(
                wp,
                seg.get("max_speed", max_speed) if isinstance(seg, dict) else max_speed,
                max_accel,
                max_lateral_accel,
                reverse=rev,
            )
            self.segments.append(sg)
            self.starts.append(t)
            t += sg.duration + pause_s
        self.pause_s = float(pause_s)
        self.end_time = t - pause_s
        prev_end = None
        for sg in self.segments:
            if prev_end is not None:
                sg.chain_offset = 2 * np.pi * np.round((prev_end - sg.start_tangent) / (2 * np.pi))
                jump = abs(sg.start_tangent + sg.chain_offset - prev_end)
                if drivetrain == "tank" and jump > np.radians(10):
                    raise ValueError(
                        f"tank segments must start along the previous segment's end heading "
                        f"(jump {np.degrees(jump):.0f} deg); turn-in-place is not modeled"
                    )
                if drivetrain == "tank" and jump > np.radians(0.05) and pause_s < MIN_TURN_S:
                    raise ValueError(f"the robot turns {np.degrees(jump):.1f} deg between two segments: "
                                     f"it needs a pause of at least {MIN_TURN_S} s to do it")
            prev_end = sg.end_tangent + sg.chain_offset
        self.start_time = float(start_time_s)
        self.heading = Heading.parse(heading, drivetrain)

    def eval(self, t) -> PlanarState:
        t = np.atleast_1d(np.asarray(t, dtype=float))
        n = len(t)
        xy = np.zeros((n, 2))
        vxy = np.zeros((n, 2))
        axy = np.zeros((n, 2))
        tan = np.zeros(n)
        dtan = np.zeros(n)
        ddtan = np.zeros(n)
        # Segment k owns [start_k, start_{k+1}); before the first, hold the start pose.
        idx = np.clip(np.searchsorted(self.starts, t, side="right") - 1, 0, len(self.segments) - 1)
        for k, sg in enumerate(self.segments):
            m = idx == k
            if not np.any(m):
                continue
            r = sg.eval(t[m] - self.starts[k])
            xy[m], vxy[m], axy[m], tan[m], dtan[m], ddtan[m] = r
        if self.pause_s > 0:
            # One segment ends in nearly the direction in which the next starts: a tank drive turns the
            # rest in place while it stands between them. Without that its heading would jump, and no
            # gyro would see it.
            for a, b, start in zip(self.segments[:-1], self.segments[1:], self.starts[1:]):
                turn = (b.start_tangent + b.chain_offset) - (a.end_tangent + a.chain_offset)
                m = (t >= start - self.pause_s) & (t < start)
                if self.drivetrain == "tank" and np.any(m):
                    x = (t[m] - start) / self.pause_s + 1
                    tan[m] += turn * (10 * x**3 - 15 * x**4 + 6 * x**5)
                    dtan[m] += turn * (30 * x**2 - 60 * x**3 + 30 * x**4) / self.pause_s
                    ddtan[m] += turn * (60 * x - 180 * x**2 + 120 * x**3) / self.pause_s**2
        if self.drivetrain == "tank":
            if self.heading.mode != "tangent":
                raise ValueError("a tank drivetrain can only face along its path (heading: tangent)")
            yaw, dyaw, ddyaw = tan, dtan, ddtan
        else:
            yaw, dyaw, ddyaw = self.heading.eval(t, tan, dtan, ddtan)
        return PlanarState(xy, vxy, axy, yaw, dyaw, ddyaw)


class Heading:
    """Swerve heading: 'tangent', fixed, or keyframes [[t, deg], ...] joined by minimum-jerk
    (quintic smoothstep) transitions.

    Keyframe angles wrap: each transition takes the shortest turn (170 -> -170 turns 20 degrees,
    not 340), as a swerve heading controller with continuous input does. Internally the heading
    is kept continuous (no 2*pi steps), because its derivatives are the gyro's yaw rate."""

    def __init__(self, mode, value=None):
        self.mode = mode
        self.value = value

    @classmethod
    def parse(cls, spec, drivetrain):
        if spec is None or spec == "tangent":
            return cls("tangent")
        if isinstance(spec, dict) and "fixed_deg" in spec:
            return cls("fixed", np.radians(float(spec["fixed_deg"])))
        if isinstance(spec, dict) and "keyframes" in spec:
            kf = np.asarray(spec["keyframes"], dtype=float)
            kf = kf[np.argsort(kf[:, 0])]
            kf[:, 1] = np.radians(kf[:, 1])
            for i in range(1, len(kf)):  # shortest turn between consecutive keyframes
                kf[i, 1] = kf[i - 1, 1] + wrap_angle(kf[i, 1] - kf[i - 1, 1])
            return cls("keyframes", kf)
        raise ValueError(f"bad heading spec {spec!r}")

    def eval(self, t, tan, dtan, ddtan):
        if self.mode == "tangent":
            return tan, dtan, ddtan
        if self.mode == "fixed":
            z = np.zeros_like(t)
            return z + self.value, z, z
        kf = self.value
        yaw = np.full_like(t, kf[0, 1])
        dyaw = np.zeros_like(t)
        ddyaw = np.zeros_like(t)
        for (t0, y0), (t1, y1) in zip(kf[:-1], kf[1:]):
            T = t1 - t0
            m = (t >= t0) & (t < t1)
            x = (t[m] - t0) / T
            d = y1 - y0
            yaw[m] = y0 + d * (10 * x**3 - 15 * x**4 + 6 * x**5)
            dyaw[m] = d * (30 * x**2 - 60 * x**3 + 30 * x**4) / T
            ddyaw[m] = d * (60 * x - 180 * x**2 + 120 * x**3) / T**2
        yaw[t >= kf[-1, 0]] = kf[-1, 1]
        return yaw, dyaw, ddyaw


class TeleopTrace:
    """A recorded (t, x, y, yaw) trace, e.g. exported from an AdvantageScope log, fitted with
    quintic splines so it has smooth first and second derivatives. Light smoothing (by averaging
    over `smooth_s`) removes logging jitter before the fit."""

    def __init__(self, samples: np.ndarray, smooth_s: float = 0.05, yaw_in_degrees=False, start_time_s=0.0,
                 ease_s=0.0):
        a = np.asarray(samples, dtype=float)
        t = a[:, 0] - a[0, 0] + start_time_s
        xy = a[:, 1:3]
        yaw = np.unwrap(np.radians(a[:, 3]) if yaw_in_degrees else a[:, 3])
        # Resample uniformly, then box-smooth.
        dt = 0.01
        tu = np.arange(t[0], t[-1] + 1e-9, dt)
        cols = [np.interp(tu, t, c) for c in (xy[:, 0], xy[:, 1], yaw)]
        k = max(1, int(round(smooth_s / dt)))
        if k > 1:
            ker = np.ones(k) / k
            cols = [np.convolve(np.pad(c, (k, k), mode="edge"), ker, mode="same")[k:-k] for c in cols]
        self.spline = make_interp_spline(tu, np.stack(cols, 1), k=5)
        self.ease_s = float(ease_s)
        self._trace_start = float(tu[0])
        self.start_time = float(tu[0])
        self.end_time = float(tu[-1]) + self.ease_s  # each ease covers half its length of the trace
        self.drivetrain = "swerve"

    @classmethod
    def from_csv(cls, path, window_s=None, mirror=None, field_size=None, **kw):
        """window_s: [t0, t1] of the trace's own time column to replay (default: all of it).
        mirror: None, "x" (reflect across the field's center line x = L/2, the red/blue mirror of
        mirror-symmetric fields), "y" (reflect across y = W/2) or "xy" (rotate 180 degrees about
        the field center); needs
        field_size (L, W)."""
        a = np.loadtxt(path, delimiter=",", comments="#")
        if mirror:
            L, W = field_size
            a = a.copy()
            if mirror == "x":
                a[:, 1] = L - a[:, 1]
                a[:, 3] = np.pi - a[:, 3]
            elif mirror == "y":  # reflect across the long center line
                a[:, 2] = W - a[:, 2]
                a[:, 3] = -a[:, 3]
            elif mirror == "xy":
                a[:, 1] = L - a[:, 1]
                a[:, 2] = W - a[:, 2]
                a[:, 3] = a[:, 3] + np.pi
            else:
                raise ValueError(f"unknown trace mirror {mirror!r}")
        if window_s is not None:
            t0, t1 = window_s
            a = a[(a[:, 0] >= t0) & (a[:, 0] <= t1)]
            if len(a) < 6:
                raise ValueError(f"trace_window_s {window_s} leaves fewer than 6 samples of {path}")
        return cls(a, **kw)

    def _trace_time(self, t):
        """Trace time and its first two derivatives. With ease_s the robot speeds up from standstill
        along the first part of the recorded path and slows down to one along the last: a window cut
        out of a match otherwise starts and stops the moving robot in an instant."""
        E = self.ease_s
        if E <= 0:
            return t, np.ones_like(t), np.zeros_like(t)
        T = self.end_time - self.start_time

        def ramp(u):  # integral, value and slope of the smoothstep 3u^2 - 2u^3 over u in [0, 1]
            u = np.clip(u, 0, 1)
            return u**3 - u**4 / 2, 3 * u**2 - 2 * u**3, 6 * u - 6 * u**2

        s = t - self.start_time
        i0, r0, a0 = ramp(s / E)
        i1, r1, a1 = ramp((T - s) / E)
        up, down = s < E, s > T - E
        tau = np.where(up, E * i0, np.where(down, T - E - E * i1, s - E / 2))
        return self._trace_start + tau, np.where(up, r0, np.where(down, r1, 1.0)), np.where(up, a0, np.where(down, -a1, 0.0)) / E

    def eval(self, t) -> PlanarState:
        t = np.clip(np.atleast_1d(np.asarray(t, dtype=float)), self.start_time, self.end_time)
        tau, rate, rate_d = self._trace_time(t)
        p, d1, d2 = self.spline(tau), self.spline(tau, 1), self.spline(tau, 2)
        if self.ease_s > 0:
            d1, d2 = d1 * rate[:, None], d2 * rate[:, None] ** 2 + d1 * rate_d[:, None]
        inside = ((t > self.start_time) & (t < self.end_time))[:, None]
        d1 = d1 * inside
        d2 = d2 * inside
        return PlanarState(p[:, :2], d1[:, :2], d2[:, :2], p[:, 2], d1[:, 2], d2[:, 2])
