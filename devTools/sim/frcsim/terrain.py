"""What a robot's wheels roll over, and how the chassis hops and rocks when it is hit.

An FRC robot has no suspension: the frame follows its wheels. Each of four wheels follows the
ground under it (GROUND, measured on FIRST's field CAD, the one the renderer draws), but can't fall
faster than gravity, so at speed the robot leaves the top of a ridge and lands, which is the jolt.
A collision throws up the wheels on the side it comes from, or tips the robot and lifts those on the
far side; they land again the same way.

The four wheel heights give the chassis height, pitch and roll, smoothed by the give of tread,
carpet and frame, and fitted with the quintic spline that defines the motion (as for vibration), so
the cameras, the ground truth and the IMU all get the same one.
"""

from __future__ import annotations

import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.ndimage import gaussian_filter1d

from .disturbances import G, DisturbanceState

RATE_HZ = 2000.0
WHEEL_XY = (0.28, 0.28)  # half wheelbase and half track, m
WHEEL_RADIUS = 0.0508  # 4 in wheels
GIVE_S = 0.006  # 1 sigma; assumed
TREAD_S = 0.012  # 1 sigma: how tread and frame round off a sharp edge under a wheel; assumed
MAX_LAUNCH_MPS = 1.0  # a wheel leaves the ground no faster (a 5 cm hop); assumed
BOUNCE = 0.25  # share of a wheel's landing speed it leaves with again; assumed
MAX_STEP_M = 0.03  # a wheel can't gain more height than this in one 0.5 ms step: that is a wall

# Per year: (center x, y range, profile of (distance from the center x, height)), blue half; the red
# half is its mirror image or the same turned by 180 degrees, which these pieces are symmetric to.
GROUND = {
    2023: [(3.86, (0.0, 1.5), ((-0.09, 0.0), (-0.07, 0.022), (0.07, 0.022), (0.09, 0.0)))],  # cable protector
    2026: [(4.625, y, ((-0.565, 0.0), (-0.545, 0.023), (0.0, 0.165), (0.545, 0.023), (0.565, 0.0)))  # bumps
           for y in ((1.56, 3.42), (4.66, 6.50))],
}
# Structures that stop a robot: convex polygons, blue half, measured on the field CAD (parts 0.1-0.6 m
# above the carpet). Game pieces are left out: robots push them. The red half is the blue one
# mirrored ("x") or turned by 180 degrees ("xy").
SOLID_CLEAR_M = 0.35  # from a robot's center: a frame side is about 0.4 m away, and bumpers do touch


def _box(x0, x1, y0, y1):
    return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))


def _post(x, y, r):
    return _box(x - r, x + r, y - r, y + r)


SOLID = {
    2022: ("xy", [_post(x, y, 0.16) for x in (0.30, 3.07) for y in (5.47, 7.93)]  # hangar
           + [tuple((8.23 + 1.36 * np.cos(a), 4.11 + 1.36 * np.sin(a)) for a in np.radians(range(0, 360, 45)))]),  # hub
    2023: ("x", [_box(2.94, 4.88, 1.50, 3.99), _box(0.0, 1.38, 0.0, 5.50), _box(1.38, 3.36, 5.47, 5.53)]),  # charge station, grid, barrier
    2024: ("x", [_post(3.37, 4.10, 0.16), _post(5.60, 2.81, 0.2), _post(5.60, 5.39, 0.2),  # stage legs
                 ((0.0, 4.5), (0.92, 5.05), (0.92, 6.05), (0.0, 6.6))]),  # subwoofer
    2025: ("x", [tuple((4.49 + 0.97 * np.cos(a), 4.03 + 0.97 * np.sin(a)) for a in np.radians(range(30, 390, 60)))]  # reef
           + [_post(8.77, y, 0.08) for y in (0.80, 2.98, 5.07, 7.26)] + [_post(8.77, 4.03, 0.15)]),  # barge
    2026: ("xy", [_box(4.02, 5.23, 3.42, 4.65), _box(3.97, 5.28, 1.24, 1.56), _box(3.97, 5.28, 6.50, 6.82),  # hub, trench
                  _box(4.56, 4.69, 0.0, 1.24), _box(4.56, 4.69, 6.82, 8.07), _post(1.07, 3.32, 0.04), _post(1.07, 4.18, 0.04)]),  # tower
}


def solids(year, length, width):
    sym, shapes = SOLID.get(year, ("x", []))
    blue = [np.array(s, float) for s in shapes]
    red = [np.array([length, 0.0]) + s * [-1, 1] if sym == "x" else np.array([length, width]) - s for s in blue]
    return blue + red


def _distance(poly, xy):
    """Distance (m) of points to a convex polygon, 0 inside."""
    a, b = poly, np.roll(poly, -1, axis=0)
    e = b - a
    d = xy[:, None] - a
    u = np.clip(np.sum(d * e, 2) / np.sum(e * e, 1), 0, 1)
    out = np.linalg.norm(d - u[..., None] * e, axis=2).min(1)
    side = e[:, 0] * d[..., 1] - e[:, 1] * d[..., 0]
    return np.where(np.all(side >= 0, 1) | np.all(side <= 0, 1), 0.0, out)


def solid_clearance(year, length, width, xy):
    """The least distance (m) between a path and the field's solid structures."""
    return min((float(_distance(p, xy).min()) for p in solids(year, length, width)), default=np.inf)


def ground_height(year, length, x, y):
    """Height (m) of the drivable field at x, y."""
    z = np.zeros(np.broadcast(x, y).shape)
    for xc, (y0, y1), prof in GROUND.get(year, ()):
        d, h = np.array(prof).T
        for c in (xc, length - xc):
            z = np.maximum(z, np.where((y > y0) & (y < y1), np.interp(x - c, d, h, left=0, right=0), 0.0))
    return z


def _wheel_height(ground, x, y, yaw):
    """Height of a wheel's lowest point rolling over the ground (its rim meets a ramp early)."""
    z = None
    for d in np.linspace(-WHEEL_RADIUS, WHEEL_RADIUS, 9)[1:-1]:
        h = ground(x + d * np.cos(yaw), y + d * np.sin(yaw)) + np.sqrt(WHEEL_RADIUS**2 - d**2) - WHEEL_RADIUS
        z = h if z is None else np.maximum(z, h)
    return np.maximum(z, 0.0)


def _fall(ground, kicks, dt):
    """Wheel heights (N, 4) over the ground heights with gravity; kicks: {row: upward speed (4,)}."""
    z = ground.copy()
    pos, vel = ground[0].copy(), np.zeros(4)
    rise = np.vstack([np.diff(ground, axis=0) / dt, np.zeros((1, 4))])
    for i in range(1, len(z)):
        if i in kicks:
            vel = np.maximum(vel, kicks[i])
        pos = pos + vel * dt - 0.5 * G * dt * dt
        vel = vel - G * dt
        low = pos <= ground[i]
        if low.any():
            hit = rise[i - 1] - vel  # closing speed
            vel = np.where(low, np.minimum(rise[i - 1] + np.where(hit > 0.1, BOUNCE * hit, 0.0), MAX_LAUNCH_MPS), vel)
            pos = np.where(low, ground[i], pos)
        z[i] = pos
    return z


def corner_heights(ground, xy, yaw):
    """Ground heights (N, 4) under the wheels: front left, front right, rear left, rear right."""
    a, b = WHEEL_XY
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([ground(xy[:, 0] + c * x - s * y, xy[:, 1] + s * x + c * y)
                     for x, y in ((a, b), (a, -b), (-a, b), (-a, -b))], 1)


def attitude(z):
    """(height, roll, pitch) of the chassis from the wheel heights."""
    front, rear, left, right = z[:, :2].mean(1), z[:, 2:].mean(1), z[:, ::2].mean(1), z[:, 1::2].mean(1)
    return z.mean(1), np.arctan2(left - right, 2 * WHEEL_XY[1]), np.arctan2(rear - front, 2 * WHEEL_XY[0])


class Ride:
    """The chassis over the terrain. xy_yaw(t): its planar motion, hits included. hits: Impacts,
    whose hop_mps throws up the wheels facing the hit and tip_mps those on the far side."""

    def __init__(self, t0, t1, xy_yaw, ground, hits=()):
        dt = 1.0 / RATE_HZ
        t = t0 + np.arange(int(np.ceil((t1 - t0) * RATE_HZ)) + 8) * dt
        xy, yaw = xy_yaw(t)
        a, b = WHEEL_XY
        wheels = np.array([[a, b], [a, -b], [-a, b], [-a, -b]])
        c, s = np.cos(yaw), np.sin(yaw)
        g = np.stack([_wheel_height(ground, xy[:, 0] + c * wx - s * wy, xy[:, 1] + s * wx + c * wy, yaw)
                      for wx, wy in wheels], 1)
        self.problem = "climbs a wall" if np.abs(np.diff(g, axis=0)).max() > MAX_STEP_M else None
        g = gaussian_filter1d(g, TREAD_S * RATE_HZ, axis=0, mode="nearest")
        kicks = {}
        for h in hits:
            i = int((h.t - t0) * RATE_HZ)
            if h.hop_mps <= 0 and h.tip_mps <= 0 or not 1 <= i < len(t):
                continue
            push = np.radians(h.direction_deg) - yaw[i]
            side = -(wheels @ [np.cos(push), np.sin(push)]) / np.hypot(a, b)  # 1: the side that was hit
            kicks[i] = h.hop_mps * np.clip(0.5 + side, 0, 1) + h.tip_mps * np.clip(side / side.min(), 0, 1)
        z = _fall(g, kicks, dt)
        out = np.stack(attitude(z), 1)
        self.spline = make_interp_spline(t, gaussian_filter1d(out, GIVE_S * RATE_HZ, axis=0, mode="nearest"), k=5)
        self.t0, self.t_end = t[0], t[-1]

    def eval(self, t) -> DisturbanceState:
        tc = np.clip(t, self.t0, self.t_end)
        st = DisturbanceState.zeros(len(tc))
        for pos, eul, k in ((st.dpos, st.deul, 0), (st.dvel, st.deul_d1, 1), (st.dacc, st.deul_d2, 2)):
            v = self.spline(tc, k)
            pos[:, 2], eul[:, 0], eul[:, 1] = v[:, 0], v[:, 1], v[:, 2]
        return st
