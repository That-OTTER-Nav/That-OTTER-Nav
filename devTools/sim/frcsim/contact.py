"""Robot-to-robot contact: opponents who drive into the robot, and what each blow does to it.

`plan` picks moments in the robot's drive and brings a defender to each one: into the end the robot
is driving towards (head_on), or into one end of a side (corner). Both robots are rigid boxes
of equal mass that meet at one point of the bumpers, so the closing speed there and the lever arms
give the push, the spin and, since bumpers are lower than the center of mass, the lift of the wheels
on the far side. The robot's wheels keep driving the commanded path meanwhile, as real ones do, so
wheel odometry misses the whole blow; the driver steers back afterwards.

The result is plain data for the scenario: Impacts and the defenders' paths as knots.
"""

from __future__ import annotations

import numpy as np

from . import terrain
from .motion import PlanarState

EGO_SIZE = (0.84, 0.84)  # bumpers included
RESTITUTION = 0.2  # bumpers are pool noodles: assumed
BUMPER_M, MASS_M = 0.14, 0.35  # heights of the bumper's middle (FRC rules) and of the mass (assumed)
PITCH_R2 = 0.07 + terrain.WHEEL_XY[0] ** 2 + MASS_M**2  # squared gyration radius about the front wheels, m^2
SPIN_S = (0.10, 0.22)  # the spin dies out over this long: tires sliding on carpet; assumed
RUN_UP_S = 0.45  # a defender comes in straight for this long
MAX_SPEED, MAX_ACCEL = 4.8, 14.0
SQUASH_M = 0.07  # bumpers give this much


class KnotPath:
    """A robot path through knots [t, x, y, yaw, vx, vy, vx after, vy after]: quintics with no
    acceleration at the knots; at a collision the velocity changes in the knot."""

    def __init__(self, knots):
        self.k = np.asarray(knots, float)
        self.start_time, self.end_time = self.k[0, 0], self.k[-1, 0]

    def eval(self, t) -> PlanarState:
        k = self.k
        t = np.clip(np.atleast_1d(np.asarray(t, float)), k[0, 0], k[-1, 0])
        i = np.clip(np.searchsorted(k[:, 0], t, side="right") - 1, 0, len(k) - 2)
        a, b = k[i], k[i + 1]
        T = b[:, 0] - a[:, 0]
        u = (t - a[:, 0]) / T
        out = []
        for c, va, vb in ((1, a[:, 6], b[:, 4]), (2, a[:, 7], b[:, 5]), (3, 0 * T, 0 * T)):
            d = b[:, c] - a[:, c] - va * T
            w = (vb - va) * T
            c3, c4, c5 = 10 * d - 4 * w, -15 * d + 7 * w, 6 * d - 3 * w
            out.append((a[:, c] + va * T * u + c3 * u**3 + c4 * u**4 + c5 * u**5,
                        va + (3 * c3 * u**2 + 4 * c4 * u**3 + 5 * c5 * u**4) / T,
                        (6 * c3 * u + 12 * c4 * u**2 + 20 * c5 * u**3) / T**2))
        (x, vx, ax), (y, vy, ay), (h, dh, ddh) = out
        return PlanarState(np.stack([x, y], 1), np.stack([vx, vy], 1), np.stack([ax, ay], 1), h, dh, ddh)


def _corners(xy, yaw, size):
    c, s = np.cos(yaw), np.sin(yaw)
    h = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * np.asarray(size[:2]) / 2
    return np.stack([xy[:, :1] + c[:, None] * h[:, 0] - s[:, None] * h[:, 1],
                     xy[:, 1:2] + s[:, None] * h[:, 0] + c[:, None] * h[:, 1]], 2)


def separation(xy_a, yaw_a, size_a, xy_b, yaw_b, size_b):
    """Gap (m) between two boxes at each time, along the best separating axis; negative: overlap."""
    A, B = _corners(xy_a, yaw_a, size_a), _corners(xy_b, yaw_b, size_b)
    best = np.full(len(xy_a), -np.inf)
    for ang in (yaw_a, yaw_a + np.pi / 2, yaw_b, yaw_b + np.pi / 2):
        ax = np.stack([np.cos(ang), np.sin(ang)], 1)
        a, b = np.einsum("nij,nj->ni", A, ax), np.einsum("nij,nj->ni", B, ax)
        best = np.maximum(best, np.maximum(a.min(1) - b.max(1), b.min(1) - a.max(1)))
    return best


def blow(xy, v, yaw, w, face, offset, va, size, lap=0.0):
    """One collision. The robot is at xy with velocity v, heading yaw and yaw rate w; a defender comes
    in at speed va against the side of the robot whose outward normal is `face`, `offset` m along
    it (to the left of the normal), and only laps that corner by leaving `lap` m further out.
    Returns None if the two aren't closing."""
    n = np.asarray(face, float)
    u = np.array([-n[1], n[0]])
    r = n * EGO_SIZE[0] / 2 + u * offset
    a_xy = xy + n * (EGO_SIZE[0] + size[0]) / 2 + u * (offset + lap)
    ra = -n * size[0] / 2 - u * lap
    k2, k2a = np.dot(EGO_SIZE, EGO_SIZE) / 12, (size[0] ** 2 + size[1] ** 2) / 12
    cross = lambda a, b: a[0] * b[1] - a[1] * b[0]
    closing = va + np.dot(np.asarray(v) + w * np.array([-r[1], r[0]]), n)
    if closing < 1.0:
        return None
    j = (1 + RESTITUTION) * closing / (2 + cross(r, n) ** 2 / k2 + cross(ra, n) ** 2 / k2a)  # m/s
    return {"dv": -j * n, "spin": -j * cross(r, n) / k2, "tip_mps": j * (MASS_M - BUMPER_M) / PITCH_R2 * 2 * terrain.WHEEL_XY[0],
            "xy": a_xy, "yaw": float(np.arctan2(-n[1], -n[0])), "v": -va * n, "v_after": (j - va) * n, "closing": float(closing)}


def _impacts(t, b, rng):
    """The scenario's Impacts for one blow: the push with the lift, and the spin."""
    dv = float(np.linalg.norm(b["dv"]))
    g = float(rng.uniform(8, 20))
    back = float(rng.uniform(1.0, 1.6))
    rise = 0.5 * dv / (g * 9.80665)
    out = [dict(t=t, dv_mps=dv, direction_deg=float(np.degrees(np.arctan2(b["dv"][1], b["dv"][0]))), peak_g=g,
                recover_s=float(rng.uniform(0.15, 0.3)), return_s=back, tip_mps=float(b["tip_mps"]))]
    if abs(b["spin"]) > 0.2:
        out.append(dict(t=t, dv_mps=0.0, rise_s=rise, recover_s=float(rng.uniform(*SPIN_S)), return_s=back,
                        kick_dps=[0.0, 0.0, float(np.degrees(b["spin"]))]))
    return out


def plan(ego, t0, t1, rng, sizes, free, level=None, ego_free=None, first_s=1.5, gap_s=(1.6, 2.8), tries=120):
    """(impacts, one list of knots per defender, what happened) for a drive ego(t) -> PlanarState over
    [t0, t1]. free(xy) says whether a defender may be along a path; level(xy) whether the floor is
    flat there, where blows happen; ego_free(xy) whether the robot may be pushed along a path."""
    from .disturbances import Impact

    impacts, knots, log = [], [[] for _ in sizes], []
    end = t1 - 1.2

    # The robot's motion with the blows so far, every 10 ms; everything is checked on this grid.
    grid = np.arange(t0, t1 + 4.0, 0.01)
    ps = ego(grid)
    base = [ps.xy.copy(), ps.vxy.copy(), ps.yaw.copy(), ps.dyaw.copy()]

    def state(i, extra=()):
        """Position, velocity, heading and yaw rate at rows i of the grid, with EXTRA blows."""
        xy, v, yaw, w = (a[i] for a in base)
        for kw in extra:
            st = Impact(**kw).eval(grid[i])
            xy, v, yaw, w = xy + st.dpos[:, :2], v + st.dvel[:, :2], yaw + st.deul[:, 2], w + st.deul_d1[:, 2]
        return xy, v, yaw, w

    def clear(ks, size, extra, hits):
        """Is a stretch of a defender's path drivable, and does it touch the robot only in its blows?"""
        i = slice(*np.searchsorted(grid, [ks[0][0], ks[-1][0]]))
        t = grid[i]
        ps = KnotPath(ks).eval(t)
        if np.linalg.norm(ps.vxy, axis=1).max() > MAX_SPEED or np.linalg.norm(ps.axy, axis=1).max() > MAX_ACCEL:
            return False
        xy, _, yaw, _ = state(i, extra)
        gap = separation(xy, yaw, EGO_SIZE, ps.xy, ps.yaw, size)
        near = np.zeros(len(t), bool)
        for h in hits:
            near |= (t > h - 0.02) & (t < h + 0.35)
        return bool(np.all(gap > np.where(near, -SQUASH_M, 0.02))) and free(ps.xy[::6])

    t, n = t0 + first_s, 0
    while t < end:
        done = False
        for _ in range(tries):
            who = int(rng.integers(len(sizes)))
            size, ks = sizes[who], knots[who]
            ic = int(np.searchsorted(grid, t + rng.uniform(0, 0.8)))
            tc = round(float(grid[ic]), 4)
            if tc > end or (ks and tc - ks[-1][0] < RUN_UP_S + 0.4):
                continue
            xy, v, yaw, w = (a[0] for a in state(slice(ic, ic + 1)))
            sides = [np.array([np.cos(yaw + q), np.sin(yaw + q)]) for q in np.arange(4) * np.pi / 2]
            speed = np.linalg.norm(v)
            head = rng.uniform() < 0.45
            if head and speed < 0.8:
                continue
            along = [float(np.dot(s, v)) for s in sides]
            face = sides[int(np.argmax(along))] if head else sides[int(rng.choice([i for i in range(4) if i != int(np.argmin(along))]))]
            sgn = 1.0 if rng.uniform() < 0.5 else -1.0
            off = float(rng.uniform(-0.08, 0.08)) if head else sgn * float(rng.uniform(0.24, 0.38))
            lap = 0.0 if head else sgn * float(rng.uniform(0.1, 0.3))
            b = blow(xy, v, yaw, w, face, off, float(rng.uniform(2.4, 4.0) if head else rng.uniform(2.4, 4.4)), size, lap)
            if b is None or b["closing"] < 2.0 or np.linalg.norm(b["dv"]) > 4.0 or not (level is None or level(np.stack([xy, b["xy"]]))):
                continue
            # The defender's heading: nearest turn from where it last faced.
            h0 = ks[-1][3] if ks else b["yaw"]
            h = h0 + (b["yaw"] - h0 + np.pi) % (2 * np.pi) - np.pi
            new = []
            start = b["xy"] - b["v"] * RUN_UP_S
            if not ks:  # it waits, or comes from, somewhere behind its run-up
                away = -b["v"] / np.linalg.norm(b["v"])
                turn = rng.normal(0, 0.5)
                away = np.array([np.cos(turn) * away[0] - np.sin(turn) * away[1], np.sin(turn) * away[0] + np.cos(turn) * away[1]])
                p0 = start + away * rng.uniform(0.4, 1.0) * min(2.5, 1.2 * (tc - RUN_UP_S - t0))
                new.append([t0, *p0, h, 0, 0, 0, 0])
            new.append([tc - RUN_UP_S, *start, h, *b["v"], *b["v"]])
            new.append([tc, *b["xy"], h, *b["v"], *b["v_after"]])
            u = np.array([-face[1], face[0]])
            out = face * rng.uniform(0.3, 1.5) + u * rng.uniform(-1.6, 1.6)
            T = float(rng.uniform(0.7, 1.1))
            new.append([tc + T, *(b["xy"] + out), h, *(out * 0.4), *(out * 0.4)])
            park = out * rng.uniform(0.3, 1.0)
            extra = _impacts(tc, b, rng)
            tail = [new[-1], [tc + T + 1.2, *(b["xy"] + out + park), h, 0, 0, 0, 0]]
            if not clear([*ks[-1:], *new], size, extra, [tc]):
                continue
            # Nothing may run into the other defenders, nor they into the robot's new path.
            ok = True
            for o, ok_ks in enumerate(knots):
                if o == who or not ok_ks:
                    continue
                span = [*ok_ks, _stop(ok_ks, t1)]
                # Up to where this defender has backed off; by the next blow the others move again.
                row = slice(0, int(np.searchsorted(grid, min(tc + T + 1.2, t1))), 2)
                tt = grid[row]
                a, c = KnotPath([*ks, *new, _stop([*ks, *new], t1)]).eval(tt), KnotPath(span).eval(tt)
                xy_e, _, yaw_e, _ = state(row, extra)
                late = tt > tc
                ok &= separation(a.xy, a.yaw, size, c.xy, c.yaw, sizes[o]).min() > 0.05
                ok &= bool(np.all(separation(xy_e, yaw_e, EGO_SIZE, c.xy, c.yaw, sizes[o])[late & (tt > ok_ks[-1][0])] > 0.02))
            if not ok or not clear(tail, size, extra, []):
                continue
            if ego_free and not ego_free(state(slice(ic, ic + 300, 6), extra)[0]):
                continue
            ks.extend(new)
            impacts.extend(extra)
            base[:] = state(slice(None), extra)
            log.append({"t": tc, "kind": "head_on" if head else "corner", "closing_mps": round(b["closing"], 2),
                        "dv_mps": round(float(np.linalg.norm(b["dv"])), 2), "spin_dps": round(float(np.degrees(b["spin"]))),
                        "lift_mps": round(float(b["tip_mps"]), 2)})
            t, done, n = tc + float(rng.uniform(*gap_s)), True, n + 1
            break
        if not done:
            t += 0.4
    # Afterwards each defender rolls out and stands, out of the way.
    for who, ks in enumerate(knots):
        if not ks:
            continue
        for _ in range(tries):
            p = np.array(ks[-1][1:3]) + rng.uniform(-3.5, 3.5, 2)
            T = float(rng.uniform(1.2, 3.0))
            tail = [[ks[-1][0] + T, *p, ks[-1][3], 0, 0, 0, 0]]
            stay = [ks[-1], *tail, [max(t1 + 0.3, tail[0][0] + 0.1), *p, ks[-1][3], 0, 0, 0, 0]]
            if clear(stay, sizes[who], (), []):
                ks.extend(stay[1:])
                break
        else:
            return None
    r = lambda a: [[round(float(x), 4) for x in k] for k in a]
    return ([{k: round(v, 5) if isinstance(v, float) else v for k, v in i.items()} for i in impacts], [r(k) for k in knots], log)


def _stop(ks, t1):
    k = ks[-1]
    T = max(t1 + 0.3 - k[0], 1.0)
    return [k[0] + T, k[1] + 0.4 * k[6], k[2] + 0.4 * k[7], k[3], 0, 0, 0, 0]
