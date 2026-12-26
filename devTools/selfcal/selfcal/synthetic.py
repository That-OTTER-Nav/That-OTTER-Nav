"""Recordings without images: exact geometry plus pixel noise, to see what motion can teach."""

from __future__ import annotations

import numpy as np

from . import lens
from .solve import Problem, exp, integrate_gyro, log

TAG = 0.1651
CORNERS = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]]) * TAG / 2
CAM_FROM_BODY = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0.0]])  # optical axes in x forward, z up


def world(rng, L=12.0, W=8.0, n=9000):
    """Points on a field's walls (to 3 m), floor and a few boxes, and tags on the walls."""
    k = n // 3
    side = rng.integers(0, 4, k)
    s = rng.uniform(0, 1, k)
    h = rng.uniform(0, 3, k)
    wall = np.stack([np.where(side == 0, 0, np.where(side == 1, L, s * L)),
                     np.where(side == 2, 0, np.where(side == 3, W, s * W)), h], 1)
    floor = np.stack([rng.uniform(0, L, k), rng.uniform(0, W, k), np.zeros(k)], 1)
    boxes = []
    for c in ((3, 2), (9, 6), (6, 4)):
        p = rng.uniform(-0.5, 0.5, (k // 3, 3))
        ax = rng.integers(0, 2, k // 3)
        p[np.arange(k // 3), ax] = np.sign(p[np.arange(k // 3), ax]) * 0.5
        boxes.append(p * [1, 1, 1.6] + [*c, 0.8])
    X = np.concatenate([wall, floor, *boxes])
    tags = []
    for x in (2, 4, 6, 8, 10):
        tags += [((x, 0, 1.2), 90), ((x, W, 1.2), -90)]
    for y in (2, 4, 6):
        tags += [((0, y, 1.2), 0), ((L, y, 1.2), 180)]
    R, t = [], []
    for p, yaw in tags:  # tag axes: x right as seen, y up, z out of the wall
        a = np.radians(yaw)
        z = np.array([np.cos(a), np.sin(a), 0])
        y = np.array([0, 0, 1.0])
        R.append(np.stack([np.cross(y, z), y, z], 1))
        t.append(p)
    return X, np.array(R), np.array(t, float)


def drive(rng, seconds, tilt_deg=0.0, lift_m=0.0, L=12.0, W=8.0):
    """A robot's smooth path around the field, its nose swinging. With tilt, someone also tips it
    that far forward, back and sideways. Returns functions of time: position and rotation."""
    f = rng.uniform(0.8, 1.2, 8)
    ph = rng.uniform(0, 2 * np.pi, 8)
    a = np.radians(tilt_deg)
    bump = np.radians(0.3)  # a robot is never quite level

    def pose(t):
        w = 2 * np.pi / 18
        p = np.stack([L / 2 + 3.2 * np.cos(w * f[0] * t + ph[0]), W / 2 + 1.9 * np.sin(w * f[0] * t + ph[0]),
                      0.5 + lift_m * np.sin(1.1 * f[6] * t + ph[6]) ** 2], 1)
        yaw = 1.6 * np.sin(0.45 * f[1] * t + ph[1]) + 0.35 * t * np.sign(f[2] - 1)
        pitch = a * np.sin(1.3 * f[3] * t + ph[3]) + bump * np.sin(23 * t + ph[4])
        roll = a * np.sin(0.9 * f[5] * t + ph[5]) + bump * np.sin(19 * t + ph[7])
        c, s = np.cos, np.sin
        z = np.zeros_like(t)
        o = z + 1
        Rz = np.stack([c(yaw), -s(yaw), z, s(yaw), c(yaw), z, z, z, o], 1).reshape(-1, 3, 3)
        Ry = np.stack([c(pitch), z, s(pitch), z, o, z, -s(pitch), z, c(pitch)], 1).reshape(-1, 3, 3)
        Rx = np.stack([o, z, z, z, c(roll), -s(roll), z, s(roll), c(roll)], 1).reshape(-1, 3, 3)
        return p, Rz @ Ry @ Rx

    return pose


def recording(true_lenses, sizes, seed=0, seconds=40.0, tilt_deg=0.0, lift_m=0.0, noise=0.4, rate=5.0, per_frame=250,
              mount_tilt_deg=15.0, tag_noise=0.3, outliers=0.02, track_drift=0.0):
    """(problem at the truth, truth) for a drive. The caller spoils the starting values."""
    rng = np.random.default_rng(seed)
    Xw, tR, tt = world(rng)
    pose = drive(rng, seconds, tilt_deg, lift_m)
    stamps = np.arange(0, seconds, 1 / rate)
    p, Rb = pose(stamps)
    a = np.radians(mount_tilt_deg)
    up = np.array([[np.cos(a), 0, -np.sin(a)], [0, 1, 0], [np.sin(a), 0, np.cos(a)]])
    R_bc = up @ CAM_FROM_BODY.T
    R, t = Rb @ R_bc, p
    Re = exp(rng.normal(0, 0.01, 3))
    te = -Re @ np.array([0.1, 0, 0])
    cam, frame, lm, uv = [], [], [], []
    tc, tf, ti, tu = [], [], [], []
    alive = {}
    for i in range(len(stamps)):
        q = (Xw - t[i]) @ R[i]
        q1 = q @ Re.T + te
        vis = []
        for c, qq in ((0, q), (1, q1)):
            w, h = sizes[c]
            ok = (qq[:, 2] > 0.15 * np.linalg.norm(qq, axis=1)) & (np.linalg.norm(qq, axis=1) > 0.4)
            u = np.full((len(qq), 2), -1e3)
            u[ok] = lens.project(true_lenses[c], qq[ok])
            vis.append((ok & (u > 3).all(1) & (u[:, 0] < w - 4) & (u[:, 1] < h - 4), u))
        # Points stay tracked until they leave the image or, now and then, get lost
        now = [j for j in alive if vis[0][0][j] and rng.random() < 0.93]
        alive = {j: alive[j] for j in now}
        new = np.flatnonzero(vis[0][0])
        rng.shuffle(new)
        for j in new:
            if len(alive) >= per_frame:
                break
            alive.setdefault(int(j), np.zeros(2))
        ids = np.array(list(alive))
        for j in ids:
            alive[j] = alive[j] + rng.normal(0, track_drift, 2)
        for c in (0, 1):
            m = ids[vis[c][0][ids]]
            e = rng.normal(0, noise, (len(m), 2)) + np.array([alive[j] for j in m]).reshape(-1, 2)
            bad = rng.random(len(m)) < outliers
            e[bad] += rng.normal(0, 15, (bad.sum(), 2))
            cam.append(np.full(len(m), c)), frame.append(np.full(len(m), i)), lm.append(m)
            uv.append(vis[c][1][m] + e)
        for k in range(len(tR)):
            d = t[i] - tt[k]
            if d @ tR[k][:, 2] < 0.35 * np.linalg.norm(d) or np.linalg.norm(d) > 6:
                continue
            Xc = (CORNERS @ tR[k].T + tt[k] - t[i]) @ R[i]
            for c in (0, 1):
                qc = Xc if c == 0 else Xc @ Re.T + te
                if (qc[:, 2] < 0.2 * np.linalg.norm(qc, axis=1)).any():
                    continue
                u = lens.project(true_lenses[c], qc)
                w, h = sizes[c]
                if (u < 5).any() or (u[:, 0] > w - 6).any() or (u[:, 1] > h - 6).any():
                    continue
                if np.linalg.norm(u[0] - u[2]) < 40:
                    continue
                tc.append(c), tf.append(i), ti.append(k), tu.append(u + rng.normal(0, tag_noise, (4, 2)))
    cam, frame, lm, uv = map(np.concatenate, (cam, frame, lm, uv))
    ids, lm = np.unique(lm, return_inverse=True)
    # The gyro: 200 Hz, with a bias, a scale error and a mounting turn
    tg = np.arange(-0.1, seconds + 0.1, 0.005)
    h = 1e-4
    _, Ra = pose(tg - h)
    _, Rc = pose(tg + h)
    w = log(np.swapaxes(Ra, 1, 2) @ Rc) / (2 * h)
    w = w * (1 + rng.normal(0, 0.002, 3)) + rng.normal(0, 2e-3, 3) + rng.normal(0, 1e-3, w.shape)
    P = Problem(size=sizes, lenses=np.array(true_lenses, float), ext=(Re, te), R=R, t=t, X=Xw[ids], cam=cam, frame=frame,
                lm=lm, uv=uv, tag_corners=CORNERS, gyro=integrate_gyro(tg, w, stamps), mount=R_bc)
    if tc:
        used, ttag = np.unique(ti, return_inverse=True)
        P.tag_R, P.tag_t = tR[used], tt[used]
        P.tcam, P.tframe, P.ttag, P.tuv = np.array(tc), np.array(tf), ttag, np.array(tu)
    return P
