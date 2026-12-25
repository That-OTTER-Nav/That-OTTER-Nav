"""Camera faults that happen during a match: dust landing on a lens, and a camera that drops out.

Scenario keys (under `disturbances`), all seeded from the scenario seed:

    dust:            # explicit specks
      - {cam: cam0, t_s: 12.0, radius_px: 30, opacity: 0.6, xy_px: [400, 300]}   # xy optional (random)
    random_dust: {count: 1, cams: [cam0, cam1], t_range_s: [null, null], radius_px: [12, 45], opacity: [0.35, 0.8]}
    dropouts:        # explicit gaps: the camera delivers no frames in [t0_s, t1_s)
      - {cam: cam1, t0_s: 5.0, t1_s: 6.5}
    random_dropouts: {rate_hz: 0.1, duration_s: [0.2, 2.0], cams: [cam0, cam1], both: false}

A speck sits on the front element, far out of focus: a soft disc that dims what is behind it and
scatters a little light over it (like lens_obstruction, but small and starting mid-run). A dropout
removes the camera's frames from data.csv and the images; with both: false the two cameras never
drop out together, so the gap is monocular. Both are listed in photonvision.json (`lens_dust`,
`camera_dropouts`) so benchmarks can score those stretches separately.
"""

from __future__ import annotations

import cv2
import numpy as np


def _span(sim, rng_range):
    lo, hi = sim.t0, sim.t1
    if rng_range:
        lo = lo if rng_range[0] is None else float(rng_range[0])
        hi = hi if rng_range[1] is None else float(rng_range[1])
    return lo, hi


def dust_events(sim) -> list[dict]:
    """Every speck: cam, t_s, radius_px, opacity, xy_px."""
    dc = sim.cfg["disturbances"]
    def size(cam):  # a heterogeneous pair's cameras differ in resolution
        m = sim.rig.model(1 if cam == "cam1" else 0)
        return m.width, m.height

    out = []
    rng = sim.rng("dust")
    for d in dc.get("dust") or []:
        e = {"cam": d.get("cam", "cam0"), "t_s": float(d["t_s"]), "radius_px": float(d.get("radius_px", 25)),
             "opacity": float(d.get("opacity", 0.6))}
        w, h = size(e["cam"])
        e["xy_px"] = [float(x) for x in d["xy_px"]] if d.get("xy_px") else [float(rng.uniform(0.1, 0.9) * w), float(rng.uniform(0.1, 0.9) * h)]
        out.append(e)
    rd = dc.get("random_dust")
    if rd:
        lo, hi = _span(sim, rd.get("t_range_s"))
        cams = rd.get("cams", ["cam0", "cam1"])
        for _ in range(int(rd.get("count", 1))):
            r0, r1 = rd.get("radius_px", [12, 45])
            o0, o1 = rd.get("opacity", [0.35, 0.8])
            cam = str(rng.choice(cams))
            e = {"cam": cam, "t_s": float(rng.uniform(lo, hi)), "radius_px": float(rng.uniform(r0, r1)),
                 "opacity": float(rng.uniform(o0, o1))}
            w, h = size(cam)
            e["xy_px"] = [float(rng.uniform(0.1, 0.9) * w), float(rng.uniform(0.1, 0.9) * h)]
            out.append(e)
    return sorted(out, key=lambda e: e["t_s"])


def dust_mask(width, height, e) -> np.ndarray:
    """Soft, defocused disc: opacity at the center falling off over its edge."""
    m = np.zeros((height, width), np.float32)
    cv2.circle(m, (int(round(e["xy_px"][0])), int(round(e["xy_px"][1]))), int(round(e["radius_px"])), 1.0, -1, cv2.LINE_AA)
    s = max(1.0, 0.35 * e["radius_px"])
    return cv2.GaussianBlur(m, (0, 0), s) * float(e["opacity"])


def dropouts(sim) -> list[dict]:
    """Every gap: cam, t0_s, t1_s (frames with t0 <= t < t1 are lost)."""
    dc = sim.cfg["disturbances"]
    out = [{"cam": d.get("cam", "cam1"), "t0_s": float(d["t0_s"]), "t1_s": float(d["t1_s"])} for d in dc.get("dropouts") or []]
    rd = dc.get("random_dropouts")
    if rd:
        rng = sim.rng("dropouts")
        rate = float(rd.get("rate_hz", 0.1))
        d0, d1 = rd.get("duration_s", [0.2, 2.0])
        cams = rd.get("cams", ["cam0", "cam1"])
        t = sim.t0
        while rate > 0:
            t += rng.exponential(1.0 / rate)
            if t >= sim.t1:
                break
            g = {"cam": str(rng.choice(cams)), "t0_s": float(t), "t1_s": float(min(t + rng.uniform(d0, d1), sim.t1))}
            if not rd.get("both", False) and any(o["cam"] != g["cam"] and o["t0_s"] < g["t1_s"] and g["t0_s"] < o["t1_s"] for o in out):
                continue  # keep one camera alive: the gap is monocular
            out.append(g)
            t = g["t1_s"]
    return sorted(out, key=lambda g: g["t0_s"])


def dropped(gaps, cam: str, t: float) -> bool:
    return any(g["cam"] == cam and g["t0_s"] <= t < g["t1_s"] for g in gaps)
