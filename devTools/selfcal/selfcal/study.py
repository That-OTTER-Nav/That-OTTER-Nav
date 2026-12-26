"""What motion can teach, on exact synthetic recordings: python -m selfcal.study [--seeds N] [--out F]"""

from __future__ import annotations

import argparse
import json
import os
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import numpy as np

from . import lens, solve, synthetic

SIZE = (1280, 800)
# (f, k1..k4) of a 70, 100 and 120 degree lens like the simulator's presets
LENSES = {"70": (950.4, [0.2, 0.05, 0, 0]), "100": (683.4, [0.03, 0.02, 0, 0]), "120": (611.2, [0, 0, 0, 0])}


def true_lens(kind, rng):
    """One real lens of a kind: off center, not quite the design."""
    f, k = LENSES[kind]
    return np.array([f * (1 + rng.normal(0, 0.01)), rng.normal(0, 1e-4), 639.5 + rng.normal(0, 8), 399.5 + rng.normal(0, 8),
                     k[0] + rng.normal(0, 0.01), k[1] + rng.normal(0, 0.01), 0, 0, rng.normal(0, 3e-4), rng.normal(0, 3e-4)])


def nominal(true, start, rng):
    """What is known before: `refine` is an old calibration of a lens that was since touched,
    `datasheet` the lens as an ideal f-theta one with a field of view that is 5% off."""
    p = true.copy()
    if start == "refine":
        p[lens.F] *= 1 + 0.01 * rng.choice([-1, 1])
        p[lens.CX:lens.CY + 1] += rng.normal(0, 4, 2)
        p[lens.K1] += 0.01 * rng.choice([-1, 1])
        return p
    p = np.array([true[0] * (1 + 0.05 * rng.choice([-1, 1])), 0, 639.5, 399.5, 0, 0, 0, 0, 0, 0])
    return p


def case(args):
    c, seed = args
    c = {"lens": "100", "tilt": 0, "seconds": 40, "noise": 0.4, "gyro": True, "tags": "size", "start": "datasheet",
         "drift": 0.02, "lift": 0.0, **c}
    rng = np.random.default_rng(1000 + seed)
    true = [true_lens(c["lens"], rng) for _ in range(2)]
    P = synthetic.recording(true, (SIZE, SIZE), seed=seed, seconds=c["seconds"], tilt_deg=c["tilt"], lift_m=c["lift"],
                            noise=c["noise"], track_drift=c["drift"], per_frame=200)
    n = len(P.R)
    # The images give poses and points; the start here is about as good as visual odometry's
    P = replace(P, lenses=np.array([nominal(t, c["start"], rng) for t in true]),
                ext=(P.ext[0] @ solve.exp(rng.normal(0, 0.01, 3)), P.ext[1] + rng.normal(0, 0.002, 3)),
                X=P.X + rng.normal(0, 0.05, P.X.shape), t=P.t + rng.normal(0, 0.02, (n, 3)),
                R=P.R @ solve.exp(rng.normal(0, 0.005, (n, 3))), mount=solve.exp(rng.normal(0, 0.02, 3)) @ P.mount)
    if c["tags"] == "none":
        P = replace(P, tag_R=P.tag_R[:0], tag_t=P.tag_t[:0], tcam=P.tcam[:0], tframe=P.tframe[:0], ttag=P.ttag[:0], tuv=P.tuv[:0])
    elif c["tags"] == "map":
        off = rng.normal(0, 0.005, P.tag_t.shape), solve.exp(rng.normal(0, 0.005, P.tag_t.shape))
        P = replace(P, layout=(P.tag_R @ off[1], P.tag_t + off[0]))
    t0 = time.time()
    r = solve.solve(P, use_gyro=c["gyro"])
    out = {**c, "seed": seed, "s": round(time.time() - t0, 1), "rms": r.rms, "sigma": r.problem.sigma}
    for i in (0, 1):
        e = lens.compare(r.problem.lenses[i], true[i], SIZE)[0]
        out[f"cam{i}"] = {**lens.summary(e), "start": lens.summary(lens.compare(P.lenses[i], true[i], SIZE)[0])["rms"],
                          "predicted": float(np.sqrt(np.mean(solve.predicted_error(r, i) ** 2))),
                          "f_err_pct": 100 * (r.problem.lenses[i][0] / true[i][0] - 1)}
    return out


CASES = {
    "flat": {}, "tip 10 deg": {"tilt": 10}, "tip 25 deg": {"tilt": 25},
    "tip 25 deg + lift": {"tilt": 25, "lift": 0.5},
    "flat, no gyro": {"gyro": False}, "flat, no tags": {"tags": "none"},
    "flat, no gyro, no tags": {"gyro": False, "tags": "none"},
    "flat, tag map": {"tags": "map"}, "tip 10 deg, tag map": {"tilt": 10, "tags": "map"},
    "flat, 15 s": {"seconds": 15}, "flat, 120 s": {"seconds": 120},
    "flat, no track drift": {"drift": 0.0}, "flat, drift 0.1 px": {"drift": 0.1},
    "flat, refine": {"start": "refine"},
    "70 deg lens, flat": {"lens": "70"}, "70 deg lens, tip 10 deg": {"lens": "70", "tilt": 10},
    "120 deg lens, flat": {"lens": "120"}, "120 deg lens, tip 10 deg": {"lens": "120", "tilt": 10},
}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seeds", type=int, default=4)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--only")
    ap.add_argument("--out", default="results/study.jsonl")
    a = ap.parse_args()
    todo = [(n, c) for n, c in CASES.items() if not a.only or a.only in n]
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    print(f"{'case':26s} {'start':>6s} {'rms px':>7s} {'worst':>6s} {'p95':>6s} {'claims':>6s} {'f %':>6s} {'s':>4s}")
    with ProcessPoolExecutor(a.jobs) as ex, open(a.out, "w") as f:
        jobs = {n: [ex.submit(case, (c, s)) for s in range(a.seeds)] for n, c in todo}
        for n, js in jobs.items():
            rs = [j.result() for j in js]
            cs = [r[k] for r in rs for k in ("cam0", "cam1")]
            med = lambda k: np.median([abs(c[k]) for c in cs])
            print(f"{n:26s} {med('start'):6.1f} {med('rms'):7.2f} {max(c['rms'] for c in cs):6.2f} {med('p95'):6.2f} "
                  f"{med('predicted'):6.2f} {med('f_err_pct'):6.2f} {np.median([r['s'] for r in rs]):4.0f}", flush=True)
            for r in rs:
                f.write(json.dumps({"case": n, **r}) + "\n")


if __name__ == "__main__":
    main()
