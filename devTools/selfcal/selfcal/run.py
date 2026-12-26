"""Self-calibrate recorded datasets and score them: python -m selfcal.run DATASET... [options]

Starts: `refine` (an old calibration of a lens that was since touched) or `datasheet` (only the
field of view, 5% off). Both also misplace the principal point and the camera mounts.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import lens, realign, recording, solve


def rotation_deg(R):
    return float(np.degrees(np.linalg.norm(solve.log(R))))


def start_values(ds, kind, seed):
    """Starting lenses, right-from-left and IMU-from-left: wrong by what an owner would be."""
    rng = np.random.default_rng([seed, int(hashlib.md5(str(ds.path.name).encode()).hexdigest()[:6], 16)])
    true, fit, T_rl, T_il = ds.truth()
    f = ds.path / "photonvision.json"
    pv = (json.loads(f.read_text()) if f.exists() else {}).get("cameras") or {}
    if "lens" not in pv:  # a real camera: about what its lens is sold as
        pv = {"lens": {"hfov_deg": round(2 * np.degrees(np.arctan(ds.size[0][0] / 2 / true[0][lens.F])) / 5) * 5}}
    out = []
    side = rng.choice([-1, 1], 2)
    for i in (0, 1):
        hfov = (pv.get("cam1") or pv).get("lens", pv.get("lens", {})).get("hfov_deg") if i else pv["lens"]["hfov_deg"]
        if kind == "true":
            out.append(true[i])
            continue
        if kind == "refine":
            p = true[i].copy()
            p[lens.F] *= 1 + 0.01 * side[i]
            p[lens.K1] += 0.01 * rng.choice([-1, 1])
            p[lens.CX:lens.CY + 1] += rng.normal(0, 4, 2)
        else:
            p = recording.datasheet(hfov or pv["lens"]["hfov_deg"], ds.size[i], 1 + 0.05 * side[i])
            p[lens.CX:lens.CY + 1] = true[i][lens.CX:lens.CY + 1] + rng.normal(0, 8, 2)
        out.append(p)
    k = 0 if kind == "true" else 1
    ext = T_rl[:3, :3] @ solve.exp(k * rng.normal(0, 0.01, 3)), T_rl[:3, 3] + k * rng.normal(0, 0.002, 3)
    return np.array(out), ext, T_il[:3, :3] @ solve.exp(k * rng.normal(0, 0.02, 3))


def tracks(ds, lenses, mount, o, log):
    """The recording's tracks, kept from an earlier run with the same starting values."""
    src = Path(recording.__file__).read_bytes().split(b"def cut")[0]
    key = hashlib.md5(repr((str(ds.path), lenses.tolist(), mount.tolist(), o["seconds"])).encode() + src).hexdigest()[:16]
    f = Path(__file__).parents[1] / "results/tracks" / f"{key}.npz"
    if f.exists():
        return dict(np.load(f))
    tr = recording.track(ds, lenses, mount, o["seconds"], log)
    f.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(f, **tr)
    return tr


def one(args):
    try:
        return calibrate(*args)
    except Exception as e:  # one bad recording doesn't stop the rest
        import traceback

        name = "/".join(Path(args[0]).parts[-2:])
        return {"dataset": name, **args[1], "error": repr(e)}, f"{name}: FAILED\n{traceback.format_exc()}"


def calibrate(path, o):
    lines = []
    log = lines.append
    t0 = time.time()
    ds = recording.Dataset(path)
    lenses, ext, mount = start_values(ds, o["start"], o["seed"])
    true, fit, T_rl, T_il = ds.truth()
    name = "/".join(Path(path).parts[-2:])
    log(f"{name} ({o['start']}, model fits the true lenses to {max(fit):.3f} px)")
    tr = tracks(ds, lenses, mount, o, log)
    t1 = time.time()
    tr = recording.cut(tr, o["max_track"], not o["tags"], o["min_track"])
    P = prior = recording.initialize(ds, tr, lenses, ext, mount, log)
    for k in range(o["passes"]):
        if k:  # again from the start, now that the lens values are nearly right: other tracks fit
            q = r.problem
            P = recording.initialize(ds, tr, q.lenses, q.ext, q.mount, log)
        r = solve.solve(P, use_gyro=not o["no_gyro"], fix_lens=o["fix_lens"], prior=prior)
    for k in range(o["realigns"]):
        P, used = r.problem, r.used
        if k:  # every track again, seen through the better lens
            P = recording.initialize(ds, tr, P.lenses, P.ext, P.mount, log)
            used = np.ones(len(P.cam), bool)
            q = solve.solve(P, use_gyro=not o["no_gyro"], fix_lens=True, prior=prior)
            P, used = q.problem, q.used
        P = realign.realign(ds, tr["keys"], P, used, log)
        r = solve.solve(P, use_gyro=not o["no_gyro"], fix_lens=o["fix_lens"], prior=prior, start_sigma=1.0)
    out = {"dataset": name, **o, "keyframes": len(P.R), "observations": len(P.cam), "tag_views": len(P.tcam),
           "inliers": r.inliers, "rms": r.rms, "sigma": r.problem.sigma, "tag_rms": r.tag_rms,
           "track_s": round(t1 - t0, 1), "solve_s": round(time.time() - t1, 1)}
    for i in (0, 1):
        e = lens.compare(r.problem.lenses[i], true[i], ds.size[i])[0]
        # Where features were
        c = (r.problem.cam == i) & r.used
        uv = r.problem.uv[c]
        seen = lens.compare(r.problem.lenses[i], true[i], ds.size[i], uv[:: max(1, len(uv) // 2000)])[0] if c.any() else e
        out[f"cam{i}"] = {"lens": r.problem.lenses[i].tolist(), "true": true[i].tolist(), **lens.summary(e),
                          "seen": lens.summary(seen)["rms"],
                          "start": lens.summary(lens.compare(lenses[i], true[i], ds.size[i])[0])["rms"],
                          "predicted": float(np.sqrt(np.mean(solve.predicted_error(r, i) ** 2))),
                          "f_err_pct": 100 * (r.problem.lenses[i][0] / true[i][0] - 1)}
        log(f"  cam{i}: start {out[f'cam{i}']['start']:.1f} px -> rms {out[f'cam{i}']['rms']:.2f}, p95 {out[f'cam{i}']['p95']:.2f}, "
            f"max {out[f'cam{i}']['max']:.2f}, where seen {out[f'cam{i}']['seen']:.2f} (claims {out[f'cam{i}']['predicted']:.2f}); "
            f"f {out[f'cam{i}']['f_err_pct']:+.2f}%")
    R, t = r.problem.ext
    out["gyro"] = "yes" if ds.gyro is not None and not o["no_gyro"] else "no"
    out["cov"] = r.cov[: solve.G_MOUNT, : solve.G_MOUNT].tolist()
    out["mount"] = r.problem.mount.tolist()
    out["ext"] = {"R": R.tolist(), "t": t.tolist(), "rot_err_deg": rotation_deg(R @ T_rl[:3, :3].T),
                  "pos_err_mm": float(1e3 * np.linalg.norm(t - T_rl[:3, 3]))}
    log(f"  residual {r.rms:.2f} px, sigma {r.problem.sigma:.2f}, tags {r.tag_rms:.2f}, {100 * r.inliers:.0f}% used; right camera "
        f"{out['ext']['rot_err_deg']:.3f} deg, {out['ext']['pos_err_mm']:.1f} mm off; {out['track_s']} + {out['solve_s']} s")
    return out, "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("datasets", nargs="+")
    ap.add_argument("--start", default="datasheet", choices=["datasheet", "refine", "true"])
    ap.add_argument("--seconds", type=float)
    ap.add_argument("--no-gyro", action="store_true")
    ap.add_argument("--fix-lens", action="store_true")
    ap.add_argument("--tags", action="store_true", help="also use the tags' corners (blur biases them)")
    ap.add_argument("--max-track", type=int, help="keyframes a point is followed before it counts as a new one")
    ap.add_argument("--min-track", type=int, default=3)
    ap.add_argument("--realigns", type=int, default=1, help="0: keep the frame-to-frame tracks")
    ap.add_argument("--passes", type=int, default=2)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--out")
    a = ap.parse_args()
    o = {k: getattr(a, k) for k in ("start", "seconds", "no_gyro", "fix_lens", "seed", "passes", "tags", "max_track", "min_track", "realigns")}
    if a.out:
        os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    with ProcessPoolExecutor(a.jobs) as ex:
        for out, text in ex.map(one, [(d, o) for d in a.datasets]):
            print(text, flush=True)
            if a.out:
                with open(a.out, "a") as f:
                    f.write(json.dumps(out) + "\n")


if __name__ == "__main__":
    main()
