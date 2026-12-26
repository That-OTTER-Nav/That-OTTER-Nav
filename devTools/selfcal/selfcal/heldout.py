"""Two calibrations on a recording neither came from: python -m selfcal.heldout DATASET LEARNED.jsonl [seconds]

Each lens is held while poses, points and mounts are solved on the same starting tracks. The better
lens leaves smaller residuals, which needs no ground truth: a real camera has none."""

import json
import sys

import numpy as np

from . import lens, realign, recording, run, solve


def fit(ds, tr, lenses, ext, mount):
    P = prior = recording.initialize(ds, tr, lenses, ext, mount, lambda *_: None)
    r = solve.solve(P, fix_lens=True, prior=prior)
    P = realign.realign(ds, tr["keys"], r.problem, r.used, lambda *_: None)
    return solve.solve(P, fix_lens=True, prior=prior, start_sigma=1.0)


def main():
    path, learned = sys.argv[1], [json.loads(x) for x in open(sys.argv[2])]
    o = {"seconds": float(sys.argv[3]) if len(sys.argv) > 3 else 20.0}
    ds = recording.Dataset(path)
    true, _, T, Ti = ds.truth()
    ext, mount = (T[:3, :3], T[:3, 3]), Ti[:3, :3]
    tr = recording.cut(run.tracks(ds, true, mount, o, print), no_tags=True)
    center = np.array([true[0][2:4], true[1][2:4]])
    for name, L in [("published", true)] + [(r["dataset"], np.array([r["cam0"]["lens"], r["cam1"]["lens"]])) for r in learned]:
        r = fit(ds, tr, L, ext, mount)
        P = r.problem
        uv, *_ = solve._visual(P, P.X[P.lm], P.cam, P.frame)
        e = np.linalg.norm(uv - P.uv, axis=1)
        rad = np.linalg.norm(P.uv - center[P.cam], axis=1)
        by = " ".join(f"{np.median(e[(rad >= a) & (rad < a + 100)]):.3f}" for a in range(0, 500, 100) if ((rad >= a) & (rad < a + 100)).sum() > 50)
        print(f"{name:28s} median residual {np.median(e):.3f} px of {len(e)} sightings, {100 * r.used.mean():.0f}% used; by radius (100 px steps) {by}", flush=True)


if __name__ == "__main__":
    main()
