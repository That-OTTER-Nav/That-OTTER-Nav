"""Where a recording's tracks disagree with the truth: python -m selfcal.diagnose DATASET

Solves with the true lenses held, then shows the residual's mean along and across the direction
from the image's center, by distance from it. Noise averages out; what's left bends a learned lens."""

import sys

import numpy as np

from . import lens, recording, run, solve

if __name__ == "__main__":
    o = {"seconds": float(sys.argv[2]) if len(sys.argv) > 2 else 20.0}
    ds = recording.Dataset(sys.argv[1])
    # The cached tracks of a datasheet start
    L, e, m = run.start_values(ds, "datasheet", 0)
    tr = recording.cut(run.tracks(ds, L, m, o, print), no_tags=True)
    true, _, T, Ti = ds.truth()
    P = recording.initialize(ds, tr, true, (T[:3, :3], T[:3, 3]), Ti[:3, :3])
    r = solve.solve(P, fix_lens=True)
    P, u = r.problem, r.used
    uv, *_ = solve._visual(P, P.X[P.lm], P.cam, P.frame)
    d = (P.uv - uv)[u]
    print(f"{sys.argv[1]}: true lens held: residual {r.rms:.2f} px, sigma {P.sigma:.2f}, {100 * u.mean():.0f}% used")
    for c in (0, 1):
        k = P.cam[u] == c
        q = P.uv[u][k] - true[c][2:4]
        rad = np.linalg.norm(q, axis=1)
        a = q / rad[:, None]
        al, ac = np.sum(d[k] * a, 1), d[k][:, 0] * -a[:, 1] + d[k][:, 1] * a[:, 0]
        print(f" cam{c}  radius      n   along  across  (px, median; medians by quadrant of 'along')")
        for lo in range(0, 760, 100):
            b = (rad >= lo) & (rad < lo + 100)
            if b.sum() < 100:
                continue
            quad = [np.median(al[b & (q[:, 0] * sx > 0) & (q[:, 1] * sy > 0)]) if (b & (q[:, 0] * sx > 0) & (q[:, 1] * sy > 0)).sum() > 30 else np.nan
                    for sx in (1, -1) for sy in (1, -1)]
            print(f"      {lo:4d}-{lo + 100:<4d} {b.sum():6d}  {np.median(al[b]):+.3f}  {np.median(ac[b]):+.3f}   " + " ".join(f"{x:+.2f}" for x in quad))
