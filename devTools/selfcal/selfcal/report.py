"""Tables from the runs: python -m selfcal.report results/flat.jsonl [more.jsonl]

Also joins drives with the same lens, each weighted by its own uncertainty, as a robot could that
calibrates a little in every match."""

import json
import sys
from itertools import combinations

import numpy as np

from . import lens


def join(runs):
    """[(parameters, covariance)] -> one estimate."""
    J, b = np.zeros((lens.N, lens.N)), np.zeros(lens.N)
    for p, C in runs:
        d = np.sqrt(np.diag(C)) + 1e-12
        I = np.linalg.inv(C / np.outer(d, d) + 1e-6 * np.eye(lens.N)) / np.outer(d, d)
        J, b = J + I, b + I @ p
    s = 1 / np.sqrt(np.diag(J))
    return s * np.linalg.solve(J * np.outer(s, s), s * b)


def main():
    rows = [r for f in sys.argv[1:] for r in map(json.loads, open(f))]
    ok = [r for r in rows if "error" not in r]
    print(f"{len(ok)} of {len(rows)} runs solved")
    print("| Recording | Lens f | Keyframes | Start | Learned: left / right | Claimed | Gyro |\n|---|---:|---:|---:|---:|---:|---|")
    for r in sorted(ok, key=lambda r: r["dataset"]):
        a, b = r["cam0"], r["cam1"]
        print(f"| {r['dataset']} | {a['true'][0]:.0f} | {r['keyframes']} | {a['start']:.0f} / {b['start']:.0f} | {a['rms']:.2f} / {b['rms']:.2f} "
              f"| {a['predicted']:.2f} / {b['predicted']:.2f} | {r.get('gyro', '')} |")
    cams = [(r, c, r[c]) for r in ok for c in ("cam0", "cam1")]
    e = np.array([c["rms"] for *_, c in cams])
    claim = np.array([c["predicted"] for *_, c in cams])
    print(f"\nall lenses: median {np.median(e):.2f} px, 75% {np.percentile(e, 75):.2f}, 90% {np.percentile(e, 90):.2f}, worst {e.max():.2f}")
    k = claim < 0.4
    print(f"claims under 0.4 px ({k.sum()} of {len(k)}): median {np.median(e[k]):.2f}, worst {e[k].max():.2f}; error / claim median {np.median(e / claim):.2f}, 90% {np.percentile(e / claim, 90):.2f}")
    # Drives joined
    size = (1280, 800)
    groups = {}
    for r, c, v in cams:
        if v["predicted"] < 0.6:
            C = np.array(r["cov"])
            i = slice(0, 10) if c == "cam0" else slice(10, 20)
            groups.setdefault((round(v["true"][0], 1), c), []).append((np.array(v["lens"]), C[i, i], np.array(v["true"])))
    print("\n| Lens | Drives with it | 1 drive | 2 joined | 3 joined |\n|---|---:|---:|---:|---:|")
    for (f, c), g in sorted(groups.items()):
        if len(g) < 3:
            continue
        cells = []
        for n in (1, 2, 3):
            es = [lens.summary(lens.compare(join([x[:2] for x in s]), s[0][2], size)[0])["rms"] for s in combinations(g, n)]
            cells.append(f"{np.median(es):.2f} (worst {max(es):.2f})")
        print(f"| f {f:.0f}, {c} | {len(g)} | " + " | ".join(cells) + " |")


if __name__ == "__main__":
    main()
