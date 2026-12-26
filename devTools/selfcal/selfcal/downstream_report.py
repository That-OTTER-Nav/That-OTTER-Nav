"""Medians of a downstream run: python -m selfcal.downstream_report [results/downstream.jsonl]"""

import json
import sys

import numpy as np

COLS = (("vo", "ate_m"), ("vio", "ate_m"), ("vio_tags", "field_rmse_m"))


def main():
    rows = [json.loads(x) for x in open(sys.argv[1] if len(sys.argv) > 1 else "results/downstream.jsonl")]
    by = {}
    for r in rows:
        by.setdefault(r["pair"], {})[r["calibration"]] = [r[m][k] for m, k in COLS]
    for need in (("true", "learned", "charuco", "start"), ("true", "learned", "start")):
        p = [v for v in by.values() if all(n in v for n in need)]
        print(f"\n{len(p)} drives with {', '.join(need)}: median error (m), and its median ratio to the true lens's\n| Lens | VO | VIO | VIO + tags |\n|---|---:|---:|---:|")
        for n in need:
            a, t = (np.array([v[x] for v in p], float) for x in (n, "true"))
            print(f"| {n} | " + " | ".join(f"{np.median(a[:, i]):.3f} ({np.median(a[:, i] / t[:, i]):.2f}x)" for i in range(3)) + " |")


if __name__ == "__main__":
    main()
