"""What makes AprilTag poses worse than their stated uncertainty.

    python -m pvbench.tagtrust TRACE.csv [TRACE.csv ...]

Reads the per-detection traces `vioReplay --tags --tag-trace` writes (pvbench.simlib saves one per
simulation) and prints, per recording, the error against the stated 1-sigma and the rank
correlation of that ratio with distance, speed, turn rate, vibration and so on. A factor deserves a
place in the tag covariance when its correlation has the same sign and is over about 0.2 in most
recordings; one recording is not a reason. Offline only: it uses the ground truth.
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.stats import spearmanr

FACTORS = ("distance_m", "edge_px", "incidence_deg", "spread_px", "radius", "margin", "speed", "turn_dps", "vibration", "known",
           "rms_px")
MIN_POSES = 20


def load(path):
    """Columns of the detections that gave a full pose with a known error, or None if too few."""
    with open(path, newline="") as f:
        rows = [r for r in csv.DictReader(f) if float(r["nees"]) >= 0]
    if len(rows) < MIN_POSES:
        return None
    keys = (*FACTORS, "tag_pos_err_m", "tag_pos_sigma_m", "nees")
    return {k: np.array([float(r[k]) for r in rows]) for k in keys}


def analyse(d):
    """{poses, err_m, ratio, nees, <factor>: rank correlation with error/sigma}; medians."""
    ratio = d["tag_pos_err_m"] / d["tag_pos_sigma_m"]
    out = {"poses": len(ratio), "err_m": np.median(d["tag_pos_err_m"]), "ratio": np.median(ratio), "nees": np.median(d["nees"])}
    for f in FACTORS:
        out[f] = float(spearmanr(d[f], ratio)[0]) if np.ptp(d[f]) > 0 and np.ptp(ratio) > 0 else float("nan")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("traces", nargs="+", type=Path)
    found = {p: analyse(d) for p in ap.parse_args(argv).traces if (d := load(p)) is not None}
    if not found:
        print(f"no trace has {MIN_POSES} tag poses with a known error")
        return 1
    for p, r in found.items():
        print(f"{p}: {r['poses']} poses, median error {r['err_m']:.3f} m, error/sigma {r['ratio']:.2f}, NEES {r['nees']:.1f} (5.3 is ideal)")
    print(f"\n{'factor':14} {'median':>7}  same sign and over 0.2 in")
    for f in FACTORS:
        v = np.array([r[f] for r in found.values()])
        v = v[np.isfinite(v)]
        if len(v):
            m = np.median(v)
            print(f"{f:14} {m:+7.2f}  {np.sum(v * np.sign(m) > 0.2)} of {len(v)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
