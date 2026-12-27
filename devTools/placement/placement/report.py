"""Tables from the scores: python -m placement.report

A setup's error on a drive is the median over the calibration draws and IMUs. Setups are compared drive
by drive with the control (ratio of the errors), and the ratios averaged as a geometric mean. The
range is a 90% bootstrap over drives: with few drives it says how much they agree, not more.
"""

from __future__ import annotations

import argparse
import collections
import json
from pathlib import Path

import numpy as np

from . import setups
from .drives import OUT

METRICS = {"vo": "ate_m", "vio": "ate_m", "vio_tags": "field_rmse_m"}
LOST_M, LOST_COVERAGE = 1.0, 0.5
FLOOR_M = 0.005  # below this a ratio compares noise


def load(folder):
    read = lambda n: [json.loads(x) for x in (Path(folder) / n).read_text().splitlines()]
    return read("runs.jsonl"), read("facts.jsonl")


def error(r):
    """The run's error, a lost run counted as LOST_M."""
    v = r.get(METRICS[r["mode"]])
    return LOST_M if v is None or r["coverage"] < LOST_COVERAGE else min(v, LOST_M)


def lost(r):
    return error(r) >= LOST_M


def per_drive(runs, mode, value=error):
    d = collections.defaultdict(list)
    for r in runs:
        if r["mode"] == mode:
            d[r["setup"], r["drive"]].append(value(r))
    return {k: float(np.median(v)) for k, v in d.items()}


def ratios(errors, setup):
    """{drive: error / the control's}"""
    return {d: max(e, FLOOR_M) / max(errors["control", d], FLOOR_M)
            for (s, d), e in errors.items() if s == setup and ("control", d) in errors}


def summary(ratio, n=4000):
    x = np.log(list(ratio.values()))
    rng = np.random.default_rng(0)
    b = rng.choice(x, (n, len(x))).mean(1)
    return float(np.exp(x.mean())), *np.exp(np.percentile(b, [5, 95])), int((x < 0).sum()), len(x)


def moving(poses, drive, renders, speed=0.2):
    """The poses while the robot drives: standing still gives the same one over and over."""
    f = Path(renders) / drive.replace("/", "_") / "control/mav0/state_groundtruth_estimate0/data.csv"
    g = np.loadtxt(f, delimiter=",", comments="#", usecols=(0, 1, 2))
    at = lambda t: np.array([np.interp(t, g[:, 0] * 1e-9, g[:, i]) for i in (1, 2)])
    return [q for q in poses if np.linalg.norm(at(q[0] + 0.05) - at(q[0] - 0.05)) / 0.1 > speed]


def table(head, rows):
    return "\n".join("| " + " | ".join(map(str, r)) + " |" for r in [head, ["---"] + ["---:"] * (len(head) - 1), *rows])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("results", nargs="?", default=str(Path(__file__).resolve().parents[1] / "results"))
    ap.add_argument("--renders", default=str(OUT))
    a = ap.parse_args()
    runs, facts = load(a.results)
    drives = sorted({r["drive"] for r in runs})
    print(f"{len(drives)} drives, {len(runs)} runs\n")
    errs = {m: per_drive(runs, m) for m in METRICS}
    rows = []
    for s in setups.SETUPS:
        row = [s]
        for m in METRICS:
            e = [v for (n, _), v in errs[m].items() if n == s]
            g, lo, hi, better, n = summary(ratios(errs[m], s))
            row += [f"{np.median(e):.3f}", "1" if s == "control" else f"{g:.2f} ({lo:.2f} to {hi:.2f}), {better}/{n}"]
        rows.append(row + [f"{100 * np.mean([lost(r) for r in runs if r['setup'] == s]):.0f}%"])
    print("Error (m, median over drives), and against the control: ratio (90% range), drives better\n")
    print(table(["Setup", "VO", "", "VIO", "", "VIO + tags", "", "Lost"], rows), "\n")

    rows = []
    for s in setups.SETUPS:
        f = [x for x in facts if x["setup"] == s]
        seen = np.concatenate([x["tags_seen"] for x in f])
        p = np.array([q for x in f for q in x["tag_poses"]]).reshape(-1, 5)
        med = lambda k: f"{np.median(k):.2f}" if len(k) else "-"
        rows.append([s, f"{100 * np.mean(seen > 0):.0f}%", f"{100 * np.mean(seen > 1):.0f}%", med(p[:, 2]),
                     med(p[p[:, 1] == 1, 3]), med(p[p[:, 1] > 1, 3]), med(p[:, 4])])
    print("Tags the left camera sees\n")
    print(table(["Setup", "Frames with a tag", "with two or more", "Distance (m)", "One tag's error (m)", "Several tags' (m)", "Heading (deg)"], rows), "\n")

    print("Error of a pose from tags by distance while driving (m): median, 90th percentile\n")
    edges = [0, 2, 3, 4, 6, 9]
    rows = []
    for fov in (50, 70, 100, 120):
        # The baseline setups have the control's left images: count those once
        same = [x for x in facts if setups.SETUPS[x["setup"]].fov_deg == fov and not x["setup"].startswith("baseline")]
        p = np.array([q for x in same for q in moving(x["tag_poses"], x["drive"], a.renders)]).reshape(-1, 5)
        for what, k in (("one tag", p[:, 1] == 1), ("several", p[:, 1] > 1)):
            cells = []
            for lo, hi in zip(edges, edges[1:]):
                e = p[k & (p[:, 2] >= lo) & (p[:, 2] < hi), 3]
                cells.append(f"{np.median(e):.3f}, {np.percentile(e, 90):.2f}" if len(e) >= 20 else "-")
            rows.append([f"{fov} deg, {what}", *cells])
    print(table(["Lens", *(f"{lo} to {hi} m" for lo, hi in zip(edges, edges[1:]))], rows), "\n")

    rows = []
    for d in drives:
        f = next(x for x in facts if x["drive"] == d and x["setup"] == "control")
        z = [v for v in f["depth_m"] if v]
        rows.append([d, f"{f['path_m']:.1f}", f"{np.median(z):.1f}" if z else "-", *(f"{errs[m]['control', d]:.3f}" for m in METRICS)])
    print("The drives, control setup\n")
    print(table(["Drive", "Path (m)", "Distance to the scene (m)", "VO (m)", "VIO (m)", "VIO + tags (m)"], rows))


if __name__ == "__main__":
    main()
