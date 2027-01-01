"""How fast VIO drifts without tags, in the simulated matches.

    python -m pvbench.drift LIBRARY RESULTS

RESULTS is a pvbench.simlib output with the system `vio_shipped`. A window of T seconds starts at the true
position and heading; its drift is the horizontal error at its end. A run's drift after T is the median over
its windows. Runs are shorter than the longest T, so the time to reach a drift is estimated as in a
survival study (Kaplan-Meier): a run that ends before it drifted that far counts until its end.
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

from . import simlib
from .dataset import Dataset

STEP_S = 0.1
WINDOWS_S = [0.5 * i for i in range(1, 61)]
LIMIT_CM = 11.0


def drift(t, est, est_yaw, true, true_yaw):
    """{window in s: median drift in cm}, from positions as complex numbers every STEP_S."""
    out = {}
    for w in WINDOWS_S:
        k = round(w / STEP_S)
        if len(t) > k + 5:
            turn = np.exp(1j * (true_yaw[:-k] - est_yaw[:-k]))
            out[w] = float(100 * np.median(np.abs((est[k:] - est[:-k]) * turn - (true[k:] - true[:-k]))))
    return out


def time_to(runs, limit):
    """[(s, share of the runs that have drifted by LIMIT cm)] at each time a run gets there."""
    ends = []
    for r in runs:
        over = [w for w in sorted(r) if r[w] >= limit]
        ends.append((over[0], True) if over else (max(r), False))
    left, out = 1.0, []
    for w in sorted({w for w, reached in ends if reached}):
        left *= 1 - sum(e == (w, True) for e in ends) / sum(e[0] >= w for e in ends)
        out.append((w, 1 - left))
    return out


def _run(src, results):
    est = Path(results) / "est" / simlib.sim_name(src)
    if not (est / "done.json").exists():
        return None
    f = est / "vio_shipped" / f"{json.loads((est / 'done.json').read_text())['drawn_imu']}.txt"
    if not f.exists():
        return None
    vio, gt = simlib.read_tum(f), Dataset.load(src).gt
    t = np.arange(max(vio.t[0], gt.t[0]) + 0.5, min(vio.t[-1], gt.t[-1]), STEP_S)
    if len(t) < 15:
        return None
    args = []
    for x in (vio.interp(t), gt.interp(t)):
        args += [x.p[:, 0] + 1j * x.p[:, 1], np.arctan2(x.R[:, 1, 0], x.R[:, 0, 0])]
    return drift(t, *args)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("library")
    ap.add_argument("results")
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args(argv)
    with ProcessPoolExecutor(a.jobs) as ex:
        runs = [r for r in ex.map(partial(_run, results=a.results), simlib.simulations(a.library)) if r]
    print(f"{len(runs)} runs")
    for w in (1.0, 2.0, 5.0, 10.0, 20.0):
        x = [r[w] for r in runs if w in r]
        print(f"  after {w:4.1f} s: {np.median(x):.1f} cm (90th percentile {np.percentile(x, 90):.1f}), {len(x)} runs")
    reached = time_to(runs, LIMIT_CM)
    for share in (0.1, 0.25, 0.5):
        print(f"  {LIMIT_CM:g} cm in {100 * share:.0f} % of the runs: {next((w for w, s in reached if s >= share), None)} s")


if __name__ == "__main__":
    main()
