"""What the way from the IMU to the coprocessor costs VIO (IMULINK.md).

    python -m pvbench.imulink loops LOGS LINK.npz                          # main loop times of match logs
    python -m pvbench.imulink run LIBRARY WORK --loops LINK.npz --replay vioReplay [--tags] [--jobs 9]
    python -m pvbench.imulink score LIBRARY WORK [--csv FILE]
    python -m pvbench.imulink links LIBRARY WORK --loops LINK.npz                  # what each link delivers

A simulated Pigeon 2 with 200 readings a second goes over each link: which readings arrive, with
which times, and when. Our VIO then runs on them, set as on a robot. WORK gets about 24 GB.
"""

from __future__ import annotations

import argparse
import csv
import os
import shutil
import sys
import zlib
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

PERIOD = 0.005  # s, of the IMU and of what sends its readings
LOOP = 0.020  # s, of the robot's main loop
# One team with a fast main loop, one with a slow one: folders of the log collection
TEAMS = {"fast": "Team-2151", "slow": "FRC1257_2024"}
LINKS = ("exact", "can", "notifier", "periodic_fast", "periodic_slow", "periodic_fast_read", "periodic_slow_read")
CYCLE, ENABLED = "/RealOutputs/LoggedRobot/FullCycleMS", "/DriverStation/Enabled"
# Assumed (s): the bus, until other devices' messages are through; how late a Notifier's thread wakes; the
# clock synchronization's error; the network
BUS, BUS_MEAN = 0.00025, 0.00015
NOTIFIER_MEAN = 0.0003
CLOCK, CLOCK_SWING = 0.0003, 0.0001
NETWORK, NETWORK_MEAN = 0.0008, 0.0005


def callback_times(loops, t0, t1, rng):
    """When TimedRobot.addPeriodic(PERIOD) runs beside a main loop that takes LOOPS (s) in turn. Both
    are on one thread: a callback that is due waits for the loop, runs once, and skips what it missed."""
    i, n = int(rng.integers(len(loops))), 0
    due, loop_due, free = t0 + rng.uniform(0, PERIOD), t0, t0
    out = []
    while free < t1:
        if loop_due <= due:
            free = max(free, loop_due) + loops[(i + n) % len(loops)]
            n += 1
            loop_due += LOOP * (1 + np.floor(max(0.0, free - loop_due) / LOOP))
        else:
            start = max(free, due)
            out.append(start)
            free = start + 5e-5
            due += PERIOD * (1 + np.floor((start - due) / PERIOD))
    return np.array(out)


def deliver(rows, link, loops, seed):
    """(ROWS (time in s first) as the estimator gets them over LINK, when each arrives)"""
    rng = np.random.default_rng([seed, zlib.crc32(link.encode())])
    rows = rows.copy()
    t = rows[:, 0].copy()
    if link == "exact":
        return rows, t
    bus = np.maximum.accumulate(t + BUS + rng.exponential(BUS_MEAN, len(t)))
    if link == "can":
        rows[:, 0] = bus
        return rows, bus
    if link == "notifier":
        # Its clock is not the IMU's, so now and then it meets the same reading twice or misses one
        sent = np.arange(t[0] + rng.uniform(0, PERIOD), t[-1], PERIOD * (1 + 2e-5))
        sent = np.maximum.accumulate(sent + rng.exponential(NOTIFIER_MEAN, len(sent)))
    else:
        sent = callback_times(loops[link.split("_")[1]], t[0], t[-1], rng)
    k = np.searchsorted(bus, sent, side="right") - 1  # the newest reading by then
    new = (k >= 0) & np.r_[True, np.diff(k) > 0]
    sent, k = sent[new], k[new]
    rows = rows[k]
    rows[:, 0] = (sent if link.endswith("_read") else bus[k]) + CLOCK + CLOCK_SWING * np.sin(sent / 7)
    return rows, np.maximum.accumulate(sent + NETWORK + rng.exponential(NETWORK_MEAN, len(sent)))


def _loops_of_log(path):
    from vioconv.wpilog import WpiLog

    r = WpiLog(path).read([CYCLE, ENABLED])
    if CYCLE not in r or ENABLED not in r:
        return np.zeros(0)
    c, e = r[CYCLE], r[ENABLED]
    i = np.searchsorted(e.t, c.t, side="right") - 1
    return np.asarray(c.v, float)[(i >= 0) & np.asarray(e.v, bool)[np.maximum(i, 0)]] * 1e-3


def measure_loops(logs, out):
    """Each team's main loop times while enabled, from its six largest logs up to 60 MB."""
    sys.path.insert(0, str(Path(__file__).parents[2] / "datasets"))
    found = {}
    for name, team in TEAMS.items():
        paths = [p for p in Path(logs).rglob("*.wpilog")
                 if team in str(p) and "_sim" not in p.name and p.stat().st_size < 60e6]
        runs = [_loops_of_log(p) for p in sorted(paths, key=lambda p: (-p.stat().st_size, p.name))[:6]]
        found[name] = np.concatenate([r for r in runs if len(r) > 1000])
        p = np.percentile(found[name], [50, 90, 99]) * 1e3
        print(f"{name}: {len(found[name])} loops, median {p[0]:.1f}, 90% {p[1]:.1f}, 99% {p[2]:.1f} ms, "
              f"{100 * np.mean(found[name] > LOOP):.1f}% longer than {LOOP * 1e3:.0f} ms")
    np.savez(out, **found)


def drives(library):
    """The first three of every scenario."""
    from . import simlib as S

    return [d for d in S.simulations(library) if d.name in ("v00", "v01", "v02")]


def _folder(work, src):
    return Path(work) / "drives" / f"{src.parent.name}_{src.name}"


def prepare(work, src):
    from . import simlib as S  # first: it puts devTools/sim on the path
    from frcsim import imudevices as I

    d = _folder(work, src)
    if not (d / "ok").exists():
        S.prepare(src, d / "img")
        sim = I.rebuild(src)
        I.write(sim, "pigeon2", d / "pigeon2", int(sim.cfg["seed"]))
        (d / "ok").write_text("")


def readings(work, src):
    rows = np.loadtxt(_folder(work, src) / "pigeon2" / "data.csv", delimiter=",", comments="#")
    rows[:, 0] *= 1e-9
    return rows[::2]  # of 400 a second


def _replay(work, loops, exe, tags, job):
    from . import simlib as S

    seed, src, link = job
    d = _folder(work, src)
    if tags and not (d / "img" / "field.json").exists():
        return
    out = Path(work) / "est" / f"{link}{'_tags' if tags else ''}" / f"{d.name}.txt"
    if out.exists():
        return
    w = Path(work) / "tmp" / f"{d.name}-{link}-{int(tags)}"
    shutil.rmtree(w, ignore_errors=True)
    (w / "imu").mkdir(parents=True)
    shutil.copy(d / "pigeon2" / "sensor.yaml", w / "imu")
    rows, _ = deliver(readings(work, src), link, loops, seed)
    lines = (f"{round(r[0] * 1e9)}," + ",".join(f"{x:.9f}" for x in r[1:]) for r in rows)
    (w / "imu" / "data.csv").write_text("\n".join(["#timestamp [ns]", *lines, ""]))
    ds = S.with_imu(d / "img", w / "imu", w / "ds", S.continuous_window(src))
    S.replay(exe, ds, out, ["--mode", "vio", "--imu-noise-scale", str(S.NOISE_SCALE), "--no-gt-start", *S.SHIPPED,
                            *(["--tags"] if tags else [])])
    for j in (w / "ds" / "mav0").iterdir():  # unlink junctions before deleting, never through them
        if j.is_junction():
            os.rmdir(j)
    shutil.rmtree(w)


def _score(library, work, src):
    from . import simlib as S
    from .dataset import Dataset

    ds, win, rows = Dataset.load(src), S.continuous_window(src), []
    for e in sorted((Path(work) / "est").iterdir()):
        p = e / f"{_folder(work, src).name}.txt"
        if not p.with_suffix(".log").exists():
            continue
        tags = e.name.endswith("_tags")
        s = S.score_file(p, ds.gt, ds.frames[0] * 1e-9, tags, win)
        error = s.get("field_rmse_m" if tags else "ate_m", np.inf)
        lost = s["coverage"] < 0.5 or error > 1
        rows.append({"drive": S.sim_name(src), "link": e.name.removesuffix("_tags"), "tags": int(tags),
                     "coverage": round(s["coverage"], 4), "lost": int(lost), "error_m": round(error, 5)})
    return rows


def summarize(rows):
    """Lines: every link against CAN, on the drives where neither was lost. Lost counts as worst."""
    out = []
    for tags in (0, 1):
        by = {}
        for r in rows:
            if r["tags"] == tags:
                by.setdefault(r["link"], {})[r["drive"]] = np.inf if r["lost"] else r["error_m"]
        for link in (x for x in LINKS if x in by):
            names = sorted(set(by[link]) & set(by["can"]))
            a, b = (np.array([by[x][n] for n in names]) for x in (link, "can"))
            ok = np.isfinite(a) & np.isfinite(b)
            r, rng = np.log(a[ok] / b[ok]), np.random.default_rng(0)
            lo, hi = np.percentile([rng.choice(r, len(r)).mean() for _ in range(2000)], [2.5, 97.5])
            out.append(f"{'tags' if tags else 'no tags':8s}{link:20s}{len(names):3d} drives  median {100 * np.median(a):4.1f} cm  "
                       f"90% {100 * np.sort(a)[int(0.9 * (len(a) - 1))]:5.1f} cm  lost {int(np.sum(~np.isfinite(a)))}  "
                       f"{np.exp(r.mean()):.2f} times CAN ({np.exp(lo):.2f} to {np.exp(hi):.2f})")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="what", required=True)
    p = sub.add_parser("loops")
    p.add_argument("logs")
    p.add_argument("out")
    p = sub.add_parser("run")
    p.add_argument("library")
    p.add_argument("work")
    p.add_argument("--loops", required=True)
    p.add_argument("--replay", required=True)
    p.add_argument("--tags", action="store_true")
    p.add_argument("--links", nargs="+", default=LINKS, choices=LINKS)
    p.add_argument("--jobs", type=int, default=9)
    p = sub.add_parser("score")
    p.add_argument("library")
    p.add_argument("work")
    p.add_argument("--csv")
    p = sub.add_parser("links")
    p.add_argument("library")
    p.add_argument("work")
    p.add_argument("--loops", required=True)
    a = ap.parse_args(argv)
    if a.what == "loops":
        return measure_loops(a.logs, a.out)
    src = drives(a.library)
    if a.what == "run":
        loops = dict(np.load(a.loops))
        with ProcessPoolExecutor(min(a.jobs, 7)) as ex:
            list(ex.map(partial(prepare, a.work), src))
        jobs = [(seed, d, link) for link in a.links for seed, d in enumerate(src)]
        with ThreadPoolExecutor(a.jobs) as ex:
            list(ex.map(partial(_replay, a.work, loops, a.replay, a.tags), jobs))
    elif a.what == "links":
        loops = dict(np.load(a.loops))
        for link in LINKS:
            kept, gap = [], []
            for seed, d in enumerate(src):
                rows = readings(a.work, d)
                got, _ = deliver(rows, link, loops, seed)
                kept.append(len(got) / len(rows))
                gap.append(np.diff(got[:, 0]).max() * 1e3)
            print(f"{link:20s}{100 * np.mean(kept):4.0f}% arrive, longest gap {np.median(gap):.0f} ms in the median, {max(gap):.0f} ms at most")
    else:
        with ProcessPoolExecutor(6) as ex:
            rows = [r for x in ex.map(partial(_score, a.library, a.work), src) for r in x]
        if a.csv:
            with open(a.csv, "w", newline="") as f:
                w = csv.DictWriter(f, rows[0].keys(), lineterminator="\n")
                w.writeheader()
                w.writerows(rows)
        print("\n".join(summarize(rows)))


if __name__ == "__main__":
    main()
