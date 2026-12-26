"""What a learned lens is worth to the VIO: python -m selfcal.downstream LEARNED.jsonl --replay EXE

For each learned pair of lenses, vio-core's vioReplay runs on *other* drives of the same scenario
that have the same lenses. Compared on each: the true lenses, the learned ones, a ChArUco
calibration (results/charuco.jsonl, 1 mm bent board), and what the solve started from. The cameras'
places on the robot are true in all of them, turned by what each lens calibration can't tell from
a turn; for the learned ones the turn between the cameras is the one learned with them.
"""

from __future__ import annotations

import argparse
import json
import re
import shutil
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
sys.path[:0] = [str(HERE.parents[2] / "bench"), str(HERE.parents[2] / "sim")]

from . import lens, recording, run  # noqa: E402

LIB = Path("D:/frc-sim-library/v3")


def as_calibration(ds, lenses, R_rl=None, R_il=None):
    """[(camera, T_BS)] as pvbench takes them; with R_rl, the right camera turned from the left one as
    that solve found (their distance stays the true one, which a ruler gives), and with R_il
    both turned on the IMU as it found."""
    from frcsim.camera import CameraModel

    true, _, _, _ = ds.truth()
    out = []
    for c in (0, 1):
        T = np.array(ds.cams[c]["T_BS"]["data"], float).reshape(4, 4)
        w, h = ds.size[c]
        _, R = lens.compare(lenses[c], true[c], (w, h))
        T[:3, :3] = T[:3, :3] @ R.T  # learned ray = R true ray
        if c == 0 and R_il is not None:
            T[:3, :3] = R_il
        if c == 1 and R_rl is not None:
            T[:3, :3] = out[0][1][:3, :3] @ np.asarray(R_rl).T
        K, d, _ = lens.to_opencv(lenses[c], (w, h))
        out.append((CameraModel(w, h, K[0, 0], K[1, 1], K[0, 2], K[1, 2], d), T))
    return out


def job(args):
    src, what, lenses, R_rl, exe, tmp = args
    from pvbench import simlib
    from pvbench.dataset import Dataset

    src, tmp = Path(src), Path(tmp)
    ds = recording.Dataset(src)
    name = f"{src.parent.name}_{src.name}"
    work = tmp / f"{name}_{what}"
    shutil.rmtree(work, ignore_errors=True)
    try:
        simlib.calibration = lambda _: as_calibration(ds, np.array(lenses), R_rl)
        win = simlib.continuous_window(src)
        simlib.prepare(src, work / "prep")
        d = simlib.with_imu(work / "prep", src / "mav0/imu0", work / "run", win)
        res = {}
        gt = Dataset.load(src)
        frames = gt.frames[0] * 1e-9
        for mode, a in (("vo", ["--mode", "vo", "--no-gt-start"]),
                        ("vio", ["--mode", "vio", "--imu-noise-scale", "10", "--no-gt-start"]),
                        ("vio_tags", ["--mode", "vio", "--imu-noise-scale", "10", "--no-gt-start", "--tags"])):
            est = work / f"{mode}.txt"
            code = simlib.replay(exe, d, est, a, threads=2)
            s = simlib.score_file(est, gt.gt, frames, mode == "vio_tags", win)
            res[mode] = {k: s.get(k) for k in ("coverage", "ate_m", "field_rmse_m", "rpe_1s_m", "yaw_rmse_deg")}
            if code:  # a crash, such as no memory left, is not the VIO losing its way
                res[mode]["exit"] = code
        return {"sim": f"{src.parent.name}/{src.name}", "calibration": what, **res}
    finally:
        # Junctions first: removing the tree must not follow them
        for c in ("cam0", "cam1", "state_groundtruth_estimate0"):
            j = work / "run/mav0" / c
            if j.is_dir():
                j.rmdir() if j.is_junction() else None
        shutil.rmtree(work, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("learned")
    ap.add_argument("--replay", default=str(HERE.parents[3] / "vio-core/build/install/vioReplay/windowsx86-64/lib/vioReplay.exe"))
    ap.add_argument("--tests", type=int, default=1, help="other drives per learned pair")
    ap.add_argument("--per-scenario", type=int, default=2)
    ap.add_argument("--tmp", default="D:/selfcal_tmp")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--fill", action="store_true", help="only run again what crashed or is missing in --out")
    ap.add_argument("--out", default="results/downstream.jsonl")
    a = ap.parse_args()
    learned = [r for r in map(json.loads, open(a.learned)) if "error" not in r]
    board = [r for r in map(json.loads, open("results/charuco.jsonl")) if r["bow_mm"] > 0]
    todo, per = [], {}
    # As in use: a solve that doubts itself is not used
    learned = [r for r in learned if max(r["cam0"]["predicted"], r["cam1"]["predicted"]) < 0.4]
    has_imu = lambda d: (LIB / d / "mav0/imu0/data.csv").exists()
    for i, r in enumerate(learned):
        scen, own = r["dataset"].split("/")
        per[scen] = per.get(scen, 0) + 1
        if per[scen] > a.per_scenario:
            continue
        true = np.array([r["cam0"]["true"], r["cam1"]["true"]])
        same = [q["dataset"] for q in learned if q["dataset"].split("/")[0] == scen and (has_imu(q["dataset"]) or q is r)]
        if len(same) < 2:
            continue
        k = same.index(r["dataset"])
        ds0 = recording.Dataset(LIB / r["dataset"])
        start = run.start_values(ds0, r["start"], r["seed"])[0]
        kind = min(("70", "100", "120"), key=lambda n: abs({"70": 950, "100": 683, "120": 611}[n] - true[0][0]))
        boards = [b["est"] for b in board if b["lens"] == kind]
        for j in range(1, a.tests + 1):
            t = same[(k + j) % len(same)]
            if t == r["dataset"]:
                continue
            for what, L in (("true", true), ("learned", [r["cam0"]["lens"], r["cam1"]["lens"]]), ("start", start),
                            ("charuco", [boards[(2 * i) % len(boards)], boards[(2 * i + 1) % len(boards)]] if boards else None)):
                if L is not None and not (what == "charuco" and abs(true[0][0] - 914) < 5):  # no board run for that lens
                    todo.append((str(LIB / t), what, np.array(L).tolist(), r["ext"]["R"] if what == "learned" else None, a.replay, a.tmp + f"/{i}_{j}"))
    kept = []
    if a.fill:
        kept = [r for r in map(json.loads, open(a.out)) if all(r[m]["coverage"] and "exit" not in r[m] for m in ("vo", "vio", "vio_tags"))]
        have = {(r["pair"], r["calibration"]) for r in kept}
        todo = [t for t in todo if (Path(t[5]).name, t[1]) not in have]
    print(f"{len(todo)} runs")
    with ProcessPoolExecutor(a.jobs) as ex, open(a.out, "w") as f:
        f.writelines(json.dumps(r) + "\n" for r in kept)
        for args, r in zip(todo, ex.map(job, todo)):
            r["pair"] = Path(args[5]).name
            f.write(json.dumps(r) + "\n")
            f.flush()
            g = lambda m, k: "-" if r[m].get(k) is None else f"{r[m][k]:.3f}"
            print(f"{r['pair']:>5s} {r['sim']:28s} {r['calibration']:8s} VO {g('vo', 'ate_m')} VIO {g('vio', 'ate_m')} "
                  f"VIO+tags {g('vio_tags', 'field_rmse_m')} m", flush=True)


if __name__ == "__main__":
    main()
