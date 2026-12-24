"""pvbench: run modes over datasets (x IMU presets) and report.

    python -m pvbench run --mode wheel_odometry odometry_heading --dataset D:/frc-sim-library/v1/*/v0* [--imu pigeon2 navx_mxp] [--name RUN]
    python -m pvbench report results/RUN
    python -m pvbench modes
    python -m pvbench tags DATASET... [--detectors photonvision napa ...] [--stride N] [--out DIR]
"""

from __future__ import annotations

import argparse
import glob
import json
import sys
import time
import traceback
from pathlib import Path

from . import metrics, modes, report
from .dataset import Dataset
from .traj import Trajectory

RESULTS = Path(__file__).resolve().parents[1] / "results"


def _datasets(patterns):
    out = []
    for pat in patterns:
        hits = sorted(glob.glob(pat)) or [pat]
        out += [Path(h) for h in hits if (Path(h) / "mav0").is_dir()]
    return out


def _run(args):
    reg = modes.load_registry(args.modes_file)
    root = Path(args.out) if args.out else RESULTS / (args.name or time.strftime("%Y%m%d-%H%M%S"))
    root.mkdir(parents=True, exist_ok=True)
    dsets = _datasets(args.dataset)
    if not dsets:
        print("[pvbench] no datasets matched", file=sys.stderr)
        return 2
    failures = 0
    for d in dsets:
        for imu in (args.imu or [None]):
            imu = None if imu in (None, "", "recorded") else imu
            if imu:
                from .imuswap import with_imu

                d_eval = with_imu(d, imu, root / "_datasets", seed=args.seed)
            else:
                d_eval = d
            ds = Dataset.load(d_eval)
            name = Dataset.load(d).name
            for mode in args.mode:
                out = root / name.replace("/", "__") / (mode + (f"__imu_{imu}" if imu else ""))
                rec = {"mode": mode, "imu": imu, "dataset": name, "dataset_path": str(d)}
                try:
                    cost = modes.run(mode, ds, out, reg)
                    est = Trajectory.from_csv(out / "estimate.csv")
                    rec.update(metrics.evaluate(est, ds, cost, out / "timing.csv"))
                    rec["dataset"] = name
                    ate = (rec.get("ate") or {}).get("field") or {}
                    print(f"[pvbench] {rec['dataset']:40} {mode:18} {imu or '':10} ATE field "
                          f"{(ate.get('trans_m') or {}).get('rmse', float('nan')):.3f} m")
                except Exception as e:  # keep going; the report shows the error
                    failures += 1
                    rec["error"] = f"{type(e).__name__}: {e}"
                    out.mkdir(parents=True, exist_ok=True)
                    (out / "traceback.txt").write_text(traceback.format_exc(), encoding="utf-8")
                    print(f"[pvbench] {rec['dataset']} {mode}: {rec['error']}", file=sys.stderr)
                (out / "metrics.json").write_text(json.dumps(rec, indent=1), encoding="utf-8")
    page = report.write_html(root)
    print(f"[pvbench] {page}")
    return 1 if failures else 0


def _all_detectors():
    from .tagdet import DETECTORS

    return DETECTORS


def _tags(args):
    from . import tagdet

    results = []
    for d in _datasets(args.dataset):
        if not (d / "field.json").exists():
            print(f"[tags] {d}: no field.json, skipped", file=sys.stderr)
            continue
        results.append(tagdet.compare(d, args.detectors, stride=args.stride, max_frames=args.max_frames))
    if not results:
        print("[tags] no datasets with tags", file=sys.stderr)
        return 2
    md = tagdet.table(results)
    print(md)
    if args.out:
        out = Path(args.out)
        out.mkdir(parents=True, exist_ok=True)
        (out / "tags.json").write_text(json.dumps(results, indent=1), encoding="utf-8")
        (out / "tags.md").write_text(md + "\n", encoding="utf-8")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="pvbench")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="run modes over datasets and write metrics.json per run plus index.html")
    r.add_argument("--mode", nargs="+", required=True)
    r.add_argument("--dataset", nargs="+", required=True, help="dataset dirs or globs")
    r.add_argument("--imu", nargs="*", help="re-synthesize imu0 from ground truth with these presets (frcsim); 'recorded' = the dataset's own")
    r.add_argument("--seed", type=int, default=0, help="seed of the synthesized IMU noise")
    r.add_argument("--name", help="results/<name> (default: a timestamp)")
    r.add_argument("--out", help="results directory (overrides --name)")
    r.add_argument("--modes-file", help="external modes registry (default devTools/bench/modes.yaml)")
    r.set_defaults(func=_run)
    p = sub.add_parser("report", help="rebuild index.html of a results directory")
    p.add_argument("results")
    p.set_defaults(func=lambda a: print(report.write_html(Path(a.results))) or 0)
    m = sub.add_parser("modes", help="list modes")
    m.add_argument("--modes-file")
    m.set_defaults(func=lambda a: print("\n".join([*modes.BUILTIN, *modes.load_registry(a.modes_file)])) or 0)
    t = sub.add_parser("tags", help="compare AprilTag detectors (PhotonVision, NAPA) on datasets with field.json")
    t.add_argument("dataset", nargs="+", help="dataset dirs or globs")
    t.add_argument("--detectors", nargs="+", default=None, help="default: all (see pvbench/tagdet.py)")
    t.add_argument("--stride", type=int, default=1)
    t.add_argument("--max-frames", type=int, default=None)
    t.add_argument("--out", help="write tags.json and tags.md here")
    t.set_defaults(func=lambda a: _tags(argparse.Namespace(**{**vars(a), "detectors": a.detectors or _all_detectors()})))
    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
