"""Run vioReplay over every downloaded EuRoC, TUM-VI, PennCOSYVIO and KITTI sequence and tabulate
the results.

    python devTools/datasets/run_sweep.py --root F:/vio-data --replay <vioReplay.bat or vioReplay>
                                          [--jobs 6] [--out F:/vio-data/results/sweep]

Runs per EuRoC-layout sequence (EuRoC, and TUM-VI and PennCOSYVIO as converted by vioconv into
<root>/tumvi/<seq> and <root>/penncosyvio/<seq>): mode a (VO), mode b (VIO, IMU noise x10), and
both again with bundle adjustment. Per KITTI sequence with ground truth (00-10): PnP only and with bundle adjustment.
Writes each run's trajectory and output, then results.json and results.md, to --out. Runs in
parallel, so the ms/frame figures include contention: use them to compare runs within a sweep,
not as timings.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

EUROC_RUNS = {
    "vo": ["--mode", "vo", "--gt-start"],
    "vio": ["--mode", "vio", "--gt-start", "--imu-noise-scale", "10"],
    "vo_ba": ["--mode", "vo", "--gt-start", "--ba"],
    "vio_ba": ["--mode", "vio", "--gt-start", "--imu-noise-scale", "10", "--ba"],
}
# EuRoC-layout datasets: folder under --root, result-key prefix, table heading
ASL_SOURCES = (
    ("euroc", "", "EuRoC"),
    ("tumvi", "tumvi_", "TUM-VI"),
    ("penncosyvio", "penn_", "PennCOSYVIO"),
)
KITTI_RUNS = {"pnp": ["--mode", "vo"], "ba": ["--mode", "vo", "--ba"]}

PATTERNS = {
    "frames": r"frames (\d+)",
    "pnp_failures": r"PnP failures (\d+)",
    "rejected": r"rejected updates (\d+)",
    "ms_frame": r"([\d.]+) ms/frame\n",
    "ba_restarts": r"(\d+) window restarts",
    "ate": r"ATE  rmse ([\d.]+) m",
    "rpe_m": r"RPE  1 s: ([\d.]+) m",
    "rpe_deg": r"m rmse, ([\d.]+) deg",
    "drift": r"drift ([\d.]+) %",
    "kitti_t": r"KITTI drift \(100-800 m\): ([\d.]+) %",
    "kitti_r": r"%, ([\d.]+) deg/100 m",
}


def parse(text: str) -> dict:
    out = {}
    for key, pattern in PATTERNS.items():
        m = re.search(pattern, text)
        if m:
            out[key] = float(m.group(1))
    return out


def run(replay: str, dataset: Path, args: list[str], out_dir: Path, name: str) -> dict:
    log = out_dir / f"{name}.txt"
    cmd = [replay, str(dataset), *args, "--out", str(out_dir / f"{name}.tum")]
    t0 = time.time()
    p = subprocess.run(
        cmd, capture_output=True, text=True, shell=replay.endswith(".bat")
    )
    log.write_text(p.stdout + "\n--- stderr\n" + p.stderr[-4000:], encoding="utf-8")
    result = {
        "name": name,
        "exit": p.returncode,
        "wall_s": round(time.time() - t0, 1),
        **parse(p.stdout),
    }
    if p.returncode != 0:
        result["error"] = (p.stderr.strip().splitlines() or ["?"])[-1]
    print(
        f"{name}: exit {p.returncode}, ATE {result.get('ate', '-')}, {result['wall_s']} s",
        flush=True,
    )
    return result


def fmt(v, digits):
    return "–" if v is None else f"{v:.{digits}f}"


def _asl_key(prefix: str, seq: str) -> bool:
    if prefix:
        return seq.startswith(prefix)
    return seq.startswith(("MH", "V1", "V2"))


def tables(results: dict) -> str:
    lines = []
    head = (
        "| Sequence | " + " | ".join(f"{r} ATE | {r} drift" for r in EUROC_RUNS) + " |"
    )
    for _, prefix, title in ASL_SOURCES:
        seqs = sorted(k for k in results if _asl_key(prefix, k))
        if not seqs:
            continue
        lines += [
            f"## {title}",
            "",
            "ATE RMSE in m (SE(3)-aligned); RPE drift over 1 s windows in %.",
            "",
            head,
            "|" + "---|" * (1 + 2 * len(EUROC_RUNS)),
        ]
        for seq in seqs:
            cells = []
            for r in EUROC_RUNS:
                x = results[seq].get(r, {})
                cells += [
                    fmt(x.get("ate"), 3) if x.get("exit") == 0 else "fail",
                    fmt(x.get("drift"), 2),
                ]
            lines.append(f"| {seq.removeprefix(prefix)} | " + " | ".join(cells) + " |")
        lines.append("")
    lines += [
        "## KITTI",
        "",
        "KITTI drift (100-800 m segments): translation % / deg per 100 m; ATE in m.",
        "",
    ]
    lines += [
        "| Sequence | PnP drift | PnP rot | PnP ATE | BA drift | BA rot | BA ATE |",
        "|---|---|---|---|---|---|---|",
    ]
    for seq in sorted(k for k in results if k.startswith("kitti")):
        cells = []
        for r in KITTI_RUNS:
            x = results[seq].get(r, {})
            ok = x.get("exit") == 0
            cells += [
                fmt(x.get("kitti_t"), 2) if ok else "fail",
                fmt(x.get("kitti_r"), 2),
                fmt(x.get("ate"), 1),
            ]
        lines.append(f"| {seq[6:]} | " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument(
        "--root",
        default=os.environ.get("VIO_DATA"),
        help="data folder (default: $VIO_DATA)",
    )
    ap.add_argument("--replay", required=True, help="the vioReplay launcher")
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--out", help="output folder (default: <root>/results/sweep)")
    ap.add_argument("--only", nargs="*", help="sequence names to run (default: all)")
    args = ap.parse_args(argv)
    if not args.root:
        ap.error("give --root or set VIO_DATA")
    root = Path(args.root)
    out = Path(args.out) if args.out else root / "results" / "sweep"
    out.mkdir(parents=True, exist_ok=True)

    jobs = []  # (key, run name, dataset, args)
    for folder, prefix, _ in ASL_SOURCES:
        for d in sorted((root / folder).glob("*/mav0")):
            seq = prefix + d.parent.name
            jobs += [(seq, r, d.parent, a) for r, a in EUROC_RUNS.items()]
    for d in sorted((root / "kitti" / "dataset" / "sequences").glob("*")):
        if (root / "kitti" / "dataset" / "poses" / f"{d.name}.txt").exists():
            jobs += [(f"kitti_{d.name}", r, d, a) for r, a in KITTI_RUNS.items()]
    if args.only:
        jobs = [
            j
            for j in jobs
            if j[0] in args.only
            or any(
                j[0].removeprefix(p) in args.only for p in ("kitti_", "tumvi_", "penn_")
            )
        ]
    # Longest first, so the pool finishes together
    jobs.sort(key=lambda j: ("ba" not in j[1], j[0]))
    print(f"{len(jobs)} runs, {args.jobs} at a time -> {out}", flush=True)

    results: dict = {}
    with ThreadPoolExecutor(args.jobs) as pool:
        futures = {
            pool.submit(run, args.replay, d, a, out, f"{k}_{r}"): (k, r)
            for k, r, d, a in jobs
        }
        for f, (k, r) in futures.items():
            results.setdefault(k, {})[r] = f.result()
    (out / "results.json").write_text(json.dumps(results, indent=1), encoding="utf-8")
    (out / "results.md").write_text(tables(results), encoding="utf-8")
    print(tables(results))
    return 0


if __name__ == "__main__":
    sys.exit(main())
