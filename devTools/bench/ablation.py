"""Ablation study: run vioReplay with sets of options over the datasets and tabulate accuracy.

    python devTools/bench/ablation.py --root F:/vio-data --replay <vioReplay> --out <folder>
        [--arms baseline autocal ...] [--modes vo vio] [--split dev|held|all] [--jobs 8]

Arms are relative to vioReplay --baseline (every option off), not to its defaults, which are the
"balanced" arm. Each run uses one OpenCV thread. Finished runs are kept, so an interrupted study
resumes; delete --out after rebuilding vioReplay. Runs share the machine: take timings from
ablation_cost.py, not from here.

Options were chosen on the DEV sequences only. Judge them on the held-out ones.
"""

from __future__ import annotations

import argparse
import json
import re
import statistics
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

DEV = {
    "euroc/MH_02_easy",
    "euroc/V1_03_difficult",
    "euroc/V2_01_easy",
    "tumvi/room1",
    "penncosyvio/as",
}


def vo(**fields) -> list[str]:
    return [a for k, v in fields.items() for a in ("--vo", f"{k}={v}")]


CAL = vo(stereo_autocal=1)
GRID = vo(grid_detection=1)
FLOW = vo(predict_flow=1)
ROBUST = vo(robust_pose=1)
MAP = vo(local_map=1)
REUSE = ["--map-reuse"]
SHARE = vo(share_pyramids=1)
CLAHE = vo(clahe=1)

ARMS: dict[str, list[str]] = {
    "baseline": [],
    # One at a time, on top of the stereo calibration fix
    "autocal": CAL,
    "row3px": vo(max_row_diff=3),
    "cal+grid": CAL + GRID,
    "cal+clahe": CAL + CLAHE,
    "cal+flow": CAL + FLOW,
    "cal+robust": CAL + ROBUST,
    "cal+localmap": CAL + MAP,
    "cal+reuse": CAL + REUSE,
    "cal+ba": CAL + ["--ba"],
}

# The stacks ABLATION.md compares. "balanced" is vio-core's default; each -name leaves one part out.
_BASE = {
    "stereo_autocal": 1,
    "share_pyramids": 1,
    "refresh_depthless": 1,
    "grid_detection": 1,
    "stereo_rescue": 1,
}
_PATCH = {**_BASE, "patch_flow": 1, "patch_round_trip_px": 0.5}
_HALF = {"features_min": 150, "features_max": 300}
_KLT = {**_BASE, "klt_window": 15, "clahe": 1}
_BALANCED = {**_PATCH, **_HALF, "local_map": 1}


def _without(fields: dict, name: str) -> dict:
    return {k: v for k, v in fields.items() if k != name}


ARMS |= {
    "balanced": vo(**_BALANCED) + REUSE,
    "small": vo(
        **{**_BALANCED, "features_min": 120, "features_max": 150, "grid_cell": 50}
    )
    + REUSE,
    "patch-full": vo(**_PATCH, local_map=1) + REUSE,
    "klt-half": vo(**_KLT, **_HALF) + REUSE,
    "klt-full": vo(**_KLT, local_map=1) + REUSE,
    "balanced-reuse": vo(**_BALANCED),
    "balanced-localmap": vo(**_without(_BALANCED, "local_map")) + REUSE,
    "balanced-grid": vo(**_without(_BALANCED, "grid_detection")) + REUSE,
    "balanced-cal": vo(**_without(_BALANCED, "stereo_autocal")) + REUSE,
    "balanced-rescue": vo(**_without(_BALANCED, "stereo_rescue")) + REUSE,
    "balanced+clahe": vo(**_BALANCED, clahe=1) + REUSE,
    "balanced-nogt": vo(**_BALANCED) + REUSE + ["--no-gt-start"],
}

PATTERNS = {
    "ate": r"ATE  rmse ([\d.]+)",
    "ate_unaligned": r"unaligned rmse ([\d.]+)",
    "drift": r"drift ([\d.]+) %",
    "rpe_deg": r"m rmse, ([\d.]+) deg",
    "frames": r"frames (\d+)",
    "failures": r"PnP failures (\d+)",
    "ms": r"([\d.]+) ms/frame\n",
    "p95": r"p95 ([\d.]+)",
    "max_ms": r"max ([\d.]+) ms;",
    "map_ms": r"map ([\d.]+), p95",
    "features": r"ms; (\d+) features",
    "with_depth": r"(\d+) with depth",
    "pitch": r"pitch (-?[\d.]+)",
}


def with_extras(names: list[str], extras: list[str]) -> dict[str, list[str]]:
    """The named arms, plus arms given as NAME:KEY=V,--flag."""
    arms = {k: ARMS[k] for k in names}
    for e in extras:
        name, _, fields = e.partition(":")
        args = []
        for f in filter(None, fields.split(",")):
            args += [f] if f.startswith("--") else ["--vo", f]
        arms[name] = args
    return arms


def parse(text: str) -> dict:
    out = {}
    for key, pattern in PATTERNS.items():
        m = re.search(pattern, text)
        if m:
            out[key] = float(m.group(1))
    return out


def sequences(root: Path, split: str) -> list[str]:
    found = []
    for source in ("euroc", "tumvi", "penncosyvio"):
        found += [
            f"{source}/{d.parent.name}" for d in sorted((root / source).glob("*/mav0"))
        ]
    if split == "dev":
        return [s for s in found if s in DEV]
    if split == "held":
        return [s for s in found if s not in DEV]
    return found


def run(replay: str, root: Path, out: Path, seq: str, mode: str, arm: str, args):
    path = out / f"{seq.replace('/', '_')}.{mode}.{arm}.txt"
    if not path.exists():
        cmd = [replay, str(root / seq), "--mode", mode, "--threads", "1"]
        # As ABLATION.md was measured; an arm's own --no-gt-start comes later and wins
        cmd += ["--gt-start"]
        cmd += ["--baseline", *args]
        if mode == "vio":
            cmd += ["--imu-noise-scale", "10"]
        p = subprocess.run(
            cmd, capture_output=True, text=True, shell=replay.endswith(".bat")
        )
        if p.returncode != 0:
            print(f"{path.stem}: exit {p.returncode}: {p.stderr[-200:]}", flush=True)
            return seq, mode, arm, {}
        path.write_text(p.stdout, encoding="utf-8")
    return seq, mode, arm, parse(path.read_text(encoding="utf-8"))


def group(seq: str) -> str:
    source, name = seq.split("/")
    return {"MH": "MH", "V1": "V1", "V2": "V2"}.get(name[:2], source)


def table(results: dict, seqs: list[str], arms: list[str], mode: str) -> str:
    """Mean ATE per dataset group; then the geometric mean of ATE relative to the first arm, which
    no single diverging sequence can dominate, and the number of sequences better or worse by 5 %.
    """
    groups = list(dict.fromkeys(group(s) for s in seqs))
    head = ["arm", *groups, "ratio", "better/worse", "worst", "PnP fail %"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for arm in arms:
        r = {s: results.get((s, mode, arm), {}) for s in seqs}
        if not all("ate" in x for x in r.values()):
            lines.append(f"| {arm} | incomplete |")
            continue
        base = {s: results.get((s, mode, arms[0]), {}).get("ate") for s in seqs}
        cells = [
            f"{statistics.mean(r[s]['ate'] for s in seqs if group(s) == g):.3f}"
            for g in groups
        ]
        if all(base.values()):
            ratios = [r[s]["ate"] / base[s] for s in seqs]
            cells += [
                f"{statistics.geometric_mean(ratios):.2f}",
                f"{sum(x < 0.95 for x in ratios)}/{sum(x > 1.05 for x in ratios)}",
            ]
        else:
            cells += ["-", "-"]
        cells.append(f"{max(x['ate'] for x in r.values()):.2f}")
        fail = sum(x["failures"] for x in r.values()) / sum(
            x["frames"] for x in r.values()
        )
        cells.append(f"{100 * fail:.1f}")
        lines.append(f"| {arm} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--root", required=True)
    ap.add_argument("--replay", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--arms", nargs="*", default=list(ARMS))
    ap.add_argument("--modes", nargs="*", default=["vio"])
    ap.add_argument("--split", choices=["dev", "held", "all"], default="dev")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument(
        "--extra", nargs="*", default=[], metavar="NAME:KEY=V,KEY=V", help="more arms"
    )
    a = ap.parse_args(argv)
    arms = with_extras(a.arms, a.extra)
    root, out = Path(a.root), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    seqs = sequences(root, a.split)
    jobs = [(s, m, k, v) for k, v in arms.items() for m in a.modes for s in seqs]
    with ThreadPoolExecutor(a.jobs) as pool:
        done = pool.map(lambda j: run(a.replay, root, out, *j), jobs)
        results = {(s, m, k): r for s, m, k, r in done}
    for m in a.modes:
        text = f"## {m}, {a.split} ({len(seqs)} sequences)\n\n"
        text += table(results, seqs, list(arms), m) + "\n"
        print(text, flush=True)
    (out / f"results-{a.split}.json").write_text(
        json.dumps({"|".join(k): v for k, v in results.items()}, indent=1),
        encoding="utf-8",
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
