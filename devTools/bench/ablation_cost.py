"""Cost of each ablation arm: milliseconds per frame on pinned cores, with nothing else running.

    python devTools/bench/ablation_cost.py --root F:/vio-data --replay <vioReplay.exe> --out cost.json
        [--arms NAME ...] [--extra NAME:KEY=V,...] [--frames 600] [--repeats 3] [--cores 1]
        [--no-avx]

--replay must be the executable, not the launcher script, so that it can be pinned. Arms take turns
in each repeat, and the fastest repeat counts: anything slower was disturbed. --no-avx limits
OpenCV to 128-bit SIMD, the width ARM's NEON has, for scaling to ARM boards.
"""

from __future__ import annotations

import argparse
import json
import os
import statistics
import subprocess
from pathlib import Path

from ablation import parse, with_extras

SEQUENCES = ("euroc/MH_02_easy", "euroc/V1_02_medium", "tumvi/room1")
AVX = (
    "AVX,F16C,AVX2,FMA3,FP16,AVX512_SKX,AVX512_COMMON,AVX512_CNL,AVX512_CLX,AVX512_ICL"
)


def pinned(cmd: list[str], cores: list[int], env: dict) -> str:
    p = subprocess.Popen(
        cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, env=env
    )
    if os.name == "nt":
        import ctypes

        k = ctypes.windll.kernel32
        k.SetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
        if not k.SetProcessAffinityMask(int(p._handle), sum(1 << c for c in cores)):
            raise OSError("cannot pin the process")
    else:
        os.sched_setaffinity(p.pid, set(cores))
    out, _ = p.communicate()
    if p.returncode != 0:
        raise RuntimeError(f"{cmd} failed")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--root", required=True)
    ap.add_argument("--replay", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--arms", nargs="*", default=["baseline"])
    ap.add_argument("--extra", nargs="*", default=[])
    ap.add_argument("--frames", type=int, default=600)
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--cores", type=int, default=1, help="cores and OpenCV threads")
    ap.add_argument("--first-cpu", type=int, default=4)
    ap.add_argument(
        "--cpu-step", type=int, default=2, help="2 skips hyperthread siblings"
    )
    ap.add_argument("--no-avx", action="store_true")
    a = ap.parse_args(argv)
    arms = with_extras(a.arms, a.extra)
    env = dict(os.environ)
    if a.no_avx:
        env["OPENCV_CPU_DISABLE"] = AVX
    cpus = [a.first_cpu + a.cpu_step * i for i in range(a.cores)]
    runs: dict = {k: {s: [] for s in SEQUENCES} for k in arms}
    for _ in range(a.repeats):
        for s in SEQUENCES:
            for k, args in arms.items():
                cmd = [a.replay, str(Path(a.root) / s), "--mode", "vio", "--gt-start"]
                cmd += ["--imu-noise-scale", "10", "--threads", str(a.cores)]
                cmd += ["--max-frames", str(a.frames), "--baseline", *args]
                runs[k][s].append(parse(pinned(cmd, cpus, env)))
    out = {}
    print("| arm | ms/frame | " + " | ".join(SEQUENCES) + " | p95 |")
    print("|" + "---|" * (3 + len(SEQUENCES)))
    for k in arms:
        best = {s: min(runs[k][s], key=lambda r: r["ms"]) for s in SEQUENCES}
        ms = statistics.mean(r["ms"] for r in best.values())
        p95 = statistics.mean(r["p95"] for r in best.values())
        out[k] = {"ms": ms, "p95": p95, "best": best}
        cells = " | ".join(f"{best[s]['ms']:.1f}" for s in SEQUENCES)
        print(f"| {k} | {ms:.1f} | {cells} | {p95:.1f} |", flush=True)
    Path(a.out).write_text(json.dumps(out, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
