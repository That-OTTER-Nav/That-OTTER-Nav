"""vio-core's VIO on real flights with the published calibration and with lenses learned on another
flight: python -m selfcal.euroc_vio results/euroc.jsonl DATASET..."""

import json
import re
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from . import recording
from .downstream import as_calibration

EXE = Path(__file__).parents[3] / "vio-core/build/install/vioReplay/windowsx86-64/lib/vioReplay.exe"
PRESETS = Path(__file__).parents[3] / "vio-core/imu-presets.json"


def with_lenses(src, dst, lenses, R_rl, R_il=None):
    """A dataset that shares SRC's images and motion but not its camera calibration."""
    import _winapi

    ds = recording.Dataset(src)
    shutil.copytree(src, dst, ignore=lambda d, names: [n for n in names if n == "data" or n.endswith((".mp4", ".mkv"))])
    for c, (m, T) in enumerate(as_calibration(ds, lenses, R_rl, R_il)):
        (dst / f"mav0/cam{c}/sensor.yaml").write_text(m.sensor_yaml(T, ds.cams[c]["rate_hz"], "learned lens"))
        _winapi.CreateJunction(str((src / f"mav0/cam{c}/data").resolve()), str(dst / f"mav0/cam{c}/data"))


def remove(dst):
    for c in (0, 1):  # the junctions first, so the images behind them stay
        j = dst / f"mav0/cam{c}/data"
        if j.is_junction():
            j.rmdir()
    shutil.rmtree(dst)


def main():
    learned = [json.loads(x) for x in open(sys.argv[1])]
    todo, made = [], []
    root = Path("results/euroc_vio").resolve()
    for d in map(Path, sys.argv[2:]):
        todo.append((d.name, "published", d))
        for r in learned:
            own = Path(r["dataset"]).name
            if own == d.name:
                continue
            dst = root / f"{d.name}__{own}"
            if dst.exists():
                remove(dst)
            with_lenses(d, dst, np.array([r["cam0"]["lens"], r["cam1"]["lens"]]), r["ext"]["R"], r.get("mount"))
            made.append(dst)
            todo.append((d.name, f"learned on {own}", dst))

    def go(x):
        out = []
        for mode in ("vo", "vio"):
            p = subprocess.run([str(EXE), str(x[2]), "--mode", mode, "--threads", "2", "--no-gt-start", "--presets", str(PRESETS)],
                               capture_output=True, text=True)
            m = re.search(r"ATE[^\n]*", p.stdout + p.stderr)
            out.append(f"{mode}: {m.group(0) if m else (p.stdout + p.stderr)[-300:]}")
        return x[0], x[1], out

    try:
        with ThreadPoolExecutor(3) as ex:
            for name, what, out in ex.map(go, todo):
                print(f"{name:26s} {what:32s} " + " | ".join(out), flush=True)
    finally:
        for d in made:
            remove(d)


if __name__ == "__main__":
    main()
