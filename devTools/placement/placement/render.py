"""Renders what is missing, one drive after the other: python -m placement.render

Stop it at any time; it goes on where it stopped. Every finished drive has all the setups.
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / "sim")]

from . import drives, setups  # noqa: E402

MIN_FREE_GB = 60


def finish(complete, out, t0):
    from frcsim import videostore

    n = complete()["frames"]
    videostore.pack(out, drives.FPS)
    (out / "rendered.json").write_text(json.dumps({"frames": n, "seconds": round(time.time() - t0)}))
    print(f"{time.strftime('%H:%M')} {out.parent.name}/{out.name}: {n} frames, {time.time() - t0:.0f} s", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(drives.OUT))
    ap.add_argument("--drives", nargs="+", default=drives.DRIVES)
    ap.add_argument("--only", nargs="+", help="renders")
    ap.add_argument("--frames", type=int, default=drives.FRAMES)
    a = ap.parse_args()
    from frcsim import pipeline

    renders, _ = setups.plan()
    failed = 0
    # The next one renders while the images of the last get their sensor noise
    with ThreadPoolExecutor(1) as ex:
        last = None
        for d in a.drives:
            for name, r in renders.items():
                out = Path(a.out) / d.replace("/", "_") / name
                if (a.only and name not in a.only) or (out / "rendered.json").exists():
                    continue
                if shutil.disk_usage(a.out if Path(a.out).exists() else Path(a.out).anchor).free / 1e9 < MIN_FREE_GB:
                    print("stopped: the disk is nearly full")
                    return 3
                t0 = time.time()
                try:
                    done = pipeline.generate(drives.scenario(d, r, a.frames), out, defer_post=True, log=lambda *_: None)
                except RuntimeError as e:
                    failed += 1
                    print(f"{d} {name} FAILED: {str(e)[-1500:]}", flush=True)
                    continue
                if last:
                    last.result()
                last = ex.submit(finish, done, out, t0)
        if last:
            last.result()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
