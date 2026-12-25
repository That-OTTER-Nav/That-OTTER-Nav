"""Dataset tooling (plan Phase 4).

    python -m vioconv list
    python -m vioconv fetch euroc_vicon_room1           # download + unpack into data/<source>/raw
    python -m vioconv euroc SEQ_DIR_OR_NAME [--out DIR] # convert one sequence (or 'all')
    python -m vioconv frclogs                           # FRC log collections and what is on disk
    python -m vioconv imu NAME|all [--max-logs N]       # characterize the IMU from a collection's logs
    python -m vioconv gyroyaw [--jobs N]                # gyro yaw error in matches, against AprilTags
    python -m vioconv wheelslip [--jobs N]              # wheel odometry drift in matches, against AprilTags
    python -m vioconv tracepool --out DIR [--lengths S ...]  # real trace pool for sim variations

FRC log collections live under $FRC_LOG_ROOT (default D:/frc-log-collection); results go to
<root>/results/imu_<name>.json.
"""

from __future__ import annotations

import argparse
import sys
import urllib.request
from pathlib import Path

from . import euroc
from .registry import SOURCES

DATA = Path(__file__).resolve().parents[1] / "data"


def _list(args):
    for s in SOURCES.values():
        print(f"{s.name}: {s.size_bytes / 2**30:.1f} GB, sequences {', '.join(s.sequences)}; gt {s.gt}; license: {s.license}")
    return 0


def _fetch(args):
    s = SOURCES[args.source]
    d = DATA / "euroc" / s.name
    bundle = d / "bundle.zip"
    if not bundle.exists():
        d.mkdir(parents=True, exist_ok=True)
        print(f"downloading {s.url} ({s.size_bytes / 2**30:.1f} GB) -> {bundle}")
        urllib.request.urlretrieve(s.url, bundle)
    seqs = euroc.unpack(bundle, d / "raw")
    print("sequences:", ", ".join(p.name for p in seqs))
    if not args.keep_zip:
        bundle.unlink()
    return 0


def _euroc(args):
    raw = DATA / "euroc"
    seqs = euroc.find_sequences(raw)
    if args.seq == "all":
        chosen = seqs
    elif Path(args.seq).exists():
        chosen = [Path(args.seq)]
    else:
        chosen = [p for p in seqs if p.name == args.seq]
        if not chosen:
            print(f"no sequence {args.seq!r} under {raw}; have {[p.name for p in seqs]}", file=sys.stderr)
            return 1
    out = Path(args.out) if args.out else DATA / "converted"
    for p in chosen:
        euroc.convert(p, out / f"euroc_{p.name}")
    return 0


def _frclogs(args):
    from .frclogs import COLLECTIONS, root

    print(f"root: {root()}")
    for c in COLLECTIONS.values():
        n = len(c.logs()) if c.path.exists() else 0
        print(f"{c.name:15s} {c.season} {c.license:12s} {c.use:7s} imu {c.imu:10s} {n:4d} logs  {c.repo}")
    return 0


def _imu(args):
    from .frclogs import COLLECTIONS, root
    from .imuchar import characterize, dumps

    names = list(COLLECTIONS) if args.name == "all" else [args.name]
    out = root() / "results"
    out.mkdir(parents=True, exist_ok=True)
    for n in names:
        if not COLLECTIONS[n].path.exists():
            print(f"{n}: not downloaded ({COLLECTIONS[n].path})")
            continue
        print(f"{n}:")
        s = characterize(n, max_logs=args.max_logs)
        (out / f"imu_{n}.json").write_text(dumps(s))
        f = s.get("allan_yaw_fit", {})
        print(f"  {s['still_stretches']} still stretches ({s['still_s']:.0f} s); drift rms {s.get('drift_dps_rms', float('nan')):.4f} deg/s; "
              f"ARW {f.get('arw_rad_s_rthz', float('nan')):.2e} rad/s/rtHz; update {s.get('yaw_update_hz')} Hz")
    return 0


def _wheelslip(args):
    import json

    from . import frclogs, wheelslip

    ms = wheelslip.run(args.jobs)
    s = {k: {"matches": sum(m["team"] == k for m in ms),
             "windows_s": wheelslip.summarize([m["drift"] for m in ms if m["team"] == k])} for k in wheelslip.SOURCES}
    out = frclogs.root() / "results" / "wheel_slip.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(s, indent=1), encoding="utf-8")
    print(json.dumps(s, indent=1))
    return 0


def _gyroyaw(args):
    import json

    from . import gyroyaw
    from .frclogs import root

    ms = gyroyaw.run(args.jobs)
    s = gyroyaw.summarize(ms)
    out = root() / "results"
    out.mkdir(parents=True, exist_ok=True)
    (out / "gyro_yaw.json").write_text(json.dumps({"summary": s, "matches": ms}, indent=1))
    print(json.dumps(s, indent=1))
    return 0


def _tracepool(args):
    from .tracepool import build, build_2026

    if args.season == 2026:
        build_2026(Path(args.out), workers=args.jobs)
    else:
        build(Path(args.out), lengths=tuple(args.lengths), workers=args.jobs)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="vioconv", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list").set_defaults(func=_list)
    f = sub.add_parser("fetch")
    f.add_argument("source", choices=sorted(SOURCES))
    f.add_argument("--keep-zip", action="store_true")
    f.set_defaults(func=_fetch)
    e = sub.add_parser("euroc")
    e.add_argument("seq")
    e.add_argument("--out")
    e.set_defaults(func=_euroc)
    sub.add_parser("frclogs").set_defaults(func=_frclogs)
    m = sub.add_parser("imu")
    m.add_argument("name")
    m.add_argument("--max-logs", type=int)
    m.set_defaults(func=_imu)
    y = sub.add_parser("wheelslip")
    y.add_argument("--jobs", type=int, default=5)
    y.set_defaults(func=_wheelslip)
    y = sub.add_parser("gyroyaw")
    y.add_argument("--jobs", type=int, default=5)
    y.set_defaults(func=_gyroyaw)
    tp = sub.add_parser("tracepool")
    tp.add_argument("--out", required=True)
    tp.add_argument("--lengths", type=float, nargs="+", default=[16.0, 31.0])
    tp.add_argument("--season", type=int, default=2024, help="2026: match play over the bumps (index_2026.json)")
    tp.add_argument("--jobs", type=int, default=6)
    tp.set_defaults(func=_tracepool)
    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
