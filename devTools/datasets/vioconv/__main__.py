"""Dataset tooling (plan Phase 4).

    python -m vioconv list
    python -m vioconv fetch euroc_vicon_room1           # download + unpack into data/<source>/raw
    python -m vioconv euroc SEQ_DIR_OR_NAME [--out DIR] # convert one sequence (or 'all')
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
    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
