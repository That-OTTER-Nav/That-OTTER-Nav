"""frcsim command line.

    python -m frcsim generate scenarios/spike_2024.yaml [--seed N] [--out DIR] [--backend blender|opencv|none]
    python -m frcsim validate DATASET [--stride N]
    python -m frcsim library [--out DIR] [--backend ...] [--only NAME ...]
    python -m frcsim augment {imu,photometric,tags} SRC DST [options]
    python -m frcsim info
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parent.parent
DEFAULT_DATA = SIM_DIR.parent / "datasets" / "data" / "sim"
SCENARIO_DIR = SIM_DIR / "scenarios"


def _gen(args):
    from . import pipeline, scenario, validate

    cfg = scenario.load(args.scenario, seed=args.seed)
    out = Path(args.out) if args.out else DEFAULT_DATA / f"{cfg['name']}_s{cfg['seed']}"
    ov = {}
    if args.frames:
        ov = {"render": {"max_frames": args.frames}}
    if args.samples:
        ov = {**ov, "render": {**ov.get("render", {}), "samples": args.samples}}
    pipeline.generate(args.scenario, out, seed=args.seed, backend=args.backend, overrides=ov, keep_raw=args.keep_raw)
    if args.validate and (out / "field.json").exists() and args.backend != "none":
        rep = validate.validate(out, stride=args.validate_stride)
        (out / "sim" / "validation.json").write_text(json.dumps(rep, indent=2), encoding="utf-8")
        if not validate.passes(rep):
            print("[validate] FAILED", file=sys.stderr)
            return 1
        print("[validate] passed")
    return 0


def _validate(args):
    from . import validate

    rep = validate.validate(args.dataset, stride=args.stride, max_frames=args.max_frames, as_recorded=args.as_recorded)
    if args.json:
        Path(args.json).write_text(json.dumps(rep, indent=2), encoding="utf-8")
    ok = validate.passes(rep, args.mean_px, args.p95_px)
    print("[validate] " + ("passed" if ok else "FAILED"))
    return 0 if ok else 1


def _library(args):
    from . import pipeline, scenario

    files = sorted(Path(args.scenarios).glob("*.yaml"))
    if args.only:
        files = [f for f in files if f.stem in args.only]
    if args.variations:
        return _library_variations(args, files)
    failures = 0
    for f in files:
        cfg = scenario.load(f)
        if cfg.get("library") is False:
            continue
        seeds = args.seeds or [cfg["seed"]]
        for s in seeds:
            out = Path(args.out) / f"{cfg['name']}_s{s}"
            try:
                pipeline.generate(f, out, seed=s, backend=args.backend)
            except Exception as e:  # keep going; report at the end
                failures += 1
                print(f"[library] {f.name} seed {s} failed: {e}", file=sys.stderr)
    return 1 if failures else 0


def _library_variations(args, files):
    """Pre-render variations k = 0..N-1 of every scenario (frcsim/variations.py). Resumable: a
    dataset whose sim/variation.json exists is complete and is skipped.

    Pipelined: once a dataset's renderer is done, its CPU side (sensor model, video packing,
    metadata) runs on one background worker while the next dataset renders on the GPU. At most one
    dataset is being finished at a time, so at most two datasets' raw renders are on disk."""
    import shutil
    import threading
    import time
    from concurrent.futures import ThreadPoolExecutor

    from . import pipeline, scenario, variations, videostore

    if not args.pool:
        print("[library] --variations needs --pool (the trace pool index.json from `vioconv tracepool`)", file=sys.stderr)
        return 2
    pool = variations.TracePool(args.pool)
    root = Path(args.out)
    root.mkdir(parents=True, exist_ok=True)
    log = root / "library_log.jsonl"
    log_lock = threading.Lock()
    failures = []

    def record(rec):
        with log_lock, open(log, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(rec) + "\n")
        if not rec["ok"]:
            failures.append(rec)
            print(f"[library] {rec['scenario']} v{rec['k']:02d} failed: {rec['error']}", file=sys.stderr)

    def finish(name, k, f, out, seed, over, info, backend, complete, t):
        try:
            summary = complete()
            info["backend"] = backend
            info["seed"] = seed
            if args.video and backend != "none":
                info["video"] = videostore.pack(out, float(scenario.load(f, seed=seed, overrides=over)
                                                           ["robot"]["cameras"]["fps"]))
            meta = json.loads((out / "photonvision.json").read_text(encoding="utf-8"))
            meta["variation"] = info
            (out / "photonvision.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
            (out / "sim" / "variation.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
            record({"scenario": name, "k": k, "ok": True, "frames": summary["frames"],
                    "seconds": round(time.time() - t, 1)})
        except Exception as e:  # keep going; report at the end
            record({"scenario": name, "k": k, "ok": False, "error": str(e)[:500],
                    "seconds": round(time.time() - t, 1)})

    finisher = ThreadPoolExecutor(max_workers=1)
    pending = None
    stopped = 0
    try:
        for k in range(args.first, args.first + args.variations):  # variation-major: a partial run covers every scenario
            for f in files:
                cfg = scenario.load(f)
                if cfg.get("library") is False:
                    continue
                out = root / cfg["name"] / f"v{k:02d}"
                if (out / "sim" / "variation.json").exists():
                    continue
                free_gb = shutil.disk_usage(root).free / 1e9
                if free_gb < args.min_free_gb:  # raw renders and PNGs land before packing; stop before the disk fills
                    print(f"[library] stopping: {free_gb:.0f} GB free on {root.anchor or root} (< --min-free-gb "
                          f"{args.min_free_gb:g}); free space and rerun to resume at {cfg['name']} v{k:02d}",
                          file=sys.stderr)
                    stopped = 3
                    break
                backend = args.backend or ("blender" if cfg["robot"]["cameras"]["shutter"]["type"] == "rolling"
                                           else cfg["render"]["backend"])
                t = time.time()
                try:
                    seed, over, info = variations.variation(f, k, pool)
                    complete = pipeline.generate(f, out, seed=seed, backend=backend, overrides=over, defer_post=True)
                except Exception as e:
                    record({"scenario": cfg["name"], "k": k, "ok": False, "error": str(e)[:500],
                            "seconds": round(time.time() - t, 1)})
                    continue
                if pending is not None:
                    pending.result()  # one dataset finishing at a time
                pending = finisher.submit(finish, cfg["name"], k, f, out, seed, over, info, backend, complete, t)
            if stopped:
                break
    finally:
        if pending is not None:
            pending.result()
        finisher.shutdown(wait=True)
    return stopped or (1 if failures else 0)


def _unpack(args):
    from . import videostore

    print(f"[unpack] {videostore.unpack(Path(args.dataset))} frames")
    return 0


def _augment(args):
    from . import augment

    if args.kind == "imu":
        augment.augment_imu(args.src, args.dst, vibration=args.vibration, scale=args.scale, seed=args.seed,
                            shock_rate_hz=args.shock_rate)
    elif args.kind == "photometric":
        augment.augment_photometric(args.src, args.dst, seed=args.seed, gain=args.gain, gamma=args.gamma,
                                    noise_e=args.noise_e, flicker_depth=args.flicker_depth,
                                    obstruction=args.obstruction)
    elif args.kind == "tags":
        layout = args.layout
        if not layout or layout == "auto":
            from . import realtags

            lay = realtags.place_tags(args.src, n_tags=args.n_tags, tag_size=args.tag_size, family=args.family, seed=args.seed)
            Path(args.dst).parent.mkdir(parents=True, exist_ok=True)
            layout = realtags.write_layout(lay, Path(str(args.dst).rstrip("/\\") + ".layout.json"))
            print(f"[augment] tag layout on real surfaces: {layout}")
        augment.insert_tags(args.src, args.dst, layout, family=args.family, tag_size=args.tag_size,
                            blur_sigma=args.blur_sigma, occlusion=args.occlusion,
                            exposure_s=None if args.exposure_ms is None else args.exposure_ms * 1e-3,
                            sensor=args.sensor)
    return 0


def _info(args):
    from . import fields, imu
    from .render.blender_backend import blender_version, find_blender

    print("fields:", ", ".join(f"{y}{'-' + v if v else ''}" for y, v in fields.available_fields()), "+ pre-tag (year: null)")
    print("imu presets:", ", ".join(sorted(imu.load_presets())))
    print("blender:", find_blender() or "not found", "|", blender_version())
    from .render.isaac_backend import find_isaac_python

    print("isaac sim python:", find_isaac_python() or "not found (set FRCSIM_ISAAC_PYTHON)")
    return 0


def _field(args):
    from . import fieldcad

    years = args.years or sorted(fieldcad.SOURCES)
    for y in years:
        if args.action == "fetch":
            print(fieldcad.fetch(y))
        elif args.action == "convert":
            fieldcad.convert(y, lod=args.lod, inspect_only=args.inspect_only)
        elif args.action == "align":
            fieldcad.align(y, args.variant)
        else:
            d = fieldcad.year_dir(y)
            have = [n for n in ("source", "field.usd", "field.info.json") if (d / n).exists()]
            aligned = sorted(p.name for p in d.glob("align-*.json"))
            print(f"{y}: {d} has {', '.join(have) or 'nothing'}; {', '.join(aligned) or 'not aligned'}")
    return 0


def _robots(args):
    from . import robots

    names = args.names or list(robots.catalog())
    for n in names:
        if args.action == "fetch":
            print(robots.fetch(n))
        elif args.action == "convert":
            robots.convert(n, lod=args.lod)
        elif args.action == "prepare":
            robots.prepare(n)
        else:
            e = robots.catalog()[n]
            state = "converted" if robots.available(n) else ("STEP only" if (robots.root() / n / "robot.step").exists() else "missing")
            print(f"{n}: {e['name']}, {'enabled' if e.get('enabled') else 'disabled'}, {state}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="frcsim", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    g = sub.add_parser("generate", help="render one scenario to a dataset")
    g.add_argument("scenario")
    g.add_argument("--seed", type=int)
    g.add_argument("--out")
    g.add_argument("--backend", choices=["blender", "isaac", "opencv", "none"])
    g.add_argument("--frames", type=int, help="render only the first N frames")
    g.add_argument("--samples", type=int, help="override render samples")
    g.add_argument("--keep-raw", action="store_true")
    g.add_argument("--validate", action="store_true", help="validate tag corners after rendering")
    g.add_argument("--validate-stride", type=int, default=5)
    g.set_defaults(func=_gen)

    v = sub.add_parser("validate", help="compare detected tag corners with ground-truth projections")
    v.add_argument("dataset")
    v.add_argument("--stride", type=int, default=1)
    v.add_argument("--max-frames", type=int)
    v.add_argument("--mean-px", type=float, default=0.5)
    v.add_argument("--p95-px", type=float, default=1.0)
    v.add_argument("--json")
    v.add_argument("--as-recorded", action="store_true",
                   help="detect on the images as written (default: linearized with the sensor gamma, to check geometry)")
    v.set_defaults(func=_validate)

    lib = sub.add_parser("library", help="generate every scenario in a directory")
    lib.add_argument("--scenarios", default=str(SCENARIO_DIR))
    lib.add_argument("--out", default=str(DEFAULT_DATA))
    lib.add_argument("--backend", choices=["blender", "isaac", "opencv", "none"])
    lib.add_argument("--seeds", type=int, nargs="*")
    lib.add_argument("--only", nargs="*")
    lib.add_argument("--variations", type=int, default=0,
                     help="render N real-data-sampled variations of each scenario (frcsim/variations.py)")
    lib.add_argument("--first", type=int, default=0, help="first variation index")
    lib.add_argument("--pool", help="trace pool index.json (python -m vioconv tracepool)")
    lib.add_argument("--video", action="store_true", help="pack frames into lossless FFV1 video per camera")
    lib.add_argument("--min-free-gb", type=float, default=60.0,
                     help="stop (resumably) before a dataset when the output disk has less free space")
    lib.set_defaults(func=_library)

    a = sub.add_parser("augment", help="modify an existing dataset")
    a.add_argument("kind", choices=["imu", "photometric", "tags"])
    a.add_argument("src")
    a.add_argument("dst")
    a.add_argument("--seed", type=int, default=0)
    a.add_argument("--vibration", default="swerve")
    a.add_argument("--scale", type=float, default=1.0)
    a.add_argument("--shock-rate", type=float, default=0.0, help="IMU-only shock spikes per second")
    a.add_argument("--gain", type=float, default=1.0)
    a.add_argument("--gamma", type=float, default=1.0)
    a.add_argument("--noise-e", type=float, default=0.0, help="added read noise, electrons of an 8000 e- well")
    a.add_argument("--flicker-depth", type=float, default=0.0)
    a.add_argument("--obstruction", type=float, default=0.0, help="lens obstruction coverage fraction")
    a.add_argument("--layout", help="WPILib field layout JSON in the dataset's world frame, or 'auto' (default) to "
                                    "place tags on real surfaces found by stereo")
    a.add_argument("--n-tags", type=int, default=8, help="tags to place with --layout auto")
    a.add_argument("--occlusion", action="store_true", help="hide tags behind real objects (stereo depth)")
    a.add_argument("--family", default="tag36h11")
    a.add_argument("--tag-size", type=float, default=0.1651)
    a.add_argument("--blur-sigma", type=float, default=0.3,
                   help="optical blur of inserted tags, px; the detector moves corners ~1 px per px of blur")
    a.add_argument("--exposure-ms", type=float, default=None,
                   help="exposure of the camera under test: inserted tags are motion-blurred over it (default 1 ms; "
                        "0 for none). The dataset's own camera is not the one tested")
    a.add_argument("--sensor", default=None, help="camera_presets.yaml sensor under test (global shutter)")
    a.set_defaults(func=_augment)

    up = sub.add_parser("unpack", help="restore EuRoC PNG frames from a dataset's lossless videos")
    up.add_argument("dataset")
    up.set_defaults(func=_unpack)

    fc = sub.add_parser("field", help="FIRST field CAD: fetch, convert to USD (Isaac), align to the WPILib frame")
    fc.add_argument("action", choices=["fetch", "convert", "align", "status"])
    fc.add_argument("years", type=int, nargs="*")
    fc.add_argument("--variant", help="layout variant to align against (e.g. welded)")
    fc.add_argument("--lod", type=int, default=2, help="tessellation level of detail (0 coarse .. 4 fine)")
    fc.add_argument("--inspect-only", action="store_true", help="re-read an existing USD's tag parts, floors, materials")
    fc.set_defaults(func=_field)
    rb = sub.add_parser("robots", help="other robots' CAD (robots.yaml): fetch, convert to USD (Isaac), prepare, status")
    rb.add_argument("action", choices=["fetch", "convert", "prepare", "status"])
    rb.add_argument("names", nargs="*")
    rb.add_argument("--lod", type=int, default=1, help="tessellation level of detail (0 coarse .. 4 fine)")
    rb.set_defaults(func=_robots)

    i = sub.add_parser("info", help="list fields, IMU presets and the renderer found")
    i.set_defaults(func=_info)

    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
