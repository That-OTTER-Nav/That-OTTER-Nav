"""Scenario -> dataset: build the simulation, export motion data, render, post-process, index."""

from __future__ import annotations

import json
import shutil
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from . import export, manifest as mf, scenario as sc
from .postprocess import SensorModel, srgb_to_linear


def generate(scenario, out: Path, seed=None, backend=None, overrides=None, keep_raw=False, log=print,
             defer_post=False):
    """Render a scenario into a dataset and return its summary dict.

    defer_post=True returns as soon as the renderer is done, with a callable that runs the CPU
    side (sensor model on the raw renders, frame index) and returns the summary. The library uses
    it to render the next dataset on the GPU while this one is post-processed."""
    cfg = sc.load(scenario, seed=seed, overrides=overrides)
    if backend:
        cfg["render"]["backend"] = backend
    t_start = time.time()
    sim = sc.build(cfg)
    out = Path(out)
    if out.exists():
        shutil.rmtree(out)
    backend = cfg["render"]["backend"]
    if backend == "opencv" and cfg["field"].get("cad") and cfg["outputs"].get("images", True):
        raise ValueError(f"{cfg['name']}: field CAD (field.cad: true) renders only with --backend isaac or blender")
    log(f"[frcsim] {cfg['name']} seed={cfg['seed']} field={sim.field.year} backend={backend} "
        f"frames={len(sim.frame_times)} t=[{sim.t0:.2f}, {sim.t1:.2f}] s")
    export.write_metadata(sim, out, source={"blender": "blender", "isaac": "isaac-sim", "opencv": "frcsim-opencv", "none": "frcsim"}.get(backend, backend))
    export.write_motion(sim, out)

    written = []
    post = None  # the CPU side of an isaac/blender render, run now or by the caller
    if cfg["outputs"].get("images", True) and backend != "none":
        tex = mf.write_textures(sim, out / "sim" / "textures")
        man = mf.build(sim, tex)
        (out / "sim" / "manifest.json").write_text(json.dumps(man), encoding="utf-8")
        sensors = [SensorModel(sim, man, i) for i in (0, 1)]
        dirs = [out / "mav0" / f"cam{i}" / "data" for i in (0, 1)]
        for d in dirs:
            d.mkdir(parents=True, exist_ok=True)

        from .camfaults import dropped, dropouts

        gaps = dropouts(sim)

        def finish(k, linear_pair):
            t = sim.frame_times[k]
            name = f"{int(round(t * 1e9))}.png"
            for i in (0, 1):
                if dropped(gaps, f"cam{i}", t):
                    continue  # the camera is disconnected: no frame
                cv2.imwrite(str(dirs[i] / name), sensors[i].process(linear_pair[i], k, t))
            return k

        if backend == "opencv":
            from .render import opencv_backend

            for k, pair in opencv_backend.render(man):
                written.append(finish(k, pair))
        elif backend in ("blender", "isaac"):
            from .render import blender_backend, isaac_backend

            raw = out / "sim" / "raw"
            # The carpet (carpet.py, matched to FIRST's photos): 13 MB, so it lives with the raw
            # renders and goes with them.
            from . import carpet

            c = carpet.write(raw / "carpet.png", man["field"]["carpet_seed"])
            man["field"]["carpet_texture"] = {"file": "raw/carpet.png", "tile_m": c["tile_m"]}
            if man.get("venue"):
                from . import venue

                b = venue.write_block_texture(raw / "block.png", man["field"]["carpet_seed"] + 1)
                man["venue"]["block_texture"] = {"file": "raw/block.png", **b}
            (out / "sim" / "manifest.json").write_text(json.dumps(man), encoding="utf-8")
            (blender_backend if backend == "blender" else isaac_backend).render(out / "sim" / "manifest.json", raw, log=log)

            headroom = float(man["render"].get("raw_headroom", 1.0))  # manifest.RAW_HEADROOM

            def load_and_finish(k):
                pair = []
                for i in (0, 1):
                    img = cv2.imread(str(raw / f"cam{i}" / f"{k:06d}.png"), cv2.IMREAD_UNCHANGED)
                    if img is None:
                        raise RuntimeError(f"missing render {raw}/cam{i}/{k:06d}.png")
                    scale = 65535.0 if img.dtype == np.uint16 else 255.0
                    pair.append(srgb_to_linear(img.astype(np.float32) / scale) * headroom)
                return finish(k, pair)

            def post():
                with ThreadPoolExecutor(max_workers=8) as ex:
                    done = sorted(ex.map(load_and_finish, range(len(sim.frame_times))))
                if not keep_raw:
                    shutil.rmtree(raw, ignore_errors=True)
                return done
        else:
            raise ValueError(f"unknown render backend {backend!r}")

    def complete():
        frames = post() if post else written
        export.write_frame_index(sim, out, frames)
        summary = {"name": cfg["name"], "seed": cfg["seed"], "out": str(out), "frames": len(frames),
                   "seconds": round(time.time() - t_start, 1)}
        log(f"[frcsim] wrote {out} ({len(frames)} stereo frames, {summary['seconds']} s)")
        return summary

    return complete if defer_post else complete()
