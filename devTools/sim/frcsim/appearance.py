"""Field material appearance, calibrated on FIRST's field photo albums (2023-2026).

FIRST publishes CAD with display colors (bright alliance red/blue, aluminum drawn as matte
near-white), so the CAD's colors aren't albedos. Materials come instead from FIRST's drawings
(fieldcad.drawing_materials), refined by per-year rules, and each material's albedo from the photos.

The measurements (photo, pixel region, the AprilTag that referenced it, the result) are in
field_colors.yaml / field_colors.results.yaml, re-derivable with frcsim.photocal; the classes
chosen from them and the per-year CAD rules are in field_colors.yaml too. docs/field_photo_notes.md
says what each year's album shows and what could and couldn't be measured.

Earlier calibration (kept where the new pass has nothing better):
- Natural HDPE (2026 trench): 0.44-0.69, color slightly warm.
- White panels (2023): 0.73-0.81.
- Alliance tape, relative to the carpet beside it: red ~(0.2, 0.05, 0.03), blue ~(0.03, 0.10, 0.25).
- Carpet: see carpet.py.
Metals and polycarbonate keep physically based values (their look is mostly reflection).

Each class: (linear RGB albedo, roughness, metallic, opacity).
"""
from __future__ import annotations

import functools
import hashlib
import json
import re
from pathlib import Path

import yaml

COLORS_YAML = Path(__file__).with_name("field_colors.yaml")

BASE = {
    "aluminum": ((0.72, 0.73, 0.75), 0.4, 0.8, 1.0),
    "steel": ((0.5, 0.5, 0.52), 0.45, 0.8, 1.0),
    "polycarbonate": ((0.9, 0.92, 0.95), 0.05, 0.0, 0.25),
    "hdpe_white": ((0.75, 0.75, 0.74), 0.55, 0.0, 1.0),
    "hdpe_natural": ((0.56, 0.53, 0.50), 0.55, 0.0, 1.0),
    "rubber": ((0.03, 0.03, 0.03), 0.8, 0.0, 1.0),
    "black_plastic": ((0.04, 0.04, 0.04), 0.5, 0.0, 1.0),
    "white_plastic": ((0.75, 0.75, 0.75), 0.5, 0.0, 1.0),
}
# FIRST CAD appearance colors -> material, for parts without a drawing (hardware, bought parts).
# Other colors are used as albedo (sRGB to linear, capped at CAD_MAX_ALBEDO).
CAD_COLOR_CLASSES = {
    "E5EAED": "aluminum", "C0C0C0": "aluminum",  # SolidWorks aluminum appearances
    "878C8C": "steel", "7F7F7F": "steel",
    # SolidWorks' default color, on any part nobody colored: mostly aluminum tube (the 2023 grid
    # poles, "1in SCH40 AL Tube") and hardware. Clear parts are clear by drawing or name rule only.
    "CAD1EE": "aluminum",
    "DDE8FF": "steel",  # FE-00070, "12 ga pre-plated steel"
    "FF2B2B": "alliance_red", "023DD2": "alliance_blue",
    "000000": "black_plastic", "1A1A1A": "black_plastic",
    "FFFFFF": "white_plastic", "F4F4F4": "white_plastic",
}
# CAD colors that mark a drawn part as alliance red/blue (rule alliance_cad_color).
ALLIANCE_CAD_COLORS = {"FF0000": "red", "C00000": "red", "FF2B2B": "red", "0000FF": "blue", "023DD2": "blue"}
CAD_MAX_ALBEDO = 0.8
# Tape keeps its carpet-relative calibration (it was measured against the carpet, not tags).
TAPE = {"white": (0.8, 0.8, 0.8), "red": (0.20, 0.05, 0.03), "blue": (0.03, 0.10, 0.25)}


@functools.lru_cache(maxsize=1)
def _doc() -> dict:
    return yaml.safe_load(COLORS_YAML.read_text(encoding="utf-8"))


def classes(year: int | None = None) -> dict:
    """Material classes for a season: the base ones, the photo-measured defaults, that year's own."""
    out = dict(BASE)
    doc = _doc()["classes"]
    for key in ("default", str(year)):
        for k, v in (doc.get(key) or {}).items():
            c, r, m, o = v["value"]
            out[k] = (tuple(c), r, m, o)
    out["hdpe"] = out["hdpe_black"]  # a drawing that says HDPE without a color: most field HDPE is black
    return out


CLASSES = classes()


def rules(year: int) -> dict:
    """This year's rules over the all-years ('default') block; a prim takes the first name rule
    that matches, so the year's own name rules come first."""
    d = _doc()["rules"]
    base, yr = d.get("default") or {}, d.get(str(year)) or {}
    out = {**base, **yr}
    names = list(yr.get("name", [])) + list(base.get("name", []))
    if names:
        out["name"] = names
    return out


def manifest_entry(year: int | None = None) -> dict:
    return {"classes": {k: [list(v[0]), *v[1:]] for k, v in classes(year).items()},
            "color_classes": dict(CAD_COLOR_CLASSES), "max_albedo": CAD_MAX_ALBEDO}


def cad_materials(year: int, cad: dict, log=print) -> dict[str, str]:
    """Prim path -> material class for a season's field CAD: FIRST's drawings (cad['materials'],
    by body), then this year's rules (field_colors.yaml). Renderers bind shallow paths first, so a
    deeper path overrides its ancestors. Cached next to the CAD, keyed by its inputs."""
    r = rules(year)
    if not r or not Path(cad["usd"]).exists():
        return dict(cad.get("materials", {}))
    key = hashlib.sha1(json.dumps([cad.get("materials", {}), r, str(cad["usd"]), cad.get("T_field_cad")], sort_keys=True).encode()).hexdigest()[:12]
    cache = Path(cad["usd"]).with_name(f"materials.{key}.json")
    if cache.exists():
        return json.loads(cache.read_text(encoding="utf-8"))
    from pxr import Usd, UsdGeom, UsdShade

    drawn = cad.get("materials", {})
    out = dict(drawn)
    stage = Usd.Stage.Open(str(cad["usd"]))
    n_color = n_named = 0
    if r.get("alliance_cad_color"):
        # A drawn body whose CAD color is alliance red/blue is that alliance's paint or HDPE (the
        # drawings say HDPE, steel or aluminum; the photos show them colored), unless it's clear.
        for body, cls in drawn.items():
            q = stage.GetPrimAtPath(body)
            if cls == "polycarbonate" or not (q and q.IsValid()):
                continue
            mesh = next((g for g in Usd.PrimRange(q, Usd.TraverseInstanceProxies()) if g.IsA(UsdGeom.Mesh)), None)
            mat = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()[0] if mesh else None
            hit = re.fullmatch(r"Color_([0-9A-Fa-f]{6})(_\d+)?", mat.GetPrim().GetName()) if mat else None
            side = ALLIANCE_CAD_COLORS.get(hit.group(1).upper()) if hit else None
            if side:
                out[body] = f"alliance_{side}"
                n_color += 1
    names = [(re.compile(rx), cls) for rx, cls in r.get("name", [])]
    if names:
        for p in stage.Traverse(Usd.TraverseInstanceProxies()):
            for rx, cls in names:
                if rx.search(p.GetName()):
                    out[str(p.GetPath())] = cls
                    n_named += 1
                    break
    sided = [re.compile(rx) for rx in r.get("by_side", [])]
    n_side = 0
    if sided:
        # Parts FIRST drew once for both alliances: the half of the field they stand in picks the
        # color (WPILib frame: blue alliance wall at x = 0).
        import numpy as np

        from . import fields

        T = np.array(cad["T_field_cad"], float)
        half = fields.load_field(year, cad.get("variant")).length / 2
        cache_bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=True)
        it = iter(Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()))
        for p in it:
            if any(rx.search(p.GetName()) for rx in sided):
                c = cache_bb.ComputeWorldBound(p).ComputeAlignedRange().GetMidpoint()
                x = (T @ np.array([c[0], c[1], c[2], 1.0]))[0]
                out[str(p.GetPath())] = "alliance_blue" if x < half else "alliance_red"
                n_side += 1
                it.PruneChildren()
        # The paint covers the whole part: drop the drawn (bare metal) classes beneath it.
        roots = [k + "/" for k, v in out.items() if v.startswith("alliance_") and any(rx.search(k.rsplit("/", 1)[-1]) for rx in sided)]
        for k in [k for k in out if any(k.startswith(r) for r in roots) and out[k] != "polycarbonate"]:
            del out[k]
    log(f"[appearance] {year}: {n_side} parts colored by field side, {len(drawn)} bodies by drawing, {n_color} recolored by alliance CAD color, "
        f"{n_named} prims by name rule")
    cache.write_text(json.dumps(out, indent=0), encoding="utf-8")
    return out
