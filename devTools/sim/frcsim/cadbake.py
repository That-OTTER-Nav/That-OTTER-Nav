"""FIRST field CAD for Blender: a flattened, self-contained copy of the converted field USD with
everything the Isaac scene does to it at render time baked in (render/isaac_scene.py):

- the alignment transform (CAD stage units -> WPILib field meters) on the root prim, and the stage
  declared Z-up in meters, so Blender's importer applies no conversion of its own;
- the hidden parts (FIRST's tags and carpet) removed;
- appearance (appearance.py, calibrated on FIRST's field photos): bodies with a material from
  FIRST's drawings get that class's material bound directly on their meshes; CAD display colors
  get their known class or, otherwise, a capped linear albedo. All as UsdPreviewSurface, which
  Blender imports as a Principled BSDF.

Needs Pixar's usd-core (pip). The bake is cached next to the source USD, keyed by its inputs.
"""

from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

import numpy as np


def _key(cad: dict) -> str:
    src = Path(cad["usd"])
    blob = json.dumps({k: cad[k] for k in ("T", "hide", "materials", "appearance", "default_prim")}, sort_keys=True)
    return hashlib.sha1((blob + str(src.stat().st_mtime_ns)).encode()).hexdigest()[:12]


def _preview_material(stage, path, color, rough, metal, opac):
    from pxr import Sdf, UsdShade

    m = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(tuple(float(c) for c in color))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metal))
    sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opac))
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return m


def _cad_color(hexc, look):
    cls = look["color_classes"].get(hexc)
    if cls:
        return look["classes"][cls]
    srgb = np.array([int(hexc[i:i + 2], 16) / 255 for i in (0, 2, 4)])
    lin = np.where(srgb <= 0.04045, srgb / 12.92, ((srgb + 0.055) / 1.055) ** 2.4)
    lin *= min(1.0, look["max_albedo"] / max(lin.max(), 1e-6))
    return (lin.tolist(), 0.5, 0.0, 1.0)


def bake(cad: dict, log=print) -> Path:
    from pxr import Gf, Usd, UsdGeom, UsdShade

    src = Path(cad["usd"])
    out = src.with_name(f"field.blender.{_key(cad)}.usdc")
    if out.exists():
        return out
    log(f"[cadbake] baking {src} for Blender")
    stage = Usd.Stage.Open(str(src))
    stage.SetEditTarget(stage.GetSessionLayer())
    hidden = 0
    for p in cad["hide"]:
        q = stage.GetPrimAtPath(p)
        if q and q.IsValid():
            q.SetActive(False)
            hidden += 1
    while True:  # no instancing: bodies get their own materials, and Blender sees plain meshes
        inst = [p for p in stage.Traverse() if p.IsInstance()]
        if not inst:
            break
        for p in inst:
            p.SetInstanceable(False)
    look = cad["appearance"]
    looks = "/FrcsimLooks"
    stage.DefinePrim(looks, "Scope")
    by_color, by_class = {}, {}
    rebound = 0
    for prim in list(stage.Traverse()):
        if not prim.IsA(UsdGeom.Gprim):
            continue
        mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        hit = re.fullmatch(r"Color_([0-9A-Fa-f]{6})(_\d+)?", mat.GetPrim().GetName()) if mat else None
        if not hit:
            continue
        hexc = hit.group(1).upper()
        if hexc not in by_color:
            by_color[hexc] = _preview_material(stage, f"{looks}/color_{hexc}", *_cad_color(hexc, look))
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(by_color[hexc])
        rebound += 1
    classed = 0
    for path, cls in sorted(cad.get("materials", {}).items(), key=lambda kv: kv[0].count("/")):
        q = stage.GetPrimAtPath(path)
        if not (q and q.IsValid() and q.IsActive()):
            continue
        if cls not in by_class:
            by_class[cls] = _preview_material(stage, f"{looks}/class_{cls}", *look["classes"][cls])
        for g in Usd.PrimRange(q):
            if g.IsA(UsdGeom.Gprim):
                UsdShade.MaterialBindingAPI.Apply(g).Bind(by_class[cls])
                classed += 1
    flat = stage.Flatten()
    baked = Usd.Stage.Open(flat)
    root = baked.GetPrimAtPath(cad["default_prim"]) if cad.get("default_prim") else baked.GetDefaultPrim()
    xf = UsdGeom.Xformable(root)
    T = np.array(cad["T"], float).reshape(4, 4)
    op = xf.AddTransformOp(opSuffix="frcsimField")
    op.Set(Gf.Matrix4d(T.T.tolist()))  # USD matrices are row-vector (transposed)
    order = xf.GetOrderedXformOps()
    xf.SetXformOpOrder([op] + [o for o in order if o.GetOpName() != op.GetOpName()])
    UsdGeom.SetStageMetersPerUnit(baked, 1.0)
    UsdGeom.SetStageUpAxis(baked, UsdGeom.Tokens.z)
    baked.GetRootLayer().Export(str(out))
    log(f"[cadbake] {out.name}: hid {hidden} parts, {rebound} meshes by CAD color ({len(by_color)} colors), "
        f"{classed} by drawing material ({len(by_class)} classes)")
    return out
