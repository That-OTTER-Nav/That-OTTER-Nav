"""Converts FIRST's field CAD (STEP) to USD with NVIDIA's CAD converter (HOOPS Exchange, shipped
with Isaac Sim). Runs in Isaac Sim's own Python, with no frcsim imports:

    python isaac_cad.py --input FE-2025.STEP --output field.usd
    python isaac_cad.py --output field.usd --inspect-only    # redo field.info.json only

Keeps the CAD's colors as materials and records the stage's units and up axis. The output is a
plain USD file that both render backends reference (Blender imports USD too); `frcsim field`
then aligns it to the WPILib field frame.
"""

import argparse
import asyncio
import json
import os
import sys
import time


def log(msg):
    print(f"[frcsim] {msg}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--input")
    ap.add_argument("--inspect-only", action="store_true", help="skip conversion; re-inspect an existing USD")
    ap.add_argument("--output", required=True)
    ap.add_argument("--lod", type=int, default=2, help="HOOPS tessellation level of detail (0 coarse .. 4 fine)")
    a = ap.parse_args()
    if a.inspect_only:
        inspect(a.output, a.input)
        return

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import omni.kit.app

    mgr = omni.kit.app.get_app().get_extension_manager()
    for ext in ("omni.kit.converter.hoops_core",):
        mgr.set_extension_enabled_immediate(ext, True)
    from omni.kit.converter.hoops_core.impl.helper import HoopsConverterHelper

    args = {
        "instancing": "true",
        "useMaterials": "true",
        "useNormals": "true",
        "convertHidden": "false",
        "convertMetadata": "true",
        "tessLOD": str(a.lod),
    }
    t0 = time.time()
    helper = HoopsConverterHelper()
    task = asyncio.ensure_future(helper.create_import_task(os.path.abspath(a.input), os.path.abspath(a.output), args))
    while not task.done():
        app.update()
    out, status = task.result()
    helper.destroy()
    log(f"converted {a.input} -> {out} in {time.time() - t0:.0f} s, status {tuple(status)}")
    if not out:
        app.close()
        sys.exit(1)

    inspect(out, a.input)
    app.close()


def inspect(usd, source):
    """Writes <usd>.info.json: units, bounds, tag parts, floor sheets and part numbers per body."""
    import collections
    import re

    from pxr import Usd, UsdGeom, UsdShade

    st = Usd.Stage.Open(usd)
    mpu = UsdGeom.GetStageMetersPerUnit(st)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    bbox = cache.ComputeWorldBound(st.GetPseudoRoot()).ComputeAlignedRange()
    # Meshes are instance proxies, which can't be deactivated or rebound: everything below is
    # keyed by each mesh's nearest ancestor that is a real prim (usually the instance itself).
    floors, bodies, materials = set(), collections.defaultdict(set), collections.Counter()
    for p in Usd.PrimRange(st.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        if not p.IsA(UsdGeom.Mesh):
            continue
        anchor = p
        while anchor.IsInstanceProxy():
            anchor = anchor.GetParent()
        m, _ = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()
        materials[m.GetPrim().GetName() if m else "-"] += 1
        q, part = p, None
        while q and not q.IsPseudoRoot():
            hit = re.search(r"((?:GE|FE)\d{5,7})", q.GetName())
            if hit:
                part = hit.group(1)
                break
            q = q.GetParent()
        if part:
            bodies[str(anchor.GetPath())].add(part)
        # Floor sheets (the carpet part): thinner than 2 cm and over 40 m^2. The renderers draw
        # their own textured carpet.
        r = cache.ComputeWorldBound(p).ComputeAlignedRange()
        size = sorted(float(x) * mpu for x in (r.GetMax() - r.GetMin()))
        if size[0] < 0.02 and size[1] * size[2] > 40:
            ar = cache.ComputeWorldBound(anchor).ComputeAlignedRange()
            asize = sorted(float(x) * mpu for x in (ar.GetMax() - ar.GetMin()))
            if asize[0] < 0.05:  # the anchor holds only the sheet
                floors.add(str(anchor.GetPath()))
    info = {
        "source": os.path.basename(source) if source else None,
        "metersPerUnit": mpu,
        "upAxis": str(UsdGeom.GetStageUpAxis(st)),
        "bbox_min": list(bbox.GetMin()),
        "bbox_max": list(bbox.GetMax()),
        "prims": sum(1 for _ in st.Traverse()),
        "default_prim": str(st.GetDefaultPrim().GetPath()) if st.GetDefaultPrim() else None,
        "tag_panels": tag_panels(st, cache),
        "floors": sorted(floors),
        "materials": dict(materials.most_common()),
        "bodies": {k: sorted(v) for k, v in sorted(bodies.items())},
    }
    log(f"inspected {usd}: {len(info['tag_panels'])} tag parts, {len(floors)} floor sheets, "
        f"{len(materials)} materials, {len(bodies)} bodies with part numbers")
    with open(os.path.splitext(usd)[0] + ".info.json", "w", encoding="utf-8") as fh:
        json.dump(info, fh, indent=1)


TAG_PARTS = r"(FE00083|FE00081|GE24224)"  # tag panel part numbers FIRST uses (2023-2026)


def tag_panels(st, cache):
    """FIRST models each AprilTag as a part (FE-00083 2024-2026, FE-00081 2023, GE24224 on the
    2024 stage) named with its ID, e.g. 'FE00083ID9', carrying the tag as one or two vinyl sheets
    (one per face). For every tag part: its label, prim path, bounding-box center and the centers
    of its vinyl sheets (stage units). The front sheet is the tag face; the alignment picks it.
    Labels are not trusted (the 2025 CAD labels the red processor tag 16 instead of 3)."""
    import re

    from pxr import Usd

    def center(p):
        r = cache.ComputeWorldBound(p).ComputeAlignedRange()
        return [float(x) for x in (r.GetMin() + r.GetMax()) / 2]

    out = []
    for p in st.Traverse():
        name = p.GetName()
        m = re.search(TAG_PARTS + r".*?ID(\d+)", name)
        if not m or "Vinyl" in name:
            continue
        if any(re.search(TAG_PARTS + r".*?ID\d+", a.GetName()) for a in _ancestors(p)):
            continue
        vinyl = [c for c in Usd.PrimRange(p) if c != p and "Vinyl" in c.GetName()
                 and not any("Vinyl" in a.GetName() for a in _ancestors(c) if a != p and str(a.GetPath()).startswith(str(p.GetPath())))]
        out.append({"label": int(m.group(2)), "path": str(p.GetPath()), "part": m.group(1),
                    "center": center(p), "faces": [center(v) for v in vinyl]})
    return out


def _ancestors(p):
    q = p.GetParent()
    while q and q.GetPath() != q.GetPath().absoluteRootPath:
        yield q
        q = q.GetParent()


if __name__ == "__main__":
    main()
