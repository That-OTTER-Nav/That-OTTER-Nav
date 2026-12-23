"""Isaac Sim side of the renderer: builds the manifest's scene as USD and renders both cameras
with RTX through Replicator. Runs in Isaac Sim's own Python (the D:/isaac-sim venv), with no
frcsim imports:

    python isaac_scene.py --manifest M.json --out RAW_DIR [--start N] [--stop M]

Writes RAW_DIR/cam{0,1}/{frame:06d}.png in the same format as the Blender backend (16-bit RGB,
sRGB-encoded linear light, padded camera resolution), so the frcsim post-processing is shared.

Matching the Blender backend: surfaces carry the same fractal-noise albedo modulation (Blender's
procedural noise shaders are baked here into tileable textures with the same spatial scales and
ramps, on meshes with metric UVs), the carpet is frcsim/carpet.py's texture with tape lines, and
motion blur averages the frame's sub-sample poses across the exposure. A rolling-shutter camera
renders in row bands, each at its rows' time (manifest ROLLING_BANDS), composited.
Light intensities are scaled by LIGHT_SCALE, calibrated against Blender (see README).
"""

import argparse
import collections
import json
import math
import os
import re
import sys
import time
from concurrent.futures import ThreadPoolExecutor

SAVE_THREADS = 4  # convert and compress images while the GPU renders the next frame
MAX_UNSAVED = 8  # images waiting to be saved (about 30 MB each)
GLASS_BOUNCES = 8  # clear-panel faces a light path may cross
LIGHT_SCALE = 230.0  # manifest watts -> USD intensity, calibrated against Blender (see README)

# Blender's noise materials: noise scale (1/m) per material kind (blender_scene.material_objcolor).
NOISE_SCALE = {"diffuse": 6.0, "metal": 20.0, "crowd": 30.0, "robot": 12.0}
NOISE_GAIN = 1.2  # textures store multiplier / NOISE_GAIN; the shader's scale input restores it


def log(msg):
    print(f"[frcsim] {msg}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--stop", type=int)
    ap.add_argument("--renderer", default="RealTimePathTracing")
    ap.add_argument("--subframes", type=int, default=8)
    ap.add_argument("--light-scale", type=float, default=LIGHT_SCALE)
    ap.add_argument("--save-usd")
    ap.add_argument("--no-motion-blur", action="store_true")
    a = ap.parse_args()
    with open(a.manifest, encoding="utf-8") as fh:
        man = json.load(fh)
    base_dir = os.path.dirname(os.path.abspath(a.manifest))
    cam = man["camera"]

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "renderer": a.renderer, "width": cam["width"], "height": cam["height"],
                         "anti_aliasing": 3, "denoiser": bool(man["render"].get("denoise", True))})
    import numpy as np
    import carb.settings
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, Vt

    # Every clear-panel face a ray crosses is a bounce, and RTX stops at 3 by default: tags, frames and
    # robots behind polycarbonate came out black or missing. 8 passes two sheets there and back to a
    # light, and matches the PathTracing renderer. The total (diffuse) limit stays at its default.
    carb.settings.get_settings().set("/rtx/rtpt/maxSpecularAndTransmissionBounces", GLASS_BOUNCES)

    t0 = time.time()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/World")

    def gfm(T16):
        T = np.asarray(T16, dtype=float).reshape(4, 4)
        return Gf.Matrix4d(*T.T.reshape(-1).tolist())  # USD: row vectors, translation in last row

    def set_xform(prim, M):
        xf = UsdGeom.Xformable(prim)
        ops = xf.GetOrderedXformOps()
        op = ops[0] if ops else xf.AddTransformOp()
        op.Set(M)

    mats = {}
    tex_dir = os.path.join(a.out, "_textures")
    os.makedirs(tex_dir, exist_ok=True)

    def fractal(n, wavelengths, seed, octaves=6):
        """Tileable fractal noise on an n x n grid spanning `wavelengths` base wavelengths:
        band-limited white noise per octave (amplitude halves, frequency doubles), like Blender's
        noise texture with roughness 0.5. Returns zero mean, unit standard deviation."""
        rng = np.random.default_rng(seed)
        f = np.fft.fftfreq(n) * n  # cycles per tile
        r = np.hypot(*np.meshgrid(f, f, indexing="ij"))
        acc = np.zeros((n, n))
        for o in range(octaves):
            f0 = wavelengths * 2 ** o
            if f0 > n / 3:
                break
            band = np.exp(-0.5 * (np.log(np.maximum(r, 1e-9) / f0) / 0.35) ** 2)
            acc += 0.5 ** o * np.real(np.fft.ifft2(np.fft.fft2(rng.normal(size=(n, n))) * band))
        return (acc - acc.mean()) / acc.std()

    def write_gray(path, v01):
        g = (np.clip(v01, 0, 1) * 65535 + 0.5).astype(np.uint16)
        _write_png16(path, np.repeat(g[..., None], 3, axis=2))
        return path.replace("\\", "/")

    noise_tex = {}

    def noise_texture(kind):
        """Blender: Fac = noise (mean 0.5, sd ~0.1) -> map 0.3..0.7 to 0.55..1.15, clamped."""
        if kind not in noise_tex:
            fac = 0.5 + 0.1 * fractal(512, 8, 11 + len(noise_tex))
            mult = np.clip(0.55 + (fac - 0.3) / 0.4 * 0.6, 0.55, 1.15)
            noise_tex[kind] = (write_gray(os.path.join(tex_dir, f"noise_{kind}.png"), mult / NOISE_GAIN),
                               16.0 / NOISE_SCALE.get(kind, 6.0))  # (file, tile in meters): 8 blobs of ~2/scale
        return noise_tex[kind]


    def material(key, color, roughness=0.8, metallic=0.0, opacity=1.0, texture=None, scale=None, wrap="clamp",
                 cutout=False):
        k = (key, tuple(round(c, 3) for c in color), texture, cutout)
        if k in mats:
            return mats[k]
        path = f"/World/Looks/m{len(mats)}"
        m = UsdShade.Material.Define(stage, path)
        sh = UsdShade.Shader.Define(stage, path + "/pbr")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        if opacity < 1:
            sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
        if texture:
            st = UsdShade.Shader.Define(stage, path + "/st")
            st.CreateIdAttr("UsdPrimvarReader_float2")
            st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
            tx = UsdShade.Shader.Define(stage, path + "/tex")
            tx.CreateIdAttr("UsdUVTexture")
            tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(texture)
            # Tag images are sRGB albedo; noise textures hold linear multipliers.
            tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("raw" if scale else "sRGB")
            tx.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set(wrap)
            tx.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set(wrap)
            if scale:
                tx.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*scale, 1.0))
            tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
            tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(), "rgb")
            if cutout:  # a cut decal: the texture's alpha, as a mask (fractional opacity veils in RTX)
                tx.CreateOutput("a", Sdf.ValueTypeNames.Float)
                sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).ConnectToSource(tx.ConnectableAPI(), "a")
                sh.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(0.5)
        else:
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color[:3]))
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        mats[k] = m
        return m

    def glassify(m, tint=(1.0, 1.0, 1.0)):
        """Clear polycarbonate: NVIDIA's OmniGlass (thin-walled, IOR 1.58) as the material's MDL
        output, which RTX prefers to the UsdPreviewSurface one. A preview surface with fractional
        opacity renders as a partly opaque white sheet: a veil that grays whatever is behind it."""
        sh = UsdShade.Shader.Define(stage, m.GetPath().AppendChild("omniglass"))
        sh.SetSourceAsset(Sdf.AssetPath("OmniGlass.mdl"), "mdl")
        sh.SetSourceAssetSubIdentifier("OmniGlass", "mdl")
        sh.CreateInput("glass_ior", Sdf.ValueTypeNames.Float).Set(1.58)
        sh.CreateInput("thin_walled", Sdf.ValueTypeNames.Bool).Set(True)
        sh.CreateInput("frosting_roughness", Sdf.ValueTypeNames.Float).Set(0.0)
        t = np.asarray(tint[:3], float)
        sh.CreateInput("glass_color", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(t / max(t.max(), 1e-6)).tolist()))
        sh.CreateOutput("out", Sdf.ValueTypeNames.Token)
        m.CreateSurfaceOutput("mdl").ConnectToSource(sh.ConnectableAPI(), "out")
        return m

    def noisy(kind, color, roughness, metallic=0.0):
        tex, tile = noise_texture(kind)
        return material(kind, color, roughness, metallic, texture=tex,
                        scale=[c * NOISE_GAIN for c in color[:3]], wrap="repeat"), tile

    def bind(prim, m):
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(m)

    def mesh(path, T16, pts, faces, uvs, normals):
        me = UsdGeom.Mesh.Define(stage, path)
        me.CreatePointsAttr([Gf.Vec3f(*p) for p in pts])
        me.CreateFaceVertexCountsAttr([len(f) for f in faces])
        me.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
        me.CreateNormalsAttr([Gf.Vec3f(*n) for n in normals])
        me.SetNormalsInterpolation("faceVarying")
        me.CreateSubdivisionSchemeAttr("none")
        st = UsdGeom.PrimvarsAPI(me).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
        st.Set(Vt.Vec2fArray([Gf.Vec2f(*u) for u in uvs]))
        UsdGeom.Xformable(me).AddTransformOp().Set(gfm(T16))
        return me

    def box_mesh(path, T16, size, tile):
        """Box centered at its origin; each face's UVs are its own coordinates in meters / tile, so
        the noise has the same physical scale on every surface (Blender uses object coordinates)."""
        hx, hy, hz = (s_ / 2 for s_ in size)
        pts, faces, uvs, nrm = [], [], [], []
        for ax in range(3):
            u_ax, v_ax = [i for i in range(3) if i != ax]
            for sign in (-1, 1):
                n = [0, 0, 0]
                n[ax] = sign
                quad = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
                # Counter-clockwise seen from outside: (u, v, n) must be right-handed.
                e_u, e_v = np.eye(3)[u_ax], np.eye(3)[v_ax]
                if np.dot(np.cross(e_u, e_v), n) < 0:
                    quad = quad[::-1]
                idx = []
                for qu, qv in quad:
                    p = [0.0, 0.0, 0.0]
                    p[ax] = sign * (hx, hy, hz)[ax]
                    p[u_ax] = qu * (hx, hy, hz)[u_ax]
                    p[v_ax] = qv * (hx, hy, hz)[v_ax]
                    idx.append(len(pts))
                    pts.append(p)
                    uvs.append((p[u_ax] / tile + 0.37 * ax, p[v_ax] / tile + 0.61 * sign))
                    nrm.append(n)
                faces.append(idx)
        return mesh(path, T16, pts, faces, uvs, nrm)

    def cyl_mesh(path, T16, radius, height, tile, sides=24):
        """Cylinder along +z centered at its origin, side only plus caps; UVs in meters / tile."""
        pts, faces, uvs, nrm = [], [], [], []
        for k in range(sides):
            a0, a1 = 2 * math.pi * k / sides, 2 * math.pi * (k + 1) / sides
            idx = []
            for ang, z in ((a0, -height / 2), (a1, -height / 2), (a1, height / 2), (a0, height / 2)):
                idx.append(len(pts))
                pts.append((radius * math.cos(ang), radius * math.sin(ang), z))
                uvs.append((ang * radius / tile, z / tile))
                nrm.append((math.cos(ang), math.sin(ang), 0))
            faces.append(idx)
        for sign in (-1, 1):
            idx = []
            order = range(sides) if sign > 0 else range(sides - 1, -1, -1)
            for k in order:
                ang = 2 * math.pi * k / sides
                idx.append(len(pts))
                p = (radius * math.cos(ang), radius * math.sin(ang), sign * height / 2)
                pts.append(p)
                uvs.append((p[0] / tile, p[1] / tile))
                nrm.append((0, 0, sign))
            faces.append(idx)
        return mesh(path, T16, pts, faces, uvs, nrm)

    def emissive(color, strength):
        k = ("emissive", tuple(round(c, 3) for c in color), round(strength, 2))
        if k not in mats:
            path = f"/World/Looks/m{len(mats)}"
            m = UsdShade.Material.Define(stage, path)
            sh = UsdShade.Shader.Define(stage, path + "/pbr")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0, 0, 0))
            # Blender's emission strength is radiance in W/(sr m^2) per unit color; same light scale.
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
                Gf.Vec3f(*[c * strength * a.light_scale * 683 / 100 for c in color[:3]]))  # as the dome light
            m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            mats[k] = m
        return mats[k]

    def box(path, T16, size, color, kind="diffuse", emission=1.0):
        if kind == "emissive":
            me = box_mesh(path, T16, size, 1.0)
            bind(me.GetPrim(), emissive(color, emission))
            return me
        bt = (man.get("venue") or {}).get("block_texture")
        if kind == "block" and bt:
            f_ = bt["file"] if os.path.isabs(bt["file"]) else os.path.join(base_dir, bt["file"])
            me = box_mesh(path, T16, size, bt["tile_m"])
            bind(me.GetPrim(), material("block", color, 0.85, texture=f_.replace("\\", "/"),
                                        scale=[c * bt["gain"] for c in color[:3]], wrap="repeat"))
            return me
        if kind == "glass":
            me = box_mesh(path, T16, size, 1.0)
            k_ = ("glass", tuple(round(c, 3) for c in color), None)
            fresh = k_ not in mats
            m_ = material("glass", color, 0.05, 0.0, 0.25)
            if fresh:
                glassify(m_, color)
            bind(me.GetPrim(), m_)
            return me
        m, tile = noisy(kind, color, *{"metal": (0.35, 0.85)}.get(kind, (0.8, 0.0)))
        me = box_mesh(path, T16, size, tile)
        bind(me.GetPrim(), m)
        return me

    def cylinder(path, T16, radius, height, color, kind="diffuse"):
        m, tile = noisy(kind, color, 0.9 if kind == "crowd" else 0.8)
        me = cyl_mesh(path, T16, radius, height, tile)
        bind(me.GetPrim(), m)
        return me

    def cad_colors(top, look):
        """A converted CAD's display colors as materials: known FIRST appearance colors become
        their material; other colors are sRGB, which the converter stores as linear albedo:
        converted, and capped. Returns (mapped, fixed) counts."""
        fixed = mapped = 0
        for q in Usd.PrimRange(top):
            hit = re.fullmatch(r"Color_([0-9A-Fa-f]{6})(_\d+)?", q.GetName()) if q.IsA(UsdShade.Material) else None
            if not hit:
                continue
            hexc = hit.group(1).upper()
            cls = look["color_classes"].get(hexc)
            if cls:
                if look["classes"][cls][3] < 1.0:
                    cls = "aluminum"  # a display color never makes a part clear: drawings and names do
                c, rough, metal, opac = look["classes"][cls]
                inp = {"diffuseColor": Gf.Vec3f(*map(float, c)), "roughness": float(rough), "metallic": float(metal),
                       "opacity": float(opac)}
                mapped += 1
            else:
                srgb = np.array([int(hexc[i:i + 2], 16) / 255 for i in (0, 2, 4)])
                lin = np.where(srgb <= 0.04045, srgb / 12.92, ((srgb + 0.055) / 1.055) ** 2.4)
                lin *= min(1.0, look["max_albedo"] / max(lin.max(), 1e-6))
                inp = {"diffuseColor": Gf.Vec3f(*map(float, lin)), "roughness": 0.5}
                fixed += 1
            mq = UsdShade.Material(q)
            sh = next((UsdShade.Shader(p) for p in Usd.PrimRange(q) if p.IsA(UsdShade.Shader)), None)
            for name, v in inp.items():
                i = mq.GetInput(name)
                if i:
                    i.Set(v)
                elif sh is not None:
                    tn = Sdf.ValueTypeNames.Color3f if name == "diffuseColor" else Sdf.ValueTypeNames.Float
                    si = sh.GetInput(name)
                    if not (si and si.HasConnectedSource()):
                        sh.CreateInput(name, tn).Set(v)
        return mapped, fixed

    def uninstance(q):
        """RTX takes an instance's materials from its prototype, ignoring bindings above it, so
        a body that gets its own material must not be instanced."""
        n = 0
        while True:
            inst = [p for p in Usd.PrimRange(q) if p.IsInstance()]
            if not inst:
                return n
            for p in inst:
                p.SetInstanceable(False)
            n += len(inst)

    def editable(q):
        """q, made editable: the instances above and below it expanded. Returns (prim, count)."""
        n = 0
        if q.IsInstanceProxy():
            top = q
            while top and not top.IsInstance():
                top = top.GetParent()
            n += uninstance(top)
            q = stage.GetPrimAtPath(q.GetPath())
        return q, n + uninstance(q)

    f = man["field"]
    L, W = f["length"], f["width"]
    ident = [1, 0, 0, L / 2, 0, 1, 0, W / 2, 0, 0, 1, -0.01, 0, 0, 0, 1]
    # The carpet texture (frcsim/carpet.py, matched to FIRST's photos): sRGB-encoded albedo.
    ct = f["carpet_texture"]
    ctex = (ct["file"] if os.path.isabs(ct["file"]) else os.path.join(base_dir, ct["file"])).replace("\\", "/")
    ext = f.get("carpet_extent")  # the venue's field carpet [x0, y0, x1, y1]; else 20 m around
    if ext:
        ident = [1, 0, 0, (ext[0] + ext[2]) / 2, 0, 1, 0, (ext[1] + ext[3]) / 2, 0, 0, 1, -0.01, 0, 0, 0, 1]
    carpet = box_mesh("/World/carpet", ident, (ext[2] - ext[0], ext[3] - ext[1], 0.02) if ext else (L + 40, W + 40, 0.02),
                      ct["tile_m"])
    bind(carpet.GetPrim(), material("carpet", (1, 1, 1), 0.95, texture=ctex, wrap="repeat"))
    # Tape lines, as in blender_scene.py. FIRST's CAD has its own (exact) tape.
    lines = [] if f.get("cad") else [((L / 2, 0.03), (L, 0.05)), ((L / 2, W - 0.03), (L, 0.05)), ((L / 2, W / 2), (0.05, W)),
             ((0.03, W / 2), (0.05, W)), ((L - 0.03, W / 2), (0.05, W))]
    for k, ((x, y), (sx, sy)) in enumerate(lines):
        tape = box_mesh(f"/World/tape{k}", [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, 0.001, 0, 0, 0, 1], (sx, sy, 0.002), 1.0)
        bind(tape.GetPrim(), material("tape", tuple(f["tape"]["white"]), 0.6))
    cad = f.get("cad")
    if cad:
        # FIRST's field CAD (converted to USD, stage units e.g. inches), placed by the transform the
        # alignment fitted. The wrapper carries that transform so the file's own transforms still
        # apply inside it. Its tag parts are deactivated: the manifest draws tags and panels.
        wrap = UsdGeom.Xform.Define(stage, "/World/fieldcad")
        wrap.AddTransformOp().Set(gfm(cad["T"]))
        inner = stage.DefinePrim("/World/fieldcad/cad", "Xform")
        inner.GetReferences().AddReference(cad["usd"].replace("\\", "/"))
        root = cad["default_prim"] or ""
        hidden = 0
        for path in cad["hide"]:
            q = stage.GetPrimAtPath("/World/fieldcad/cad" + path[len(root):])
            if q and q.IsValid():
                q.SetActive(False)
                hidden += 1
        # Appearance (frcsim/appearance.py, calibrated on FIRST's field photos): the CAD's colors
        # are display colors. Known FIRST appearance colors become their material; other colors are
        # sRGB, which the converter stores as linear albedo: converted, and capped.
        look = cad["appearance"]
        mapped, fixed = cad_colors(inner, look)
        # Drawn bodies and rule matches (appearance.cad_materials): shallow paths first, each bound on
        # its meshes directly, so a deeper path (a named part inside a drawn assembly) overrides.
        classes = {}
        uninstanced = 0
        for path, cls in sorted(cad.get("materials", {}).items(), key=lambda kv: kv[0].count("/")):
            q = stage.GetPrimAtPath("/World/fieldcad/cad" + path[len(root):])
            if not (q and q.IsValid()):
                continue
            q, n_ = editable(q)  # a named part inside an instance: expand the instance first
            uninstanced += n_
            if cls not in classes:
                c, rough, metal, opac = look["classes"][cls]
                classes[cls] = material("cad_" + cls, c, rough, metal, opac)
                if opac < 1.0:
                    glassify(classes[cls], c)
            for g in Usd.PrimRange(q):
                if g.IsA(UsdGeom.Gprim):
                    UsdShade.MaterialBindingAPI.Apply(g).Bind(classes[cls], UsdShade.Tokens.strongerThanDescendants)
        log(f"field CAD {os.path.basename(cad['usd'])}: hid {hidden} of {len(cad['hide'])} parts (tags, carpet), "
            f"{mapped} CAD colors as materials, {fixed} as albedo, {len(cad.get('materials', {}))} bodies by drawing material ({uninstanced} instances expanded), "
            f"alignment rms {cad['align_rms_m'] * 1000:.1f} mm")
    for k, o in enumerate(man["objects"]):
        if o["type"] == "cylinder":
            cylinder(f"/World/obj{k}", o["T"], max(o["size"][:2]) / 2, o["size"][2], o["color"])
        else:
            box(f"/World/obj{k}", o["T"], o["size"], o["color"], o.get("material", "diffuse"), o.get("emission", 1.0))
    for k, p in enumerate(man["crowd"]):
        x, y, z = p["position"]
        cylinder(f"/World/crowd{k}", [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1], p["radius"], p["height"], p["color"], "crowd")

    for t in man["tags"]:
        h = t["full_size"] / 2
        tag_mesh = UsdGeom.Mesh.Define(stage, f"/World/tag{t['id']}")
        tag_mesh.CreatePointsAttr([Gf.Vec3f(0, -h, -h), Gf.Vec3f(0, h, -h), Gf.Vec3f(0, h, h), Gf.Vec3f(0, -h, h)])
        tag_mesh.CreateFaceVertexCountsAttr([4])
        tag_mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        tag_mesh.CreateNormalsAttr([Gf.Vec3f(1, 0, 0)] * 4)
        tag_mesh.SetNormalsInterpolation("vertex")
        st = UsdGeom.PrimvarsAPI(tag_mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
        st.Set(Vt.Vec2fArray([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)]))
        UsdGeom.Xformable(tag_mesh).AddTransformOp().Set(gfm(t["T"]))
        tex = t["texture"] if os.path.isabs(t["texture"]) else os.path.join(base_dir, t["texture"])
        bind(tag_mesh.GetPrim(), material("tag", (1, 1, 1), 0.7, texture=tex.replace("\\", "/")))

    def aim_matrix(pos, aim):
        """World transform whose -Z looks from pos to aim (USD lights and cameras look down -Z)."""
        d = np.asarray(aim, float) - np.asarray(pos, float)
        z = -d / np.linalg.norm(d)
        up = np.array([0, 0, 1.0]) if abs(z[2]) < 0.99 else np.array([0, 1.0, 0])
        x = np.cross(up, z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        T = np.eye(4)
        T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, pos
        return T.reshape(-1).tolist()

    # Blender's world background (radiance = color * strength) as a dome light, converted with the
    # same factor as the lamps below.
    w = man.get("world", {})
    if w.get("strength", 0) > 0:
        dome = UsdLux.DomeLight.Define(stage, "/World/sky")
        dome.CreateIntensityAttr(a.light_scale * w["strength"] * 683 / 100)
        dome.CreateColorAttr(Gf.Vec3f(*w["color"][:3]))

    for k, li in enumerate(man["lights"]):
        path = f"/World/light{k}"
        kind = li["kind"]
        if kind == "area":
            lt = UsdLux.RectLight.Define(stage, path)
            lt.CreateWidthAttr(li["size"])
            lt.CreateHeightAttr(li["size"])
            area = li["size"] ** 2
        elif kind == "sun":
            lt = UsdLux.DistantLight.Define(stage, path)
            area = 1.0
        else:
            lt = UsdLux.SphereLight.Define(stage, path)
            lt.CreateRadiusAttr(li["size"])
            area = 4 * math.pi * li["size"] ** 2
            if kind == "spot":
                sh = UsdLux.ShapingAPI.Apply(lt.GetPrim())
                sh.CreateShapingConeAngleAttr(math.degrees(li.get("spot_angle", math.radians(30))) / 2)
                sh.CreateShapingConeSoftnessAttr(0.3)
        # Radiance from power: W / (area * pi); USD intensity is radiance-like (nits).
        lt.CreateIntensityAttr(a.light_scale * li.get("power", li.get("strength", 1.0)) / (area * math.pi) * 683 / 100)
        lt.CreateColorAttr(Gf.Vec3f(*li["color"]))
        UsdGeom.Xformable(lt).AddTransformOp().Set(gfm(aim_matrix(li["position"], li["aim"])))

    def decal(path, T16, png, rough=0.5, cutout=False):
        """A printed quad (sticker, bumper number): unit square scaled by its pose's x/y columns.
        cutout: a cut vinyl decal, transparent where its texture's alpha is."""
        pts = [(-0.5, -0.5, 0), (0.5, -0.5, 0), (0.5, 0.5, 0), (-0.5, 0.5, 0)]
        me = mesh(path, T16, pts, [[0, 1, 2, 3]], [(0, 0), (1, 0), (1, 1), (0, 1)], [(0, 0, 1)] * 4)
        bind(me.GetPrim(), material("decal", (1, 1, 1), rough, texture=png.replace("\\", "/"), cutout=cutout))
        return me

    def pose_np(prim_matrix):
        return np.array(prim_matrix, dtype=float).T  # USD row-vector matrix -> column convention

    def joint_motion(m, v):
        """frcsim.robots.joint_motion: a mechanism's 4x4 motion in the robot frame at v in 0..1."""
        lo_, hi_ = m["range"]
        q_ = lo_ + (hi_ - lo_) * float(v)
        ax = np.asarray(m["axis"], float)
        ax /= np.linalg.norm(ax)
        M = np.eye(4)
        if m["type"] == "slide":
            M[:3, 3] = ax * q_
            return M
        th = math.radians(q_)
        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
        Rm = np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K
        pv = np.asarray(m["pivot"], float)
        M[:3, :3] = Rm
        M[:3, 3] = pv - Rm @ pv
        return M

    def robot_model(k, o):
        """A published robot's CAD (frcsim/robots.py): placed in the robot frame, colors as
        materials, alliance bumpers (the CAD's, or drawn around the frame) with the team number,
        clear parts and added polycarbonate panels as glass, sponsor stickers. Returns the prim
        moved each frame and its mechanisms: [(joint index, prim, op, local0, parent->robot)]."""
        r = o["robot"]
        top_ = UsdGeom.Xform.Define(stage, f"/World/robot{k}")
        top_.AddTransformOp().Set(gfm([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, -50, 0, 0, 0, 1]))
        place = UsdGeom.Xform.Define(stage, f"/World/robot{k}/place")
        place.AddTransformOp().Set(gfm(np.asarray(r["T_robot_cad"]).reshape(-1)))
        cadp = stage.DefinePrim(f"/World/robot{k}/place/cad", "Xform")
        cadp.GetReferences().AddReference(r["usd"].replace("\\", "/"))
        rootp = r["default_prim"]

        def at(path):
            q_ = stage.GetPrimAtPath(f"/World/robot{k}/place/cad" + path[len(rootp):])
            return q_ if q_ and q_.IsValid() else None

        for path in r.get("hide", []):
            q_ = at(path)
            if q_ is not None:
                q_.SetActive(False)
        cad_colors(cadp, man["robot_look"])
        fabric = noisy("robot", r["fabric"], 0.9)[0]
        for path in r["bumpers"]:
            q_ = at(path)
            if q_ is None:
                continue
            q_, _ = editable(q_)
            for g in Usd.PrimRange(q_):
                if g.IsA(UsdGeom.Gprim):
                    UsdShade.MaterialBindingAPI.Apply(g).Bind(fabric, UsdShade.Tokens.strongerThanDescendants)
        if r["bumpers_drawn"]:
            (x0, y0, z0), (x1, y1, z1) = r["bumper_box"]
            d = 0.085
            zc, hz = (z0 + z1) / 2, z1 - z0
            for j, (cx, cy, sx, sy) in enumerate((((x0 + x1) / 2, y0 + d / 2, x1 - x0, d), ((x0 + x1) / 2, y1 - d / 2, x1 - x0, d),
                                                  (x0 + d / 2, (y0 + y1) / 2, d, y1 - y0 - 2 * d), (x1 - d / 2, (y0 + y1) / 2, d, y1 - y0 - 2 * d))):
                box(f"/World/robot{k}/bumper{j}", [1, 0, 0, cx, 0, 1, 0, cy, 0, 0, 1, zc, 0, 0, 0, 1], (sx, sy, hz), r["fabric"], "robot")
        glass_m = material("glass", (0.9, 0.92, 0.95), 0.05, 0.0, 0.25)
        if not glass_m.GetPrim().GetChild("omniglass"):
            glassify(glass_m, (0.9, 0.92, 0.95))
        for path in r["polycarbonate"]:
            q_ = at(path)
            if q_ is None:
                continue
            q_, _ = editable(q_)
            for g in Usd.PrimRange(q_):
                if g.IsA(UsdGeom.Gprim):
                    UsdShade.MaterialBindingAPI.Apply(g).Bind(glass_m, UsdShade.Tokens.strongerThanDescendants)
        for j, pn in enumerate(r["panels"]):
            box(f"/World/robot{k}/poly{j}", np.asarray(pn["T"]).reshape(-1), pn["size"], (0.9, 0.92, 0.95), "glass")
        for j, dc in enumerate(r["numbers"]):
            decal(f"/World/robot{k}/number{j}", np.asarray(dc["T"]).reshape(-1), dc["png"], 0.9)
        for j, dc in enumerate(r["stickers"]):
            decal(f"/World/robot{k}/sticker{j}", np.asarray(dc["T"]).reshape(-1), dc["png"], 0.35, cutout=True)
        mechs = []
        xc_ = UsdGeom.XformCache()
        T_place = np.asarray(r["T_robot_cad"], float)
        for m in r["mechanisms"]:
            ji = r["joints"].index(m["joint"])
            for path in m["paths"]:
                q_ = at(path)
                if q_ is None:
                    continue
                q_, _ = editable(q_)
                xf = UsdGeom.Xformable(q_)
                L0 = pose_np(xf.GetLocalTransformation())
                PR = T_place @ pose_np(xc_.ComputeRelativeTransform(q_.GetParent(), place.GetPrim())[0])
                xf.ClearXformOpOrder()
                op = xf.AddTransformOp(UsdGeom.XformOp.PrecisionDouble, "mech")
                op.Set(gfm(L0.reshape(-1)))
                mechs.append((ji, m, op, L0, PR, np.linalg.inv(PR)))
        log(f"robot{k}: {r['model']} ({r['alliance']} {r['team']}), {len(r['stickers'])} stickers, "
            f"{len(r['panels'])} added polycarbonate panels, {len(mechs)} moving parts")
        return top_, mechs

    occ, occ_mechs = [], []
    for k, o in enumerate(man["occluders"]):
        if o.get("robot"):
            ob, mechs = robot_model(k, o)
        else:
            ob, mechs = box(f"/World/robot{k}", [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, -50, 0, 0, 0, 1], o["size"], o["color"], "robot"), []
        occ.append(ob)
        occ_mechs.append(mechs)

    cams = []
    rps = []
    focal = 20.0
    cam_list = man.get("cameras") or [cam, cam]  # a heterogeneous pair: each camera its own model
    shutters = man.get("shutters") or [man["shutter"], man["shutter"]]
    for i in (0, 1):
        ci = cam_list[i]
        c = UsdGeom.Camera.Define(stage, f"/World/cam{i}")
        c.CreateFocalLengthAttr(focal)
        c.CreateHorizontalApertureAttr(ci["width"] * focal / ci["fx"])
        c.CreateVerticalApertureAttr(ci["height"] * focal / ci["fy"])
        c.CreateHorizontalApertureOffsetAttr(0.0)
        c.CreateVerticalApertureOffsetAttr(0.0)
        c.CreateClippingRangeAttr(Gf.Vec2f(0.03, 300.0))
        UsdGeom.Xformable(c).AddTransformOp()
        cams.append(c)
        rp = rep.create.render_product(str(c.GetPath()), (ci["width"], ci["height"]), force_new=True)
        ann = rep.AnnotatorRegistry.get_annotator("HdrColor")
        ann.attach(rp)
        rps.append(ann)

    if a.save_usd:
        stage.GetRootLayer().Export(a.save_usd)
    flip = np.diag([1.0, -1.0, -1.0, 1.0])  # OpenCV optical -> USD camera (-Z forward, +Y up)
    frames = man["frames"][a.start:a.stop]
    log(f"scene built in {time.time() - t0:.1f} s: renderer {a.renderer}, {len(frames)} frames")
    for i in (0, 1):
        os.makedirs(os.path.join(a.out, f"cam{i}"), exist_ok=True)

    def srgb16(lin):
        x = np.clip(lin, 0, 1)
        e = np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)
        return (e * 65535 + 0.5).astype(np.uint16)

    headroom = man["render"].get("raw_headroom", 1.0)

    def save(path, total, count):
        _write_png16(path, srgb16(total / count / headroom))

    saver = ThreadPoolExecutor(max_workers=SAVE_THREADS)
    unsaved = collections.deque()
    t1 = time.time()
    for n, fr in enumerate(frames):
        # Motion blur: average the HDR image over the exposure's sub-sample poses (as Blender does),
        # splitting the path-tracing subframes among them so the cost stays about the same.
        subs = [min(fr["sub"], key=lambda s_: abs(s_["dt"]))] if a.no_motion_blur else fr["sub"]
        per = max(1, round(a.subframes / len(subs)))
        acc = [None, None]
        # Rolling shutter (RTX has none): a rolling camera renders its rows in bands, band b at its
        # rows' time, keeping that band's rows. One pass renders a global-shutter camera's next
        # exposure sub-sample and a rolling camera's next band together; the band's own exposure
        # offset rotates through the sub-samples (stratified), so a frame costs max(subs, bands)
        # passes, not subs * bands.
        nb = max([len(b_) for sb in subs for b_ in (sb.get("bands") or []) if b_] or [0])
        rolling = [any((sb.get("bands") or [None, None])[i] for sb in subs) for i in (0, 1)]
        passes = max(len(subs), nb)
        counts = [0, 0]
        for p_ in range(passes):
            sb = subs[p_] if p_ < len(subs) else subs[len(subs) // 2]
            for ob, T in zip(occ, sb["occluders"]):
                UsdGeom.Xformable(ob).GetOrderedXformOps()[0].Set(gfm(T))
            for mechs, jv in zip(occ_mechs, sb.get("occluder_joints") or [[]] * len(occ)):
                for ji, m, op, L0, PR, PRi in mechs:
                    op.Set(gfm((PRi @ joint_motion(m, jv[ji]) @ PR @ L0).reshape(-1)))
            take = [False, False]
            for i in (0, 1):
                if rolling[i]:
                    T = np.asarray(subs[p_ % len(subs)]["bands"][i][p_ % nb]).reshape(4, 4) @ flip
                    take[i] = p_ < nb
                elif p_ < len(subs):
                    T = np.asarray(sb["cams"][i]).reshape(4, 4) @ flip
                    take[i] = True
                else:
                    continue
                set_xform(cams[i].GetPrim(), gfm(T.reshape(-1).tolist()))
            rep.orchestrator.step(rt_subframes=per, delta_time=0.0)
            for i in (0, 1):
                if not take[i]:
                    continue
                data = np.asarray(rps[i].get_data())[..., :3].astype(np.float64)  # linear RGB
                if rolling[i]:
                    h_ = data.shape[0]
                    r0, r1 = h_ * p_ // nb, h_ * (p_ + 1) // nb
                    if acc[i] is None:
                        acc[i] = np.zeros_like(data)
                    acc[i][r0:r1] = data[r0:r1]
                else:
                    acc[i] = data if acc[i] is None else acc[i] + data
                    counts[i] += 1
        for i in (0, 1):
            while len(unsaved) >= MAX_UNSAVED:
                unsaved.popleft().result()  # result() raises if the save failed
            unsaved.append(saver.submit(save, os.path.join(a.out, f"cam{i}", f"{fr['index']:06d}.png"),
                                        acc[i], 1 if rolling[i] else counts[i]))
        if n % 20 == 0 or n == len(frames) - 1:
            log(f"frame {n + 1}/{len(frames)} ({(time.time() - t1) / (n + 1):.2f} s per stereo frame)")
    for f in unsaved:  # app.close() ends the process: every image must be on disk first
        f.result()
    log(f"rendered {len(frames)} stereo frames in {time.time() - t1:.1f} s")
    app.close()


def _write_png16(path, rgb16):
    """16-bit RGB PNG without OpenCV (not in Isaac Sim's Python): zlib + struct."""
    import struct
    import zlib

    import numpy as np

    h, w, _ = rgb16.shape
    raw = b"".join(b"\x00" + rgb16[y].astype(">u2").tobytes() for y in range(h))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n")
        f.write(chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 16, 2, 0, 0, 0)))
        f.write(chunk(b"IDAT", zlib.compress(raw, 3)))
        f.write(chunk(b"IEND", b""))


if __name__ == "__main__":
    main()
