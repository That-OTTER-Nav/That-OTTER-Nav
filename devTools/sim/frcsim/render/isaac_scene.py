"""Isaac Sim side of the renderer: builds the manifest's scene as USD and renders both cameras
with RTX through Replicator. Runs in Isaac Sim's own Python (the D:/isaac-sim venv), with no
frcsim imports:

    python isaac_scene.py --manifest M.json --out RAW_DIR [--start N] [--stop M]

Writes RAW_DIR/cam{0,1}/{frame:06d}.png in the same format as the Blender backend (16-bit RGB,
sRGB-encoded linear light, padded camera resolution), so the frcsim post-processing is shared.

Matching the Blender backend: surfaces carry the same fractal-noise albedo modulation (Blender's
procedural noise shaders are baked here into tileable textures with the same spatial scales and
ramps, on meshes with metric UVs), the carpet is frcsim/carpet.py's texture with tape lines, and
motion blur averages the frame's sub-sample poses across the exposure. Not yet: rolling shutter.
Light intensities are scaled by LIGHT_SCALE, calibrated against Blender (see README).
"""

import argparse
import json
import math
import os
import re
import sys
import time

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
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, Vt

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


    def material(key, color, roughness=0.8, metallic=0.0, opacity=1.0, texture=None, scale=None, wrap="clamp"):
        k = (key, tuple(round(c, 3) for c in color), texture)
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
        else:
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color[:3]))
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        mats[k] = m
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

    def box(path, T16, size, color, kind="diffuse"):
        if kind == "glass":
            me = box_mesh(path, T16, size, 1.0)
            bind(me.GetPrim(), material("glass", color, 0.05, 0.0, 0.25))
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

    f = man["field"]
    L, W = f["length"], f["width"]
    ident = [1, 0, 0, L / 2, 0, 1, 0, W / 2, 0, 0, 1, -0.01, 0, 0, 0, 1]
    # The carpet texture (frcsim/carpet.py, matched to FIRST's photos): sRGB-encoded albedo.
    ct = f["carpet_texture"]
    ctex = (ct["file"] if os.path.isabs(ct["file"]) else os.path.join(base_dir, ct["file"])).replace("\\", "/")
    carpet = box_mesh("/World/carpet", ident, (L + 40, W + 40, 0.02), ct["tile_m"])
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
        fixed = mapped = 0
        for q in Usd.PrimRange(inner):
            hit = re.fullmatch(r"Color_([0-9A-Fa-f]{6})(_\d+)?", q.GetName()) if q.IsA(UsdShade.Material) else None
            if not hit:
                continue
            hexc = hit.group(1).upper()
            cls = look["color_classes"].get(hexc)
            if cls:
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

        classes = {}
        uninstanced = 0
        for path, cls in cad.get("materials", {}).items():
            q = stage.GetPrimAtPath("/World/fieldcad/cad" + path[len(root):])
            if not (q and q.IsValid()) or q.IsInstanceProxy():
                continue
            uninstanced += uninstance(q)
            if cls not in classes:
                c, rough, metal, opac = look["classes"][cls]
                classes[cls] = material("cad_" + cls, c, rough, metal, opac)
            UsdShade.MaterialBindingAPI.Apply(q).Bind(classes[cls], UsdShade.Tokens.strongerThanDescendants)
        log(f"field CAD {os.path.basename(cad['usd'])}: hid {hidden} of {len(cad['hide'])} parts (tags, carpet), "
            f"{mapped} CAD colors as materials, {fixed} as albedo, {len(cad.get('materials', {}))} bodies by drawing material ({uninstanced} instances expanded), "
            f"alignment rms {cad['align_rms_m'] * 1000:.1f} mm")
    for k, o in enumerate(man["objects"]):
        if o["type"] == "cylinder":
            cylinder(f"/World/obj{k}", o["T"], max(o["size"][:2]) / 2, o["size"][2], o["color"])
        else:
            box(f"/World/obj{k}", o["T"], o["size"], o["color"], o.get("material", "diffuse"))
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

    occ = []
    for k, o in enumerate(man["occluders"]):
        occ.append(box(f"/World/robot{k}", [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, -50, 0, 0, 0, 1], o["size"], o["color"], "robot"))

    cams = []
    rps = []
    focal = 20.0
    for i in (0, 1):
        c = UsdGeom.Camera.Define(stage, f"/World/cam{i}")
        c.CreateFocalLengthAttr(focal)
        c.CreateHorizontalApertureAttr(cam["width"] * focal / cam["fx"])
        c.CreateVerticalApertureAttr(cam["height"] * focal / cam["fy"])
        c.CreateHorizontalApertureOffsetAttr(0.0)
        c.CreateVerticalApertureOffsetAttr(0.0)
        c.CreateClippingRangeAttr(Gf.Vec2f(0.03, 300.0))
        UsdGeom.Xformable(c).AddTransformOp()
        cams.append(c)
        rp = rep.create.render_product(str(c.GetPath()), (cam["width"], cam["height"]), force_new=True)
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

    t1 = time.time()
    for n, fr in enumerate(frames):
        # Motion blur: average the HDR image over the exposure's sub-sample poses (as Blender does),
        # splitting the path-tracing subframes among them so the cost stays about the same.
        subs = [min(fr["sub"], key=lambda s_: abs(s_["dt"]))] if a.no_motion_blur else fr["sub"]
        per = max(1, round(a.subframes / len(subs)))
        acc = [None, None]
        for sb in subs:
            for i in (0, 1):
                T = np.asarray(sb["cams"][i]).reshape(4, 4) @ flip
                set_xform(cams[i].GetPrim(), gfm(T.reshape(-1).tolist()))
            for ob, T in zip(occ, sb["occluders"]):
                UsdGeom.Xformable(ob).GetOrderedXformOps()[0].Set(gfm(T))
            rep.orchestrator.step(rt_subframes=per, delta_time=0.0)
            for i in (0, 1):
                data = np.asarray(rps[i].get_data())[..., :3].astype(np.float64)  # linear RGB
                acc[i] = data if acc[i] is None else acc[i] + data
        for i in (0, 1):
            _write_png16(os.path.join(a.out, f"cam{i}", f"{fr['index']:06d}.png"), srgb16(acc[i] / len(subs)))
        if n % 20 == 0 or n == len(frames) - 1:
            log(f"frame {n + 1}/{len(frames)} ({(time.time() - t1) / (n + 1):.2f} s per stereo frame)")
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
