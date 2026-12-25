"""Blender side of the renderer: builds the scene from a frcsim manifest and renders both cameras.

Runs inside Blender's bundled Python (no frcsim imports, no venv packages):

    blender -b --factory-startup --python blender_scene.py -- --manifest M.json --out RAW_DIR

Writes RAW_DIR/cam{0,1}/{frame:06d}.png: 16-bit RGB, Standard view transform (sRGB-encoded scene
linear, no tone curve), at the manifest's padded camera resolution. frcsim post-processing turns
these into sensor images. Uses Cycles on the GPU (OptiX when available) or EEVEE.

The scene: carpet with tape lines, perimeter walls and polycarbonate, the structures behind each
tag, AprilTags (image textures), clutter, stands with a crowd, background banners, lights, other
robots (occluders, animated), and the two cameras animated over each frame's exposure window so
Cycles motion blur (and the rolling-shutter toggle) see the true motion.
"""

import argparse
import json
import math
import os
import sys
import time

import bpy
from mathutils import Matrix, Vector

CV_TO_BLENDER_CAM = Matrix(((1, 0, 0, 0), (0, -1, 0, 0), (0, 0, -1, 0), (0, 0, 0, 1)))


def log(msg):
    print(f"[frcsim] {msg}", flush=True)


def mat(T16):
    return Matrix([T16[0:4], T16[4:8], T16[8:12], T16[12:16]])


# ---------------------------------------------------------------- materials

def _bsdf(mat_):
    return mat_.node_tree.nodes.get("Principled BSDF")


def _set_input(node, names, value):
    for n in names:
        if n in node.inputs:
            node.inputs[n].default_value = value
            return


def material_objcolor(name, roughness=0.8, metallic=0.0, texture=True, noise_scale=6.0, transmission=0.0):
    """Base color = object color, modulated by noise so flat surfaces carry trackable texture."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    b = _bsdf(m)
    _set_input(b, ["Roughness"], roughness)
    _set_input(b, ["Metallic"], metallic)
    if transmission:
        _set_input(b, ["Transmission Weight", "Transmission"], transmission)
        _set_input(b, ["IOR"], 1.58)
    info = nt.nodes.new("ShaderNodeObjectInfo")
    if texture:
        tc = nt.nodes.new("ShaderNodeTexCoord")
        noise = nt.nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = noise_scale
        _set_input(noise, ["Detail"], 8.0)
        nt.links.new(tc.outputs["Object"], noise.inputs["Vector"])
        ramp = nt.nodes.new("ShaderNodeMapRange")
        ramp.inputs["From Min"].default_value = 0.3
        ramp.inputs["From Max"].default_value = 0.7
        ramp.inputs["To Min"].default_value = 0.55
        ramp.inputs["To Max"].default_value = 1.15
        nt.links.new(noise.outputs["Fac"], ramp.inputs["Value"])
        mul = nt.nodes.new("ShaderNodeVectorMath")
        mul.operation = "MULTIPLY"
        nt.links.new(info.outputs["Color"], mul.inputs[0])
        nt.links.new(ramp.outputs["Result"], mul.inputs[1])
        nt.links.new(mul.outputs["Vector"], b.inputs["Base Color"])
    else:
        nt.links.new(info.outputs["Color"], b.inputs["Base Color"])
    return m


def material_carpet(path, tile_m):
    """frcsim/carpet.py's texture (sRGB albedo, matched to FIRST's photos), repeated every tile_m
    meters in object coordinates."""
    m = bpy.data.materials.new("carpet")
    m.use_nodes = True
    nt = m.node_tree
    b = _bsdf(m)
    _set_input(b, ["Roughness"], 0.95)
    tc = nt.nodes.new("ShaderNodeTexCoord")
    mapping = nt.nodes.new("ShaderNodeMapping")
    mapping.inputs["Scale"].default_value = (1.0 / tile_m, 1.0 / tile_m, 1.0)
    nt.links.new(tc.outputs["Object"], mapping.inputs["Vector"])
    tex = nt.nodes.new("ShaderNodeTexImage")
    tex.image = bpy.data.images.load(path, check_existing=True)
    tex.image.colorspace_settings.name = "sRGB"
    tex.interpolation = "Cubic"
    tex.extension = "REPEAT"
    nt.links.new(mapping.outputs["Vector"], tex.inputs["Vector"])
    nt.links.new(tex.outputs["Color"], b.inputs["Base Color"])
    return m


def clear_glass(materials):
    """The baked CAD's translucent classes (polycarbonate: preview-surface opacity < 1) become clear
    glass: full transmission, IOR 1.58. Blender's USD importer turns opacity into alpha (older
    versions) or into transmission 1 - opacity (5.x); either leaves a partly opaque white sheet that
    grays everything behind it."""
    n = 0
    for m in materials:
        if not m.use_nodes:
            continue
        b = next((x for x in m.node_tree.nodes if x.type == "BSDF_PRINCIPLED"), None)
        if b is None:
            continue
        tr = next((b.inputs[k] for k in ("Transmission Weight", "Transmission") if k in b.inputs), None)
        alpha_cut = not b.inputs["Alpha"].is_linked and b.inputs["Alpha"].default_value < 0.99
        partial = tr is not None and not tr.is_linked and 0.01 < tr.default_value < 0.999
        if not (alpha_cut or partial):
            continue
        if hasattr(m, "surface_render_method"):
            m.surface_render_method = "DITHERED"
        b.inputs["Alpha"].default_value = 1.0
        _set_input(b, ["Transmission Weight", "Transmission"], 1.0)
        _set_input(b, ["IOR"], 1.58)
        _set_input(b, ["Roughness"], 0.02)
        c = b.inputs["Base Color"].default_value
        mx = max(c[0], c[1], c[2], 1e-6)
        b.inputs["Base Color"].default_value = (c[0] / mx, c[1] / mx, c[2] / mx, 1.0)
        n += 1
    print(f"[blender_scene] {n} CAD materials as clear glass")


def material_block(path, tile_m, gain):
    """venue.py's block-wall multiplier (linear, stored / gain) times the object color, box-projected
    in object coordinates so every wall face gets horizontal courses."""
    m = bpy.data.materials.new("block")
    m.use_nodes = True
    nt = m.node_tree
    b = _bsdf(m)
    _set_input(b, ["Roughness"], 0.85)
    tc = nt.nodes.new("ShaderNodeTexCoord")
    mapping = nt.nodes.new("ShaderNodeMapping")
    mapping.inputs["Scale"].default_value = (1.0 / tile_m,) * 3
    nt.links.new(tc.outputs["Object"], mapping.inputs["Vector"])
    tex = nt.nodes.new("ShaderNodeTexImage")
    tex.image = bpy.data.images.load(path, check_existing=True)
    tex.image.colorspace_settings.name = "Non-Color"
    tex.extension = "REPEAT"
    tex.projection = "BOX"
    tex.projection_blend = 0.05
    nt.links.new(mapping.outputs["Vector"], tex.inputs["Vector"])
    info = nt.nodes.new("ShaderNodeObjectInfo")
    mul = nt.nodes.new("ShaderNodeVectorMath")
    mul.operation = "MULTIPLY"
    nt.links.new(info.outputs["Color"], mul.inputs[0])
    nt.links.new(tex.outputs["Color"], mul.inputs[1])
    sc = nt.nodes.new("ShaderNodeVectorMath")
    sc.operation = "SCALE"
    sc.inputs["Scale"].default_value = gain
    nt.links.new(mul.outputs["Vector"], sc.inputs[0])
    nt.links.new(sc.outputs["Vector"], b.inputs["Base Color"])
    return m


def material_image(name, path):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    b = _bsdf(m)
    _set_input(b, ["Roughness"], 0.7)
    _set_input(b, ["Specular IOR Level", "Specular"], 0.2)
    tex = nt.nodes.new("ShaderNodeTexImage")
    tex.image = bpy.data.images.load(path, check_existing=True)
    tex.interpolation = "Closest"
    tex.extension = "CLIP"
    nt.links.new(tex.outputs["Color"], b.inputs["Base Color"])
    return m


def material_emission(name, color, strength):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    for n in list(nt.nodes):
        if n.type != "OUTPUT_MATERIAL":
            nt.nodes.remove(n)
    e = nt.nodes.new("ShaderNodeEmission")
    e.inputs["Color"].default_value = (*color, 1)
    e.inputs["Strength"].default_value = strength
    nt.links.new(e.outputs["Emission"], nt.nodes["Material Output"].inputs["Surface"])
    return m


# ---------------------------------------------------------------- geometry

def mesh_box(name, sx, sy, sz):
    x, y, z = sx / 2, sy / 2, sz / 2
    v = [(-x, -y, -z), (x, -y, -z), (x, y, -z), (-x, y, -z), (-x, -y, z), (x, -y, z), (x, y, z), (-x, y, z)]
    f = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    me = bpy.data.meshes.new(name)
    me.from_pydata(v, [], f)
    me.update()
    return me


def mesh_cylinder(name, r, h, n=12):
    v = []
    for zz in (-h / 2, h / 2):
        for k in range(n):
            a = 2 * math.pi * k / n
            v.append((r * math.cos(a), r * math.sin(a), zz))
    f = [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))]
    f += [(k, (k + 1) % n, n + (k + 1) % n, n + k) for k in range(n)]
    me = bpy.data.meshes.new(name)
    me.from_pydata(v, [], f)
    me.update()
    return me


def mesh_tag(name, full):
    """Quad in the tag frame (x out of the face): UV (0,0) at the viewer's bottom-left."""
    h = full / 2
    me = bpy.data.meshes.new(name)
    me.from_pydata([(0, -h, -h), (0, h, -h), (0, h, h), (0, -h, h)], [], [(0, 1, 2, 3)])
    uv = me.uv_layers.new(name="UVMap")
    for loop, (u, v) in zip(me.loops, [(0, 0), (1, 0), (1, 1), (0, 1)]):
        uv.data[loop.index].uv = (u, v)
    me.update()
    return me


def add_object(name, mesh, T=None, color=None, material=None, coll=None):
    ob = bpy.data.objects.new(name, mesh)
    (coll or bpy.context.scene.collection).objects.link(ob)
    if T is not None:
        ob.matrix_world = T
    if color is not None:
        ob.color = (*color[:3], 1.0)
    if material is not None:
        ob.data.materials.append(material)
    return ob


def look_rotation(pos, aim):
    """Rotation whose -Z axis points from pos to aim (lights and cameras look down -Z)."""
    d = (Vector(aim) - Vector(pos)).normalized()
    return d.to_track_quat("-Z", "Y").to_matrix().to_4x4()


# ---------------------------------------------------------------- scene

def setup_render(scene, man, out_w, out_h):
    r = man["render"]
    engine = r.get("engine", "cycles").lower()
    scene.render.resolution_x = out_w
    scene.render.resolution_y = out_h
    scene.render.resolution_percentage = 100
    scene.render.pixel_aspect_x = scene.render.pixel_aspect_y = 1.0
    fps = man["shutter"]["fps"]
    scene.render.fps = max(1, int(round(fps)))
    scene.render.fps_base = scene.render.fps / fps
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.color_depth = "16"
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    # Linear / raw_headroom, so highlights survive the PNG's clip at 1.0 (manifest.RAW_HEADROOM).
    scene.view_settings.exposure = -math.log2(float(man["render"].get("raw_headroom", 1.0)))
    scene.view_settings.gamma = 1.0
    scene.render.use_persistent_data = True
    sh = man["shutter"]
    window = sh["exposure_s"] + sh["readout_s"]
    scene.render.use_motion_blur = bool(sh["motion_blur"])
    if sh["motion_blur"]:
        scene.render.motion_blur_shutter = window * fps
    device = "CPU"
    if engine == "cycles":
        scene.render.engine = "CYCLES"
        cyc = scene.cycles
        prefs = bpy.context.preferences.addons["cycles"].preferences
        for kind in ("OPTIX", "CUDA", "HIP", "ONEAPI", "METAL"):
            try:
                prefs.compute_device_type = kind
            except TypeError:
                continue
            prefs.get_devices()
            devs = [d for d in prefs.devices if d.type == kind]
            if devs:
                for d in prefs.devices:
                    d.use = d.type == kind
                device = kind
                break
        cyc.device = "GPU" if device != "CPU" else "CPU"
        cyc.samples = int(r.get("samples", 32))
        cyc.use_adaptive_sampling = True
        cyc.use_denoising = bool(r.get("denoise", True))
        if cyc.use_denoising:
            cyc.denoiser = "OPTIX" if device == "OPTIX" else "OPENIMAGEDENOISE"
        cyc.max_bounces = 4
        cyc.diffuse_bounces = 2
        cyc.glossy_bounces = 2
        cyc.transmission_bounces = 4
        cyc.seed = int(man.get("seed", 0)) & 0x7FFFFFFF
        cyc.use_animated_seed = True
        if sh["motion_blur"]:
            for attr, val in (("motion_blur_position", "CENTER"),):
                if hasattr(cyc, attr):
                    setattr(cyc, attr, val)
                elif hasattr(scene.render, attr):
                    setattr(scene.render, attr, val)
            if sh["rolling"]:
                cyc.rolling_shutter_type = "TOP"
                cyc.rolling_shutter_duration = sh["exposure_s"] / window
    else:
        for name in ("BLENDER_EEVEE", "BLENDER_EEVEE_NEXT"):
            try:
                scene.render.engine = name
                break
            except TypeError:
                continue
        device = "GPU (EEVEE)"
        try:
            scene.eevee.taa_render_samples = int(r.get("samples", 32))
        except AttributeError:
            pass
    if hasattr(scene.render, "motion_blur_position") and sh["motion_blur"]:
        scene.render.motion_blur_position = "CENTER"
    return device


def build_scene(man, base_dir):
    scene = bpy.context.scene
    for ob in list(bpy.data.objects):
        bpy.data.objects.remove(ob, do_unlink=True)
    f = man["field"]
    L, W = f["length"], f["width"]

    world = bpy.data.worlds.new("world")
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    bg.inputs["Color"].default_value = (*man["world"]["color"], 1)
    bg.inputs["Strength"].default_value = man["world"]["strength"]
    scene.world = world

    ct = f["carpet_texture"]
    carpet = material_carpet(ct["file"] if os.path.isabs(ct["file"]) else os.path.join(base_dir, ct["file"]), ct["tile_m"])
    ext = f.get("carpet_extent")  # the venue's field carpet [x0, y0, x1, y1]; else 20 m around
    if ext:
        floor = add_object("carpet", mesh_box("carpet", ext[2] - ext[0], ext[3] - ext[1], 0.02),
                           Matrix.Translation(((ext[0] + ext[2]) / 2, (ext[1] + ext[3]) / 2, -0.01)), material=carpet)
    else:
        floor = add_object("carpet", mesh_box("carpet", L + 40, W + 40, 0.02), Matrix.Translation((L / 2, W / 2, -0.01)), material=carpet)
    floor.data.polygons.foreach_set("use_smooth", [False] * len(floor.data.polygons))
    tape = material_objcolor("tape", roughness=0.6, texture=False)
    lines = [((L / 2, 0.03), (L, 0.05)), ((L / 2, W - 0.03), (L, 0.05)), ((L / 2, W / 2), (0.05, W)),
             ((0.03, W / 2), (0.05, W)), ((L - 0.03, W / 2), (0.05, W))]
    for k, ((x, y), (sx, sy)) in enumerate(lines):
        add_object(f"tape{k}", mesh_box(f"tape{k}", sx, sy, 0.002), Matrix.Translation((x, y, 0.001)),
                   color=tuple(f["tape"]["white"]), material=tape)

    mats = {
        "diffuse": material_objcolor("diffuse"),
        "metal": material_objcolor("metal", roughness=0.35, metallic=0.85, noise_scale=20.0),
        "glass": material_objcolor("glass", roughness=0.02, texture=False, transmission=1.0),
        "crowd": material_objcolor("crowd_parts", roughness=0.9, noise_scale=30.0),
    }
    bt = (man.get("venue") or {}).get("block_texture")
    if bt:
        mats["block"] = material_block(bt["file"] if os.path.isabs(bt["file"]) else os.path.join(base_dir, bt["file"]),
                                       bt["tile_m"], bt["gain"])
    glow = {}
    for o in man["objects"]:
        T = mat(o["T"])
        sx, sy, sz = o["size"]
        if o["type"] == "cylinder":
            me = mesh_cylinder(o["name"], max(sx, sy) / 2, sz)
        else:
            me = mesh_box(o["name"], sx, sy, sz)
        if o.get("material") == "emissive":
            key = (tuple(round(c, 3) for c in o["color"]), round(o.get("emission", 1.0), 2))
            if key not in glow:
                glow[key] = material_emission(f"emit{len(glow)}", o["color"], o.get("emission", 1.0))
            add_object(o["name"], me, T, material=glow[key])
            continue
        add_object(o["name"], me, T, color=o["color"], material=mats.get(o.get("material", "diffuse"), mats["diffuse"]))

    people = material_objcolor("crowd", roughness=0.9, noise_scale=30.0)
    pm = {}
    for k, p in enumerate(man["crowd"]):
        key = (round(p["radius"], 2), round(p["height"], 1))
        if key not in pm:
            pm[key] = mesh_cylinder(f"person{len(pm)}", key[0], key[1], 8)
        add_object(f"person{k}", pm[key], Matrix.Translation(p["position"]), color=p["color"], material=people)

    for t in man["tags"]:
        path = t["texture"]
        if not os.path.isabs(path):
            path = os.path.join(base_dir, path)
        add_object(f"tag{t['id']}", mesh_tag(f"tag{t['id']}", t["full_size"]), mat(t["T"]),
                   material=material_image(f"tag{t['id']}", path))

    if f.get("mesh"):
        import_field_mesh(f["mesh"], base_dir)
    if f.get("cad"):
        # FIRST's field CAD, pre-baked by frcsim.cadbake: field meters, Z-up, materials applied.
        before = set(bpy.data.materials)
        bpy.ops.wm.usd_import(filepath=f["cad"]["blender_usd"], scale=1.0)
        clear_glass([m for m in bpy.data.materials if m not in before])
        log(f"imported field CAD {f['cad']['blender_usd']}")

    for k, li in enumerate(man["lights"]):
        kind = li["kind"].upper()
        ld = bpy.data.lights.new(f"light{k}", "SUN" if kind == "SUN" else kind)
        ld.color = li["color"]
        if kind == "SUN":
            ld.energy = li.get("strength", 3.0)
        else:
            ld.energy = li["power"]
        if kind == "AREA":
            ld.shape = "SQUARE"
            ld.size = li["size"]
        elif kind in ("SPOT", "POINT"):
            ld.shadow_soft_size = li["size"]
            if kind == "SPOT":
                ld.spot_size = li.get("spot_angle", math.radians(30))
                ld.spot_blend = 0.3
        ob = bpy.data.objects.new(f"light{k}", ld)
        scene.collection.objects.link(ob)
        ob.matrix_world = Matrix.Translation(li["position"]) @ look_rotation(li["position"], li["aim"])
        if li.get("visible"):
            glow = material_emission(f"glow{k}", li["color"], 400.0)
            add_object(f"fixture{k}", mesh_cylinder(f"fixture{k}", li["size"], li["size"] * 0.5, 16),
                       Matrix.Translation(li["position"]), material=glow)

    occ = []
    robot_mat = material_objcolor("robot", roughness=0.6, noise_scale=12.0)
    for k, o in enumerate(man["occluders"]):
        ob = add_object(f"robot{k}", mesh_box(f"robot{k}", *o["size"]), color=o["color"], material=robot_mat)
        ob.rotation_mode = "QUATERNION"
        occ.append(ob)

    cam_list = man.get("cameras") or [man["camera"]] * 2  # a heterogeneous pair: each its own model
    cams = []
    for i in (0, 1):
        c = cam_list[i]
        cd = bpy.data.cameras.new(f"cam{i}")
        cd.type = "PERSP"
        cd.sensor_fit = "HORIZONTAL"
        cd.lens = 20.0
        cd.sensor_width = c["width"] * cd.lens / c["fx"]
        cd.shift_x = cd.shift_y = 0.0
        cd.clip_start = 0.03
        cd.clip_end = 300.0
        ob = bpy.data.objects.new(f"cam{i}", cd)
        scene.collection.objects.link(ob)
        ob.rotation_mode = "QUATERNION"
        cams.append(ob)
    return cams, occ


def camera_shutter(scene, man, i):
    """Camera i's resolution, motion-blur window and rolling shutter (a heterogeneous pair
    switches these between the two cameras' renders)."""
    c = man["cameras"][i]
    sh = man["shutters"][i]
    scene.render.resolution_x = c["width"]
    scene.render.resolution_y = c["height"]
    window = sh["exposure_s"] + sh["readout_s"]
    if sh["motion_blur"] and window > 0:
        scene.render.motion_blur_shutter = window * sh["fps"]
    if scene.render.engine == "CYCLES" and sh["motion_blur"]:
        scene.cycles.rolling_shutter_type = "TOP" if sh["rolling"] else "NONE"
        if sh["rolling"]:
            scene.cycles.rolling_shutter_duration = sh["exposure_s"] / window


def import_field_mesh(path, base_dir):
    if not os.path.isabs(path):
        path = os.path.join(base_dir, path)
    ext = os.path.splitext(path)[1].lower()
    if ext in (".glb", ".gltf"):
        bpy.ops.import_scene.gltf(filepath=path)
    elif ext == ".obj":
        bpy.ops.wm.obj_import(filepath=path, forward_axis="Y", up_axis="Z")
    elif ext == ".stl":
        bpy.ops.wm.stl_import(filepath=path)
    elif ext == ".fbx":
        bpy.ops.import_scene.fbx(filepath=path)
    else:
        raise ValueError(f"unsupported field mesh {path}")
    log(f"imported field mesh {path}")


def animate(man, cams, occ, start, stop):
    """Keyframe cameras and occluders at each sub-sample of each frame's exposure window."""
    fps = man["shutter"]["fps"]
    prefs = bpy.context.preferences.edit
    prefs.keyframe_new_interpolation_type = "LINEAR"
    last = {}

    def key(ob, M, frame):
        loc, rot, _ = M.decompose()
        prev = last.get(ob.name)
        if prev is not None and prev.dot(rot) < 0:
            rot.negate()
        last[ob.name] = rot.copy()
        ob.location = loc
        ob.rotation_quaternion = rot
        ob.keyframe_insert("location", frame=frame)
        ob.keyframe_insert("rotation_quaternion", frame=frame)

    for fr in man["frames"][start:stop]:
        for sub in fr["sub"]:
            frame = fr["index"] + sub["dt"] * fps
            for i in (0, 1):
                dt_i = (sub.get("dts") or [sub["dt"]] * 2)[i]  # each camera's own exposure window
                key(cams[i], mat(sub["cams"][i]) @ CV_TO_BLENDER_CAM, fr["index"] + dt_i * fps)
            for ob, T in zip(occ, sub["occluders"]):
                key(ob, mat(T), frame)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--stop", type=int)
    ap.add_argument("--save-blend")
    a = ap.parse_args(argv)
    with open(a.manifest, encoding="utf-8") as fh:
        man = json.load(fh)
    base_dir = os.path.dirname(os.path.abspath(a.manifest))
    t0 = time.time()
    cams, occ = build_scene(man, base_dir)
    scene = bpy.context.scene
    device = setup_render(scene, man, man["camera"]["width"], man["camera"]["height"])
    frames = man["frames"][a.start:a.stop]
    hetero = bool(man.get("cameras")) and (man["cameras"][0] != man["cameras"][1] or man["shutters"][0] != man["shutters"][1])
    animate(man, cams, occ, a.start, a.stop)
    log(f"scene built in {time.time() - t0:.1f} s: {len(bpy.data.objects)} objects, engine "
        f"{scene.render.engine}, device {device}, {len(frames)} frames, Blender {bpy.app.version_string}")
    if a.save_blend:
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(a.save_blend))
    for i in (0, 1):
        os.makedirs(os.path.join(a.out, f"cam{i}"), exist_ok=True)
    t1 = time.time()
    for n, fr in enumerate(frames):
        scene.frame_set(fr["index"])
        for i in (0, 1):
            scene.camera = cams[i]
            if hetero:
                camera_shutter(scene, man, i)
            scene.render.filepath = os.path.join(a.out, f"cam{i}", f"{fr['index']:06d}.png")
            bpy.ops.render.render(write_still=True)
        if n % 20 == 0 or n == len(frames) - 1:
            el = time.time() - t1
            log(f"frame {n + 1}/{len(frames)} ({el / (n + 1):.2f} s per stereo frame)")
    log(f"rendered {len(frames)} stereo frames in {time.time() - t1:.1f} s")


if __name__ == "__main__":
    main()
