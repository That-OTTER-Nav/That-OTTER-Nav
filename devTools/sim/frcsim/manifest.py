"""Renderer-neutral scene manifest.

Everything random (prop placement, crowd, lights) is decided here, in the venv, from the scenario
seed. A renderer backend (Blender, Isaac Sim, the OpenCV tag renderer) only reads the manifest, so
every backend draws the same scene and no backend needs its own random numbers.

Units: meters, radians, seconds. Transforms are 4x4 row-major world-from-object; camera transforms
are world-from-camera in the OpenCV optical frame (x right, y down, z forward).
"""

from __future__ import annotations

import numpy as np

from . import appearance, fields
from .camera import CameraModel

MANIFEST_VERSION = 1

# Light presets. Each light: kind (area|spot|point|sun), position, aim point, power [W] (area,
# spot, point) or strength (sun), color, size [m]. Powers are tuned so the reference exposure
# (1 ms) gives a mid-gray carpet in Blender Cycles with the Standard view transform.
LIGHTING_PRESETS = ("arena", "stage", "glare", "dim", "dark")


def _T_list(T):
    return [float(x) for x in np.asarray(T).reshape(-1)]


def _box(name, center, size, color, yaw=0.0, material="diffuse", **kw):
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.array([[c, -s, 0, center[0]], [s, c, 0, center[1]], [0, 0, 1, center[2]], [0, 0, 0, 1.0]])
    return {"type": "box", "name": name, "T": _T_list(T), "size": [float(x) for x in size],
            "color": [float(x) for x in color], "material": material, **kw}


def _lights(preset, length, width, brightness, rng):
    L = []
    cx, cy = length / 2, width / 2
    if preset in ("arena", "glare", "dim"):
        scale = {"arena": 1.0, "glare": 1.0, "dim": 0.3}[preset] * brightness
        for ix in range(5):
            for iy in range(3):
                x = cx + (ix - 2) * length / 5
                y = cy + (iy - 1) * width / 3
                L.append({"kind": "area", "position": [x, y, 11.0], "aim": [x, y, 0.0],
                          "power": 420.0 * scale, "color": [1.0, 0.97, 0.92], "size": 2.5})
    if preset == "stage":
        for ix in range(3):
            x = cx + (ix - 1) * length / 3
            L.append({"kind": "area", "position": [x, cy, 11.0], "aim": [x, cy, 0.0],
                      "power": 180.0 * brightness, "color": [1.0, 0.95, 0.9], "size": 3.0})
        palette = [[1.0, 0.3, 0.3], [0.3, 0.4, 1.0], [1.0, 0.8, 0.3], [0.8, 0.3, 1.0], [0.3, 1.0, 0.6]]
        for k in range(8):
            side = -1 if k % 2 else 1
            x = rng.uniform(0, length)
            y = cy + side * (width / 2 + 6.0)
            aim = [rng.uniform(1, length - 1), rng.uniform(1, width - 1), 0.0]
            L.append({"kind": "spot", "position": [x, y, 7.0], "aim": aim, "power": 2500.0 * brightness,
                      "color": palette[k % len(palette)], "size": 0.3, "spot_angle": np.radians(25)})
    if preset == "glare":
        # Bright fixtures low at the field edges, in view of the cameras.
        for k in range(6):
            x = (k + 0.5) * length / 6
            y = -1.5 if k % 2 else width + 1.5
            L.append({"kind": "point", "position": [x, y, 2.5], "aim": [x, cy, 0.0], "power": 500.0 * brightness,
                      "color": [1.0, 1.0, 0.95], "size": 0.15, "visible": True})
    if preset == "dark":
        L.append({"kind": "area", "position": [cx, cy, 11.0], "aim": [cx, cy, 0.0], "power": 60.0 * brightness,
                  "color": [1.0, 0.95, 0.9], "size": 4.0})
    return L


def build(sim, texture_paths: dict[int, str] | None = None) -> dict:
    cfg = sim.cfg
    field = sim.field
    rng = sim.rng("scene")
    cond = cfg["conditions"]
    L, W = field.length, field.width

    path_t = np.linspace(sim.trajectory.start_time, sim.trajectory.end_time, 400)
    path_xy = sim.trajectory.planar.eval(path_t).xy

    objects = []
    cad = None
    if cfg["field"].get("cad"):
        from . import fieldcad

        a = fieldcad.load(field.year, field.variant)
        cad = {"usd": a["usd"], "default_prim": a["default_prim"], "T": _T_list(np.array(a["T_field_cad"])),
               "hide": a["hide"], "materials": a.get("materials", {}), "align_rms_m": a["rms_m"], "align_max_m": a["max_m"],
               "appearance": appearance.manifest_entry()}
    if cad:
        # FIRST's CAD supplies the perimeter and field elements. Its tag parts are hidden; each tag
        # gets a backing panel exactly at its official pose (FE-00083: 10.5 in polycarbonate).
        panel, th = 10.5 * fields.INCH, 0.25 * fields.INCH
        for t in field.tags:
            back = t.pose @ np.array([[1, 0, 0, -(th / 2 + 0.0005)], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
            objects.append({"type": "box", "name": f"tag{t.id}_panel", "T": _T_list(back), "size": [th, panel, panel],
                            "color": [0.82, 0.82, 0.8], "material": "diffuse"})
    # Perimeter: kick plates and alliance walls, pushed behind any tag mounted at the edge (some
    # layouts place wall tags a few cm outside the nominal field boundary, e.g. the 2024 speakers).
    wall_h, th = 0.5, 0.05
    procedural = cad is None
    txyz = np.array([t.pose[:3, 3] for t in field.tags]) if field.tags else np.zeros((0, 3))
    gap = 0.09  # tag face to wall surface: room for the tag's backing panel
    x_blue = min([0.0] + [x - gap for x in txyz[:, 0] if x < 0.3]) if len(txyz) else 0.0
    x_red = max([L] + [x + gap for x in txyz[:, 0] if x > L - 0.3]) if len(txyz) else L
    y_s = min([0.0] + [y - gap for y in txyz[:, 1] if y < 0.3]) if len(txyz) else 0.0
    y_n = max([W] + [y + gap for y in txyz[:, 1] if y > W - 0.3]) if len(txyz) else W
    span_x = x_red - x_blue
    perimeter = []
    perimeter.append(_box("wall_south", [L / 2, y_s - th / 2, wall_h / 2], [span_x + 2 * th, th, wall_h], [0.55, 0.55, 0.58], material="metal"))
    perimeter.append(_box("wall_north", [L / 2, y_n + th / 2, wall_h / 2], [span_x + 2 * th, th, wall_h], [0.55, 0.55, 0.58], material="metal"))
    perimeter.append(_box("wall_blue", [x_blue - th / 2, W / 2, 1.0], [th, y_n - y_s, 2.0], [0.15, 0.25, 0.7]))
    perimeter.append(_box("wall_red", [x_red + th / 2, W / 2, 1.0], [th, y_n - y_s, 2.0], [0.7, 0.15, 0.15]))
    perimeter.append(_box("poly_south", [L / 2, y_s - th / 2, wall_h + 0.4], [span_x, 0.01, 0.8], [0.9, 0.92, 0.95], material="glass"))
    perimeter.append(_box("poly_north", [L / 2, y_n + th / 2, wall_h + 0.4], [span_x, 0.01, 0.8], [0.9, 0.92, 0.95], material="glass"))
    if procedural:
        objects += perimeter

    # Structures behind each tag (tags are mounted on field elements), down to the floor.
    tag_list = []
    for t in field.tags:
        T = t.pose
        normal = T[:3, 0]
        center = T[:3, 3]
        full = field.tag_full_size
        side_color = [0.2, 0.3, 0.65] if center[0] < L / 2 else [0.65, 0.2, 0.2]
        back = center - normal * 0.03
        yaw = float(np.arctan2(normal[1], normal[0]))
        panel = full * 1.8
        tilt = abs(normal[2]) > 0.3
        if procedural and not tilt:
            objects.append(_box(f"tag{t.id}_panel", [back[0], back[1], back[2]], [0.05, panel, panel], [0.82, 0.82, 0.8], yaw=yaw))
            base_h = max(back[2] - panel / 2, 0.0)
            if base_h > 0.05:
                post = back - normal * 0.1
                objects.append(_box(f"tag{t.id}_post", [post[0], post[1], base_h / 2], [0.12, 0.3, base_h], side_color, yaw=yaw, material="metal"))
        tag_list.append({
            "id": t.id,
            "T": _T_list(T),
            "family": field.family,
            "size": field.tag_size,
            "full_size": full,
            "texture": (texture_paths or {}).get(t.id),  # relative to the manifest's directory
        })

    # Clutter: boxes and cylinders on the carpet, kept off the robot's path and away from tags.
    tag_xy = np.array([t.pose[:2, 3] for t in field.tags]) if field.tags else np.zeros((0, 2))
    placed = 0
    tries = 0
    while procedural and placed < int(cond.get("clutter", 0)) and tries < 2000:
        tries += 1
        xy = np.array([rng.uniform(0.5, L - 0.5), rng.uniform(0.5, W - 0.5)])
        if np.min(np.linalg.norm(path_xy - xy, axis=1)) < 1.3:
            continue
        if len(tag_xy) and np.min(np.linalg.norm(tag_xy - xy, axis=1)) < 0.8:
            continue
        s = rng.uniform(0.2, 0.9)
        h = rng.uniform(0.15, 1.2)
        color = rng.uniform(0.15, 0.9, 3)
        shape = "box" if rng.uniform() < 0.6 else "cylinder"
        o = _box(f"clutter{placed}", [xy[0], xy[1], h / 2], [s, s * rng.uniform(0.5, 1.5), h], color,
                 yaw=rng.uniform(0, np.pi))
        o["type"] = shape
        o["texture_seed"] = int(rng.integers(0, 1 << 30))
        objects.append(o)
        placed += 1

    # Stands, crowd and background banners outside the field.
    crowd = []
    if cond.get("background", "stands") == "stands":
        for side, y0, dy in (("south", -3.0, -1.0), ("north", W + 3.0, 1.0)):
            for tier in range(5):
                y = y0 + dy * tier * 0.9
                z = 0.4 + tier * 0.45
                objects.append(_box(f"stand_{side}_{tier}", [L / 2, y, z / 2], [L + 6, 0.9, z], [0.3, 0.3, 0.33]))
                n = int(cond.get("crowd_density", 0.5) * (L + 6) / 0.6)
                for _ in range(n):
                    if rng.uniform() > 0.85:
                        continue
                    hgt = rng.uniform(1.4, 1.9)
                    crowd.append({
                        "position": [float(rng.uniform(-3, L + 3)), float(y + rng.uniform(-0.2, 0.2)), float(z + hgt / 2)],
                        "radius": float(rng.uniform(0.18, 0.26)),
                        "height": float(hgt),
                        "color": [float(c) for c in rng.uniform(0.05, 0.95, 3)],
                    })
        for k in range(12):
            x = rng.uniform(-4, L + 4)
            side = W + 9.0 if k % 2 else -9.0
            objects.append(_box(f"banner{k}", [x, side, 4.0], [rng.uniform(2, 5), 0.1, rng.uniform(1, 3)],
                                rng.uniform(0.1, 1.0, 3), texture_seed=int(rng.integers(0, 1 << 30))))
        objects.append(_box("backdrop_s", [L / 2, -12.0, 5.0], [L + 30, 0.2, 10.0], [0.12, 0.12, 0.14]))
        objects.append(_box("backdrop_n", [L / 2, W + 12.0, 5.0], [L + 30, 0.2, 10.0], [0.12, 0.12, 0.14]))
        objects.append(_box("backdrop_w", [-10.0, W / 2, 5.0], [0.2, W + 30, 10.0], [0.12, 0.12, 0.14]))
        objects.append(_box("backdrop_e", [L + 10.0, W / 2, 5.0], [0.2, W + 30, 10.0], [0.12, 0.12, 0.14]))

    lights = _lights(cond.get("lighting", "arena"), L, W, float(cond.get("brightness", 1.0)), rng)

    # Cameras: renderers draw the padded, undistorted model; post-processing applies distortion.
    model: CameraModel = sim.rig.cam
    padded, margin = model.padded_for_distortion()
    cc = cfg["robot"]["cameras"]
    exposure = float(cc["exposure_ms"]) * 1e-3
    readout = float(cc["shutter"].get("readout_ms", 0.0)) * 1e-3 if cc["shutter"]["type"] == "rolling" else 0.0
    window = exposure + readout
    blur = bool(cond.get("motion_blur", True)) and window > 0
    offsets = [-window / 2, -window / 4, 0.0, window / 4, window / 2] if blur else [0.0]

    frames = []
    T0 = [sim.T_world_cam(i, np.concatenate([sim.frame_times + o for o in offsets])) for i in (0, 1)]
    n = len(sim.frame_times)
    occ_poses = []
    for oc in sim.occluders:
        ts = np.concatenate([sim.frame_times + o for o in offsets])
        ps = oc.path.eval(ts)
        occ_poses.append((ps.xy, ps.yaw))
    for k, t in enumerate(sim.frame_times):
        sub = []
        for j, o in enumerate(offsets):
            idx = j * n + k
            entry = {"dt": float(o), "cams": [_T_list(T0[0][idx]), _T_list(T0[1][idx])], "occluders": []}
            for (xy, yaw), oc in zip(occ_poses, sim.occluders):
                c, s = np.cos(yaw[idx]), np.sin(yaw[idx])
                T = np.array([[c, -s, 0, xy[idx, 0]], [s, c, 0, xy[idx, 1]], [0, 0, 1, oc.size[2] / 2], [0, 0, 0, 1.0]])
                entry["occluders"].append(_T_list(T))
            sub.append(entry)
        frames.append({"index": k, "t": float(t), "timestamp_ns": int(round(t * 1e9)), "sub": sub})

    rc = cfg["render"]
    return {
        "version": MANIFEST_VERSION,
        "name": cfg["name"],
        "seed": cfg["seed"],
        "field": {"length": L, "width": W, "year": field.year, "variant": field.variant,
                  "mesh": cfg["field"].get("mesh"), "cad": cad, "carpet_seed": int(rng.integers(0, 1 << 30)),
                  "tape": {k: list(v) for k, v in appearance.TAPE.items()}},
        "tags": tag_list,
        "objects": objects,
        "crowd": crowd,
        "occluders": [{"size": list(o.size), "color": list(o.color)} for o in sim.occluders],
        "lights": lights,
        "world": {"color": [0.02, 0.02, 0.025], "strength": 1.0},
        "camera": {"width": padded.width, "height": padded.height, "fx": padded.fx, "fy": padded.fy,
                   "cx": padded.cx, "cy": padded.cy, "margin": margin,
                   "out_width": model.width, "out_height": model.height},
        "shutter": {"exposure_s": exposure, "readout_s": readout, "motion_blur": blur,
                    "rolling": readout > 0, "fps": float(cc["fps"])},
        "render": {"engine": rc.get("engine", "cycles"), "samples": int(rc.get("samples", 32)),
                   "denoise": bool(rc.get("denoise", True))},
        "frames": frames,
    }


def write_textures(sim, out_dir):
    return fields.write_tag_textures(sim.field, out_dir)
