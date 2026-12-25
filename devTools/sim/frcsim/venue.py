"""The venue around the field: building, seating, people, drapes, fixtures.

What a robot camera sees past the perimeter, from FIRST's field photo albums and robot POV video
(docs/field_photo_notes.md):

- gym: high-school or college gym. Light painted walls, a wood floor, pull-out bleachers on the long
  sides, banners and flags high on the walls, rows of high-bay fixtures under a 8-12 m ceiling.
  Seen in the 2023 album (SNHU), team 5406's 2023 and team 9062's 2025 POV video.
- hall: convention hall or warehouse. Black pipe-and-drape around the field area, a dark high
  ceiling with high-bay fixtures, concrete floor, portable bleachers on one side. The 2024 and 2025
  albums.
- arena: tiered seating on every side rising steeply, a dark bowl, video boards above the ends.
  No measured photos: these dimensions are assumed (typical of the arenas regionals use).

Everywhere: drivers, coaches and human players behind each alliance wall (three stations a side),
field staff and a scoring table on one long side, people in team shirts. People are built from a
few boxes (legs, torso, arms, head) so they have a person's silhouette, not a column's.

Dimensions and proportions marked "assumed" are typical values, not measurements. Nothing here is
chosen for how well tags or features can be seen; it follows the venues in the sources.
"""
from __future__ import annotations

import numpy as np

KINDS = ("gym", "hall", "arena")
# Share of events by venue kind: assumed (most district events are in school gyms).
KIND_SHARE = {"gym": 0.5, "hall": 0.3, "arena": 0.2}

# Team shirts: saturated team colors plus black/white/gray, linear albedo (assumed palette).
SHIRTS = [(0.55, 0.03, 0.03), (0.02, 0.08, 0.45), (0.03, 0.30, 0.06), (0.75, 0.22, 0.02), (0.80, 0.62, 0.02),
          (0.18, 0.03, 0.35), (0.02, 0.02, 0.02), (0.75, 0.75, 0.75), (0.25, 0.25, 0.25), (0.01, 0.02, 0.10),
          (0.02, 0.35, 0.35), (0.70, 0.15, 0.35)]
PANTS = [(0.03, 0.05, 0.12), (0.02, 0.02, 0.02), (0.30, 0.24, 0.15), (0.12, 0.12, 0.13)]
SKIN = [(0.60, 0.40, 0.30), (0.45, 0.28, 0.18), (0.25, 0.14, 0.08), (0.12, 0.07, 0.04), (0.68, 0.50, 0.40)]
FLOORS = {"gym": (0.38, 0.22, 0.10), "hall": (0.22, 0.21, 0.20), "arena": (0.06, 0.06, 0.07)}
CARPET_MARGIN = (3.5, 1.5)  # field carpet beyond the perimeter: driver-station ends, long sides (assumed)


BLOCK_GAIN = 1.2  # the texture stores multiplier / BLOCK_GAIN (as the renderers' noise textures)


def write_block_texture(path, seed: int) -> dict:
    """Painted concrete-block wall as a gray multiplier on the wall's color: 16 x 8 in blocks (406 x
    203 mm with joints), running bond, 10 mm recessed joints, slight block-to-block shading and
    fine pitting. One 0.812 m square tile (2 x 4 blocks) at 2 mm/px; rows are vertical. Proportions
    are standard CMU; the shading amplitudes are assumed (painted block is fairly uniform)."""
    import cv2

    rng = np.random.default_rng(seed)
    px, bw, bh = 0.002, 0.406, 0.203
    n = int(round(2 * bw / px))
    y, x = np.mgrid[0:n, 0:n] * px
    course = np.floor(y / bh).astype(int)
    xs = (x + (course % 2) * bw / 2) % (2 * bw)
    col = np.floor(xs / bw).astype(int)
    shade = rng.normal(1.0, 0.035, (4, 2))[course % 4, col % 2]
    joint = np.minimum(np.minimum(y % bh, bh - y % bh), np.minimum(xs % bw, bw - xs % bw)) < 0.005
    m = shade * (1 + 0.03 * rng.normal(size=(n, n)))
    m[joint] *= 0.72  # joints are recessed and catch less light
    g = (np.clip(m / BLOCK_GAIN, 0, 1) * 65535 + 0.5).astype(np.uint16)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), np.repeat(g[..., None], 3, axis=2))
    return {"tile_m": 2 * bw, "gain": BLOCK_GAIN}


def _T(x, y, z, yaw=0.0):
    c, s = np.cos(yaw), np.sin(yaw)
    return [float(v) for v in (c, -s, 0, x, s, c, 0, y, 0, 0, 1, z, 0, 0, 0, 1)]


def _box(name, x, y, z, size, color, yaw=0.0, material="diffuse", **kw):
    return {"type": "box", "name": name, "T": _T(x, y, z, yaw), "size": [float(v) for v in size],
            "color": [float(c) for c in color], "material": material, **kw}


def _jit(rng, c, f=0.15):
    return [float(np.clip(v * rng.uniform(1 - f, 1 + f), 0, 1)) for v in c]


def person(name, x, y, floor_z, yaw, rng, seated=False, shirt=None, simple=False):
    """A standing or seated person facing +x of yaw, from boxes. ~1.5-1.9 m standing. simple: two
    boxes (body, head) for people far enough away to be a few pixels tall."""
    h = rng.uniform(1.5, 1.9)
    leg = 0.47 * h
    torso = 0.30 * h
    head = 0.13 * h
    shirt = _jit(rng, shirt or SHIRTS[rng.integers(len(SHIRTS))])
    pants = _jit(rng, PANTS[rng.integers(len(PANTS))])
    skin = _jit(rng, SKIN[rng.integers(len(SKIN))], 0.1)
    w = rng.uniform(0.36, 0.46)
    c, s = np.cos(yaw), np.sin(yaw)
    fwd = np.array([c, s])
    side = np.array([-s, c])
    p0 = np.array([x, y])
    out = []
    if simple:
        z0 = floor_z + (0.45 if seated else 0.0)
        body = (torso + (0.15 if seated else leg))
        out.append(_box(f"{name}_body", x, y, z0 + body / 2, (0.3, w, body), shirt, yaw, "crowd"))
        out.append(_box(f"{name}_head", x, y, z0 + body + 0.03 + head / 2, (0.19, 0.16, head), skin, yaw, "crowd"))
        return out
    if seated:
        hip = floor_z + 0.45
        thigh = p0 + fwd * 0.22
        out.append(_box(f"{name}_thigh", *thigh, hip + 0.07, (0.45, w * 0.9, 0.14), pants, yaw, "crowd"))
        shin = p0 + fwd * 0.42
        out.append(_box(f"{name}_shin", *shin, floor_z + 0.22, (0.12, w * 0.8, 0.44), pants, yaw, "crowd"))
        base = hip + 0.14
    else:
        out.append(_box(f"{name}_legs", x, y, floor_z + leg / 2, (0.22, w * 0.85, leg), pants, yaw, "crowd"))
        base = floor_z + leg
    out.append(_box(f"{name}_torso", x, y, base + torso / 2, (0.24, w, torso), shirt, yaw, "crowd"))
    for k in (-1, 1):  # arms at the sides, sleeves in the shirt color
        a = p0 + side * k * (w / 2 + 0.05)
        out.append(_box(f"{name}_arm{k}", *a, base + torso * 0.5, (0.11, 0.09, torso * 0.95), shirt, yaw, "crowd"))
    out.append(_box(f"{name}_head", x, y, base + torso + 0.03 + head / 2, (0.19, 0.16, head), skin, yaw, "crowd"))
    return out


def _bleachers(prefix, x0, x1, y_front, direction, rows, rise, depth, density, rng, color, people):
    """Rows of seating stepping up and away from the field (direction -1: toward -y)."""
    objs = []
    for r in range(rows):
        z = (r + 1) * rise
        y = y_front + direction * (r + 0.5) * depth
        objs.append(_box(f"{prefix}_row{r}", (x0 + x1) / 2, y, z / 2, (x1 - x0, depth, z), color))
        n = int((x1 - x0) / 0.55)
        yaw = np.pi / 2 if direction < 0 else -np.pi / 2  # facing the field
        for k in range(n):
            if rng.uniform() > density:
                continue
            x = x0 + (k + 0.5) * (x1 - x0) / n + rng.uniform(-0.1, 0.1)
            people.extend(person(f"{prefix}_p{r}_{k}", x, y + direction * 0.05, z, yaw, rng,
                                 seated=rng.uniform() < 0.8, simple=r >= 4))
    return objs


def build(kind: str, L: float, W: float, density: float, lights: list, rng, cad: bool) -> dict:
    """Venue geometry for a field L x W (field frame, blue alliance wall at x = 0).
    Returns {"objects": [...], "carpet": [x0, y0, x1, y1], "floor_color": rgb, "kind": kind, "params": {...}}."""
    if kind not in KINDS:
        raise ValueError(f"venue {kind!r}: have {KINDS}")
    objs, people = [], []
    mx, my = CARPET_MARGIN
    cx0, cy0, cx1, cy1 = -mx, -my, L + mx, W + my
    density = float(np.clip(density, 0, 1))
    p = {}

    # Venue floor beyond the field carpet.
    floor = FLOORS[kind]
    objs.append(_box("venue_floor", L / 2, W / 2, -0.02, (L + 120, W + 120, 0.02), floor))

    if kind == "gym":
        # SNHU 2023, POV video: walls 3-8 m beyond the bleachers/driver stations (assumed range).
        side_gap = rng.uniform(3.0, 6.0)
        end_gap = rng.uniform(4.0, 8.0)
        ceiling = rng.uniform(8.0, 12.0)
        rows = int(rng.integers(6, 13))
        wall = _jit(rng, (0.62, 0.58, 0.50), 0.12)  # painted block, light and warm
        p.update(side_gap=side_gap, end_gap=end_gap, ceiling=ceiling, rows=rows, wall=wall)
        y_s, y_n = -my - side_gap, W + my + side_gap
        for side, y0, d in (("s", y_s, -1), ("n", y_n, 1)):
            if side == "s" or rng.uniform() < 0.7:  # some gyms have bleachers on one side only
                objs += _bleachers(f"bl{side}", -2.0, L + 2.0, y0, d, rows, 0.40, 0.75, density, rng,
                                   (0.30, 0.20, 0.10), people)
        depth = rows * 0.75 + 1.0
        x_w, x_e = -mx - end_gap, L + mx + end_gap
        y_ws, y_wn = y_s - depth, y_n + depth
        for nm, x, y, sx, sy in (("wall_s", L / 2, y_ws, x_e - x_w, 0.3), ("wall_n", L / 2, y_wn, x_e - x_w, 0.3),
                                 ("wall_w", x_w, W / 2, 0.3, y_wn - y_ws), ("wall_e", x_e, W / 2, 0.3, y_wn - y_ws)):
            objs.append(_box(f"gym_{nm}", x, y, ceiling / 2, (sx, sy, ceiling), wall, material="block"))
        objs.append(_box("gym_ceiling", L / 2, W / 2, ceiling + 0.15, (x_e - x_w, y_wn - y_ws, 0.3), (0.35, 0.35, 0.36)))
        for k in range(int((x_e - x_w) / 4)):  # roof trusses
            objs.append(_box(f"gym_truss{k}", x_w + (k + 0.5) * 4, W / 2, ceiling - 0.6, (0.25, y_wn - y_ws, 0.9),
                             (0.30, 0.30, 0.32), material="metal"))
        # Banners and flags high on the walls (championship banners, sponsor and team banners).
        for k in range(int(rng.integers(6, 18))):
            on_end = rng.uniform() < 0.4
            col = SHIRTS[rng.integers(len(SHIRTS))]
            bw, bh = rng.uniform(1.0, 3.5), rng.uniform(1.0, 2.5)
            z = rng.uniform(ceiling * 0.45, ceiling * 0.8)
            if on_end:
                x = x_w + 0.2 if rng.uniform() < 0.5 else x_e - 0.2
                objs.append(_box(f"banner{k}", x, rng.uniform(y_ws + 2, y_wn - 2), z, (0.03, bw, bh), col,
                                 texture_seed=int(rng.integers(1 << 30))))
            else:
                y = y_ws + 0.2 if rng.uniform() < 0.5 else y_wn - 0.2
                objs.append(_box(f"banner{k}", rng.uniform(x_w + 2, x_e - 2), y, z, (bw, 0.03, bh), col,
                                 texture_seed=int(rng.integers(1 << 30))))
        # Black drape behind the alliance walls (as in the 2023 album), 2.4 m.
        for nm, x in (("w", -mx - 1.0), ("e", L + mx + 1.0)):
            objs.append(_box(f"drape_{nm}", x, W / 2, 1.2, (0.05, W + 2 * my + 4, 2.4), (0.025, 0.025, 0.028)))
    elif kind == "hall":
        # 2024/2025 albums: black pipe-and-drape enclosing the field area, dark hall beyond.
        gap_s, gap_n = rng.uniform(3.0, 6.0), rng.uniform(3.0, 8.0)
        gap_e = rng.uniform(4.0, 7.0)
        drape_h = rng.uniform(2.4, 4.9)
        ceiling = rng.uniform(10.0, 16.0)
        p.update(drape_h=drape_h, ceiling=ceiling, gaps=[gap_s, gap_n, gap_e])
        x0, x1 = -mx - gap_e, L + mx + gap_e
        y0, y1 = -my - gap_s, W + my + gap_n
        objs += _bleachers("bls", -2.0, L + 2.0, -my - 1.0, -1, int(rng.integers(3, 7)), 0.40, 0.75,
                           density * 0.7, rng, (0.20, 0.20, 0.22), people)
        y0 = min(y0, -my - 1.0 - 7 * 0.75 - 0.5)
        drape = (0.02, 0.02, 0.023)
        for nm, x, y, sx, sy in (("s", (x0 + x1) / 2, y0, x1 - x0, 0.05), ("n", (x0 + x1) / 2, y1, x1 - x0, 0.05),
                                 ("w", x0, (y0 + y1) / 2, 0.05, y1 - y0), ("e", x1, (y0 + y1) / 2, 0.05, y1 - y0)):
            objs.append(_box(f"drape_{nm}", x, y, drape_h / 2, (sx, sy, drape_h), drape))
        objs.append(_box("hall_ceiling", L / 2, W / 2, ceiling, (L + 80, W + 80, 0.3), (0.06, 0.06, 0.065)))
        for nm, x, y, sx, sy in (("s", L / 2, -40, L + 80, 0.3), ("n", L / 2, W + 40, L + 80, 0.3),
                                 ("w", -40 + L / 2 - L / 2, W / 2, 0.3, W + 80), ("e", L + 40, W / 2, 0.3, W + 80)):
            objs.append(_box(f"hall_wall_{nm}", x, y, ceiling / 2, (sx, sy, ceiling), (0.08, 0.08, 0.085)))
        # Event signage above the drape (sponsor and event banners on truss).
        for k in range(int(rng.integers(2, 6))):
            objs.append(_box(f"banner{k}", rng.uniform(0, L), y1 - 0.1, drape_h + rng.uniform(0.5, 2.0),
                             (rng.uniform(2, 5), 0.03, rng.uniform(0.8, 1.6)), SHIRTS[rng.integers(len(SHIRTS))],
                             texture_seed=int(rng.integers(1 << 30))))
    else:  # arena (assumed dimensions)
        start = rng.uniform(5.0, 9.0)
        rows = int(rng.integers(15, 30))
        p.update(start=start, rows=rows)
        seat = (0.06, 0.06, 0.08)
        for side, y0, d in (("s", -my - start, -1), ("n", W + my + start, 1)):
            objs += _bleachers(f"bl{side}", -start, L + start, y0, d, rows, 0.55, 0.85, density, rng, seat, people)
        for side, x in (("w", -mx - start), ("e", L + mx + start)):
            # End seating, as rows along y facing the field.
            for r in range(rows // 2):
                z = (r + 1) * 0.55
                xx = x + (-1 if side == "w" else 1) * (r + 0.5) * 0.85
                objs.append(_box(f"ble{side}_row{r}", xx, W / 2, z / 2, (0.85, W + 2 * start, z), seat))
                n = int((W + 2 * start) / 0.55)
                yaw = 0.0 if side == "w" else np.pi
                for k in range(n):
                    if rng.uniform() > density:
                        continue
                    people.extend(person(f"ble{side}_p{r}_{k}", xx, -start + (k + 0.5) * 0.55, z, yaw, rng, seated=True,
                                         simple=r >= 2))
        objs.append(_box("arena_roof", L / 2, W / 2, 30.0, (L + 120, W + 120, 0.5), (0.03, 0.03, 0.035)))
        for nm, x in (("w", -mx - start - 4), ("e", L + mx + start + 4)):  # video boards above the ends
            objs.append(_box(f"videoboard_{nm}", x, W / 2, 14.0, (0.3, 8.0, 4.5), (0.6, 0.6, 0.65), material="emissive",
                             emission=float(rng.uniform(4.0, 10.0))))

    # Drivers, coach and human player behind each alliance wall, three stations a side.
    for side, x, yaw in (("blue", -1.0, 0.0), ("red", L + 1.0, np.pi)):
        shirt_side = SHIRTS[1] if side == "blue" else SHIRTS[0]
        for st in range(3):
            yc = W * (st + 0.5) / 3
            team = SHIRTS[rng.integers(len(SHIRTS))]
            if not cad:  # the driver-station shelf (FIRST's CAD has its own)
                objs.append(_box(f"ds_{side}{st}", x + (0.35 if side == "blue" else -0.35), yc, 0.5,
                                 (0.4, 1.6, 1.0), (0.1, 0.1, 0.11)))
            for k in range(int(rng.integers(3, 5))):
                people += person(f"drv_{side}{st}_{k}", x - (0.2 if side == "blue" else -0.2) * (k // 3) + rng.uniform(-0.15, 0.15),
                                 yc + (k - 1.5) * 0.55, 0.0, yaw + rng.uniform(-0.3, 0.3), rng, shirt=team)
        del shirt_side
    # Field staff and the scoring table on the south side (referees in stripes read as gray).
    if not cad:  # FIRST's 2023-2025 CAD has its own (field_colors.yaml colors it)
        objs.append(_box("scoring_table", L / 2, -my - 0.6, 0.38, (4.0, 0.8, 0.76), (0.02, 0.02, 0.02)))
    for k in range(int(rng.integers(2, 5))):
        people += person(f"staff{k}", L / 2 + (k - 1.5) * 0.9, -my - 1.3, 0.0, np.pi / 2, rng, seated=True,
                         shirt=(0.04, 0.04, 0.04))
    for k in range(4):  # referees at the corners
        x = L * (0.25 if k % 2 == 0 else 0.75) + rng.uniform(-1, 1)
        y = -my + 0.6 if k < 2 else W + my - 0.6
        people += person(f"ref{k}", x, y, 0.0, np.pi / 2 if k < 2 else -np.pi / 2, rng, shirt=(0.25, 0.25, 0.25))

    # Overhead lamps hang under the venue's roof (the presets put them at 11 m), with a visible
    # glowing housing each. lights is changed in place.
    roof = p.get("ceiling", 30.0)
    for li in lights:
        if li["position"][2] > roof - 1.2:
            dz = li["position"][2] - (roof - 1.2)
            li["position"] = [li["position"][0], li["position"][1], roof - 1.2]
            if li["kind"] == "area":  # same illuminance on the floor: inverse square on the drop
                li["power"] = li.get("power", 1.0) * ((roof - 1.2) / (roof - 1.2 + dz)) ** 2

    for k, li in enumerate(lights):
        if li["kind"] == "area" and li["position"][2] > 5:
            x, y, z = li["position"]
            objs.append(_box(f"fixture{k}", x, y, z + 0.06, (0.6, 0.6, 0.08), (1.0, 0.98, 0.94), material="emissive",
                             emission=40.0))

    return {"objects": objs + people, "carpet": [cx0, cy0, cx1, cy1], "floor_color": list(floor), "kind": kind,
            "params": {k: (v if not isinstance(v, (np.floating, float)) else round(float(v), 3)) for k, v in p.items()},
            "people": sum(1 for o in people if o["name"].endswith("_head"))}
