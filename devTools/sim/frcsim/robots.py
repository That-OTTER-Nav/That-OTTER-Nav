"""Robot models for the other robots in a match: published robot CAD instead of boxes.

A box blocks the camera or doesn't. Real robots block part of the view through an open frame,
bend it through polycarbonate, carry sponsor stickers and team numbers, and move arms and
elevators through it. The models are robots.yaml's: FIRST's KitBots, WCP's Competitive Concepts
and (once exported by hand) Team 118's Everybots. Their CAD has no explicit license, so it stays
local (root(), a link to D:); a dataset records which model each robot used.

prepare() reads a converted robot USD once and writes robot.place.json beside it: the transform
into the robot frame (WPILib: x forward, y left, z up, origin on the floor under the center),
the bumper, polycarbonate and mechanism parts, and flat outward faces for stickers. instance()
draws one robot's look for a dataset (alliance, team number, stickers, added polycarbonate
panels); joint_track() its mechanism motion.

What is measured and what is assumed: the robot geometry is the published CAD. Which design
each robot is, the polycarbonate panels added, sticker count and size, and how mechanisms move
are assumed (no data); variations.py records them as such.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import zipfile
from pathlib import Path

import numpy as np
import yaml

CATALOG_YAML = Path(__file__).with_name("robots.yaml")
PLACE_VERSION = 3
BUMPER_HEIGHT = (0.02, 0.15)  # z range of drawn bumpers (m): 5 in of noodle above a 3/4 in gap
BUMPER_DEPTH = 0.085  # noodles plus backing (m)
FABRIC = {"red": (0.32, 0.025, 0.02), "blue": (0.015, 0.05, 0.28)}  # linear albedo, bumper cloth
STICKERS_PER_ROBOT = (2, 7)  # assumed: robots carry a handful of sponsor stickers
STICKER_WIDTH_M = (0.06, 0.2)
POLY_PANELS = (0, 2)  # assumed: drawn polycarbonate panels per robot, on top of the CAD's own


def root() -> Path:
    env = os.environ.get("FRCSIM_ROBOT_CAD")
    if env:
        return Path(env)
    return Path(__file__).resolve().parents[2] / "datasets" / "data" / "robot_cad"


def logo_dir() -> Path:
    """Sponsor logos for stickers (local only, never committed): FRCSIM_STICKER_LOGOS, else the
    sponsor_logos folder beside the robot CAD folder's target."""
    env = os.environ.get("FRCSIM_STICKER_LOGOS")
    if env:
        return Path(env)
    return Path(os.path.realpath(root())).parent / "sponsor_logos"


def catalog() -> dict:
    with open(CATALOG_YAML, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def enabled() -> list[str]:
    """Models drawn for other robots: the catalog's enabled entries, in catalog order (a draw
    depends on the catalog, not on which files happen to be on this machine)."""
    return [k for k, v in catalog().items() if v.get("enabled")]


def usd_path(name: str) -> Path:
    return root() / name / "robot.usd"


def available(name: str) -> bool:
    return usd_path(name).exists()


def fetch(name: str, log=print) -> Path:
    """Download a robot's CAD (when it has a direct link) and unpack its STEP to robot.step."""
    import urllib.request

    e = catalog()[name]
    d = root() / name
    d.mkdir(parents=True, exist_ok=True)
    step = d / "robot.step"
    if step.exists():
        return step
    if not e.get("source"):
        raise RuntimeError(f"{name} has no direct download: export its STEP to {step} (see everybot_links.md)")
    url = e["source"]
    dl = d / url.rsplit("/", 1)[1].replace("%20", "_")
    if not dl.exists():
        log(f"[frcsim] downloading {url}")
        urllib.request.urlretrieve(url, dl)
    if dl.suffix.lower() == ".zip":
        with zipfile.ZipFile(dl) as z:
            step.write_bytes(z.read(e["member"]))
    else:
        dl.rename(step)
    return step


def convert(name: str, lod: int = 1, log=print) -> Path:
    """STEP -> USD with Isaac Sim's CAD converter (as the field CAD), then prepare()."""
    import subprocess

    from .render.isaac_backend import find_isaac_python

    exe = find_isaac_python()
    if not exe:
        raise RuntimeError("converting CAD needs Isaac Sim (FRCSIM_ISAAC_PYTHON)")
    out = usd_path(name)
    e = catalog()[name]
    if e.get("glb"):  # a mesh model (Dozer): glTF binary saved by hand
        from . import glbusd

        glbusd.convert(root() / e["glb"], out, log=log)
        prepare(name, log=log)
        return out
    step = fetch(name, log=log)
    script = Path(__file__).parent / "render" / "isaac_cad.py"
    proc = subprocess.run([exe, str(script), "--input", str(step), "--output", str(out), "--lod", str(lod)],
                          stdin=subprocess.DEVNULL, capture_output=True, text=True, encoding="utf-8", errors="replace")
    for line in proc.stdout.splitlines():
        if line.startswith("[frcsim]"):
            log(line)
    if proc.returncode or not out.exists():
        raise RuntimeError(f"robot CAD conversion failed ({proc.returncode}):\n{proc.stdout[-3000:]}\n{proc.stderr[-3000:]}")
    prepare(name, log=log)
    return out


def axes(up: str, forward: str) -> np.ndarray:
    """Rotation taking the CAD's axes to the robot frame (x forward, y left, z up)."""
    def vec(s):
        v = np.zeros(3)
        v["xyz".index(s[-1])] = -1.0 if s.startswith("-") else 1.0
        return v

    x, z = vec(forward), vec(up)
    if abs(x @ z) > 1e-9:
        raise ValueError(f"up {up} and forward {forward} must differ")
    return np.vstack([x, np.cross(z, x), z])


def _box_fn(R, mpu):
    """Robot-frame axis-aligned box (lo, hi) of a prim, in the unplaced robot frame (rotated and
    scaled, not yet centered)."""
    from pxr import Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=True)

    def box(p):
        r = cache.ComputeWorldBound(p).ComputeAlignedRange()
        if r.IsEmpty():
            return None
        lo, hi = np.array(r.GetMin()) * mpu, np.array(r.GetMax()) * mpu
        c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]) @ R.T
        return c.min(0), c.max(0)

    return box


def _topmost(stage, rx):
    """Prims whose name matches rx, without their matching descendants (paths in the CAD stage)."""
    from pxr import Usd

    out = []
    it = iter(Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()))
    for p in it:
        if rx.search(p.GetName()):
            out.append(p)
            it.PruneChildren()
    return out


def prepare(name: str, log=print) -> dict:
    """Read the robot's USD and write robot.place.json (cached on the catalog entry and USD)."""
    e = catalog()[name]
    usd = usd_path(name)
    key = hashlib.sha1(json.dumps([PLACE_VERSION, e, usd.stat().st_mtime_ns, usd.stat().st_size], sort_keys=True,
                                  default=str).encode()).hexdigest()[:12]
    out_path = usd.with_name("robot.place.json")
    if out_path.exists():
        old = json.loads(out_path.read_text(encoding="utf-8"))
        if old.get("key") == key:
            return old
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(usd))
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    # Parts that aren't robot (a keep-out zone volume): deactivated here (in memory) and in the scene.
    hidden = [str(p.GetPath()) for p in _topmost(stage, re.compile(e["hide"]))] if e.get("hide") else []
    for h in hidden:
        stage.GetPrimAtPath(h).SetActive(False)
    R = axes(e["up"], e["forward"])
    box = _box_fn(R, mpu)
    dp = stage.GetDefaultPrim()
    lo, hi = box(dp)
    if e.get("length_m"):  # a mesh model in arbitrary units (Dozer): scaled to a robot's length
        mpu *= e["length_m"] / (hi - lo)[0]
        box = _box_fn(R, mpu)
        lo, hi = box(dp)
    # Origin on the floor under the box center.
    shift = -np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
    T = np.eye(4)
    T[:3, :3] = R * mpu
    T[:3, 3] = shift
    size = (hi - lo).tolist()

    def placed(b):
        return (b[0] + shift, b[1] + shift)

    def rel(p):
        return str(p.GetPath())

    bumpers, bumper_box = [], None
    if e.get("bumpers"):
        for p in _topmost(stage, re.compile(e["bumpers"])):
            b = box(p)
            if b is None:
                continue
            b = placed(b)
            bumpers.append(rel(p))
            bumper_box = b if bumper_box is None else (np.minimum(bumper_box[0], b[0]), np.maximum(bumper_box[1], b[1]))
    poly = [rel(p) for p in _topmost(stage, re.compile(e["polycarbonate"]))] if e.get("polycarbonate") else []

    mechs, moving = [], []
    for m in e.get("mechanisms") or []:
        parts = _topmost(stage, re.compile(m["match"]))
        bs = [placed(b) for b in (box(p) for p in parts) if b is not None]
        if not bs:
            log(f"[robots] {name}: no part matches {m['match']!r}")
            continue
        mlo = np.min([b[0] for b in bs], axis=0)
        mhi = np.max([b[1] for b in bs], axis=0)
        f = np.asarray(m.get("pivot", [0.5, 0.5, 0.5]), float)
        mechs.append({"joint": m["joint"], "paths": [rel(p) for p in parts], "type": m["type"], "axis": list(map(float, m["axis"])),
                      "range": list(map(float, m["range"])), "pivot": (mlo + f * (mhi - mlo)).tolist()})
        moving += [rel(p) for p in parts]

    # The frame: parts below 0.3 m that aren't bumpers (drawn bumpers go around it).
    frame = None
    spots = []
    skip = tuple(q + suffix for q in bumpers + moving for suffix in ("", "/"))
    for p in Usd.PrimRange(dp, Usd.TraverseInstanceProxies()):
        path = rel(p)
        if path.startswith(skip):
            continue
        if not p.IsA(UsdGeom.Xformable) or p.IsA(UsdGeom.Mesh):
            continue
        if not any(c.IsA(UsdGeom.Mesh) for c in p.GetChildren()):
            continue  # a body: an xform holding meshes
        b = box(p)
        if b is None:
            continue
        b = placed(b)
        s = b[1] - b[0]
        if b[1][2] < 0.3 and s[:2].max() > 0.2:
            frame = b if frame is None else (np.minimum(frame[0], b[0]), np.maximum(frame[1], b[1]))
        # Sticker faces: thin vertical plates facing out of the robot, above the bumpers.
        k = int(np.argmin(s))
        if k == 2 or s[k] > 0.008:
            continue
        w = s[1 - k] if k < 2 else 0.0  # horizontal extent along the plate
        h = s[2]
        c = (b[0] + b[1]) / 2
        if w < 0.1 or h < 0.08 or c[2] - h / 2 < BUMPER_HEIGHT[1]:
            continue
        sign = 1.0 if c[k] >= 0 else -1.0
        if abs(c[k]) < 0.25 * size[k]:
            continue  # inside the robot, behind other parts
        n = np.zeros(3)
        n[k] = sign
        spots.append({"center": (c + n * (s[k] / 2 + 0.0015)).tolist(), "normal": n.tolist(),
                      "width": float(w), "height": float(h), "path": path})
    spots.sort(key=lambda d: -d["width"] * d["height"])
    if frame is None:
        frame = (np.array([-size[0] / 2, -size[1] / 2, 0.0]), np.array([size[0] / 2, size[1] / 2, 0.3]))
    if bumper_box is None:
        # Drawn bumpers wrap the frame; the robot's footprint grows by them.
        bumper_box = (np.array([frame[0][0] - BUMPER_DEPTH, frame[0][1] - BUMPER_DEPTH, BUMPER_HEIGHT[0]]),
                      np.array([frame[1][0] + BUMPER_DEPTH, frame[1][1] + BUMPER_DEPTH, BUMPER_HEIGHT[1]]))
        drawn = True
    else:
        drawn = False
    footprint = [float(max(size[0], bumper_box[1][0] - bumper_box[0][0])), float(max(size[1], bumper_box[1][1] - bumper_box[0][1])),
                 float(size[2])]
    out = {"key": key, "name": name, "usd": str(usd), "default_prim": str(dp.GetPath()), "T_robot_cad": T.tolist(), "hide": hidden,
           "size_m": footprint, "frame": [frame[0].tolist(), frame[1].tolist()],
           "bumpers": bumpers, "bumper_box": [bumper_box[0].tolist(), bumper_box[1].tolist()], "bumpers_drawn": drawn,
           "polycarbonate": poly, "mechanisms": mechs, "sticker_spots": spots[:40]}
    out_path.write_text(json.dumps(out, indent=1), encoding="utf-8")
    log(f"[robots] {name}: size {np.round(footprint, 2).tolist()} m, {len(bumpers)} bumper parts"
        f"{' (bumpers drawn)' if drawn else ''}, {len(poly)} polycarbonate, {len(mechs)} mechanisms, {len(spots)} sticker faces")
    return out


def load(name: str, log=print) -> dict | None:
    """A model's placement (prepared if needed), or None when its USD isn't on this machine."""
    if not available(name):
        return None
    return prepare(name, log=log)


# ---- one robot's look in a dataset --------------------------------------------------------------

STICKER_WHITE = 232  # 8-bit level above which a logo pixel is white, cut away
STICKER_FRAMED = 0.5  # if more of what's left than this is white, the logo sat in a framed box
STICKER_FRAME_LEVEL = 200  # then a light frame down to this level is background as well


def _sticker_png(src: Path, cache: Path) -> tuple[str, float]:
    """A sponsor logo as a cut vinyl decal: BGRA, transparent where the logo is (its own alpha)
    and wherever it is white (as one-color cut vinyl), plus any light frame around a white box.
    Returns (png, w/h)."""
    import cv2

    cache.mkdir(parents=True, exist_ok=True)
    out = cache / ("cut6_" + hashlib.sha1(str(src).encode()).hexdigest()[:12] + ".png")
    if not out.exists():
        im = cv2.imread(str(src), cv2.IMREAD_UNCHANGED)
        if im is None:
            raise ValueError(f"can't read {src}")
        if im.dtype != np.uint8:
            im = (im / 257).astype(np.uint8)
        if im.ndim == 2:
            im = cv2.cvtColor(im, cv2.COLOR_GRAY2BGRA)
        elif im.shape[2] == 3:
            im = cv2.cvtColor(im, cv2.COLOR_BGR2BGRA)
        scale = 512 / max(im.shape[:2])
        im = cv2.resize(im, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        alpha = im[..., 3].copy()
        lo = im[..., :3].min(axis=2)

        def background(level):
            """Near-white (>= level) or already transparent, reachable from the border."""
            bg = np.pad(((lo >= level) | (alpha < 128)).astype(np.uint8), 1, constant_values=1)
            _, lab = cv2.connectedComponents(bg, connectivity=4)
            return (lab == lab[0, 0])[1:-1, 1:-1]

        outside = background(STICKER_WHITE)
        kept = ~outside & (alpha >= 128)
        if kept.any() and (lo[kept] >= STICKER_WHITE).mean() > STICKER_FRAMED:
            # Mostly white left: a white box inside a light frame or shadow (a web export). Let
            # light neutral grays join the background too.
            outside = background(STICKER_FRAME_LEVEL)
        # Decals are cut from one-color vinyl, so all of a logo's white is cut away, enclosed
        # white included (letter counters, white fills): the plate shows through.
        outside |= lo >= STICKER_WHITE
        # Soft edge: the logo's antialiased rim fades instead of keeping a white fringe.
        edge = cv2.GaussianBlur((~outside).astype(np.float32), (3, 3), 0)
        im[..., 3] = np.minimum(alpha, (edge * 255).astype(np.uint8))
        ys, xs = np.nonzero(im[..., 3] > 0)
        if len(xs):  # crop to the logo
            im = im[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
        cv2.imwrite(str(out), im)
    im = cv2.imread(str(out), cv2.IMREAD_UNCHANGED)
    return str(out), im.shape[1] / im.shape[0]


def _number_png(team: int, alliance: str, cache: Path) -> tuple[str, float]:
    """A bumper side's team number: white numerals on the bumper cloth (sRGB texture)."""
    import cv2

    cache.mkdir(parents=True, exist_ok=True)
    out = cache / f"num_{team}_{alliance}.png"
    text = str(team)
    if not out.exists():
        lin = np.array(FABRIC[alliance])
        srgb = np.where(lin <= 0.0031308, 12.92 * lin, 1.055 * lin ** (1 / 2.4) - 0.055)
        h = 128
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_DUPLEX, 3.2, 9)
        im = np.empty((h, tw + 40, 3), np.uint8)
        im[:] = (srgb[::-1] * 255).astype(np.uint8)
        cv2.putText(im, text, (20, (h + th) // 2), cv2.FONT_HERSHEY_DUPLEX, 3.2, (245, 245, 245), 9, cv2.LINE_AA)
        cv2.imwrite(str(out), im)
    im = cv2.imread(str(out))
    return str(out), im.shape[1] / im.shape[0]


def _quad(center, normal, width, height):
    """4x4 pose of a quad facing `normal` (its +z), upright (its +y along world z)."""
    n = np.asarray(normal, float)
    up = np.array([0.0, 0.0, 1.0])
    x = np.cross(up, n)
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x * width, up * height, n, center
    return T.tolist()


def instance(name: str | None, alliance: str, rng: np.random.Generator, log=print) -> dict:
    """One robot's model and look for a dataset: the placement, alliance bumpers with a team
    number on each side, sponsor stickers on outward plates (and on added polycarbonate), and
    0-2 added polycarbonate panels. A model not on this machine gives {"model": name,
    "missing": True}; the renderer draws a box."""
    if name is None:
        return {"model": None}
    place = load(name, log=log)
    if place is None:
        log(f"[robots] {name}: no USD under {root()}; drawing a box")
        return {"model": name, "missing": True}
    cache = root() / "_textures"
    team = int(rng.integers(1, 10000))
    blo, bhi = (np.asarray(v, float) for v in place["bumper_box"])
    flo, fhi = (np.asarray(v, float) for v in place["frame"])
    numbers = []
    png, aspect = _number_png(team, alliance, cache)
    nh = 0.1  # FRC: numerals at least 4 in tall
    for k, sign in ((0, 1), (0, -1), (1, 1), (1, -1)):
        n = np.zeros(3)
        n[k] = sign
        c = (blo + bhi) / 2
        c[k] = (bhi if sign > 0 else blo)[k] + 0.002 * sign
        c[2] = (blo[2] + bhi[2]) / 2
        span = (bhi - blo)[1 - k]
        w = min(nh * aspect, 0.8 * span)
        numbers.append({"png": png, "T": _quad(c, n, w, w / aspect)})
    # Added polycarbonate: a panel on a frame side, inside the bumpers, 0.2-0.5 m tall.
    panels = []
    for _ in range(int(rng.integers(POLY_PANELS[0], POLY_PANELS[1] + 1))):
        k = int(rng.integers(0, 2))
        sign = float(rng.choice([-1.0, 1.0]))
        span = (fhi - flo)[1 - k]
        w = float(rng.uniform(0.3, 0.8)) * span
        h = float(rng.uniform(0.2, 0.5))
        c = (flo + fhi) / 2
        c[k] = (fhi if sign > 0 else flo)[k] - 0.01 * sign
        c[1 - k] += rng.uniform(-1, 1) * (span - w) / 2
        c[2] = BUMPER_HEIGHT[1] + 0.02 + h / 2
        size = [0.003, w, h] if k == 0 else [w, 0.003, h]
        T = np.eye(4)
        T[:3, 3] = c
        n = np.zeros(3)
        n[k] = sign
        panels.append({"T": T.tolist(), "size": size, "normal": n.tolist(), "width": w, "height": h})
    # Stickers: on the CAD's outward plates and the added panels, no two on the same face.
    logos = sorted(p for p in logo_dir().glob("*") if p.suffix.lower() in (".png", ".jpg", ".jpeg")) if logo_dir().exists() else []
    faces = [dict(s, poly=False) for s in place["sticker_spots"][:12]]
    faces += [{"center": (np.asarray(p["T"])[:3, 3] + np.asarray(p["normal"]) * 0.003).tolist(), "normal": p["normal"],
               "width": p["width"], "height": p["height"], "poly": True} for p in panels]
    stickers = []
    if logos and faces:
        want = int(rng.integers(STICKERS_PER_ROBOT[0], STICKERS_PER_ROBOT[1] + 1))
        for i in rng.permutation(len(faces))[:want]:
            f = faces[i]
            png, aspect = _sticker_png(logos[int(rng.integers(0, len(logos)))], cache)
            w = float(rng.uniform(*STICKER_WIDTH_M))
            w = min(w, 0.9 * f["width"], 0.9 * f["height"] * aspect)
            h = w / aspect
            c = np.asarray(f["center"], float)
            n = np.asarray(f["normal"], float)
            lateral = np.cross([0, 0, 1.0], n)
            c = c + lateral * rng.uniform(-0.5, 0.5) * (f["width"] - w) + np.array([0, 0, 1.0]) * rng.uniform(-0.5, 0.5) * (f["height"] - h)
            stickers.append({"png": png, "T": _quad(c, n, w, h), "on_polycarbonate": f["poly"]})
    joints = sorted({m["joint"] for m in place["mechanisms"]})
    return {"model": name, "usd": place["usd"], "default_prim": place["default_prim"], "T_robot_cad": place["T_robot_cad"],
            "hide": place.get("hide", []), "alliance": alliance, "fabric": list(FABRIC[alliance]), "team": team, "bumpers": place["bumpers"],
            "bumpers_drawn": place["bumpers_drawn"], "bumper_box": place["bumper_box"], "polycarbonate": place["polycarbonate"],
            "panels": panels, "numbers": numbers, "stickers": stickers, "mechanisms": place["mechanisms"], "joints": joints,
            "motion_seed": int(rng.integers(0, 1 << 30))}


def joint_track(n_joints: int, seed: int, t: np.ndarray) -> np.ndarray:
    """Mechanism positions in [0, 1] (0 = the range's first end) at times t, shape (len(t), n).
    Assumed motion: each joint holds a position for 0.8-4 s, then moves to a new one in 0.4-1.2 s
    with a smooth start and stop; about a third of the holds are stowed (0)."""
    t = np.asarray(t, float)
    out = np.zeros((len(t), n_joints))
    if n_joints == 0 or len(t) == 0:
        return out
    t0, t1 = float(t.min()) - 1.0, float(t.max()) + 1.0
    for j in range(n_joints):
        rng = np.random.default_rng([seed, j])
        knots_t, knots_v = [t0], [0.0 if rng.random() < 0.5 else float(rng.random())]
        while knots_t[-1] < t1:
            hold = rng.uniform(0.8, 4.0)
            move = rng.uniform(0.4, 1.2)
            v = 0.0 if rng.random() < 0.35 else float(rng.random())
            knots_t += [knots_t[-1] + hold, knots_t[-1] + hold + move]
            knots_v += [knots_v[-1], v]
        kt, kv = np.array(knots_t), np.array(knots_v)
        i = np.clip(np.searchsorted(kt, t) - 1, 0, len(kt) - 2)
        u = np.clip((t - kt[i]) / np.maximum(kt[i + 1] - kt[i], 1e-9), 0, 1)
        s = u * u * (3 - 2 * u)
        out[:, j] = kv[i] + (kv[i + 1] - kv[i]) * s
    return out


def joint_motion(mech: dict, value: float) -> np.ndarray:
    """4x4 motion of a mechanism's parts in the robot frame at joint position value (0..1)."""
    lo, hi = mech["range"]
    q = lo + (hi - lo) * float(value)
    a = np.asarray(mech["axis"], float)
    a /= np.linalg.norm(a)
    M = np.eye(4)
    if mech["type"] == "slide":
        M[:3, 3] = a * q
        return M
    th = np.radians(q)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    Rm = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
    p = np.asarray(mech["pivot"], float)
    M[:3, :3] = Rm
    M[:3, 3] = p - Rm @ p
    return M
