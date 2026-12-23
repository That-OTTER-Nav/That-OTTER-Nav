"""FIRST's official field CAD, converted for the renderers and aligned to the WPILib field frame.

FIRST publishes each season's field as STEP. `fetch` downloads it, `convert` turns it into USD with
NVIDIA's CAD converter (runs in Isaac Sim's Python: render/isaac_cad.py), and `align` finds the
rigid transform from the CAD's frame to the WPILib field frame by fitting the CAD's AprilTag
panels (part FE-00083) to the official tag poses. The fit ignores the CAD's tag labels, which are
not always right, and reports each tag's residual and any label that disagrees.

FIRST's CAD can't be committed, so everything lives under FRCSIM_FIELD_CAD (default:
devTools/datasets/data/field_cad, git-ignored):

    <root>/<year>/source/...       the downloaded STEP (unzipped)
    <root>/<year>/field.usd        converted CAD (stage units: the CAD's, e.g. inches)
    <root>/<year>/field.info.json  units, bounds, tag parts, floor sheets, part numbers
    <root>/<year>/source/materials.json  part number -> material, from FIRST's drawings
    <root>/<year>/align-<variant>.json   transform and residuals
"""

from __future__ import annotations

import itertools
import json
import os
import re
import shutil
import subprocess
import tempfile
import urllib.request
import zipfile
from pathlib import Path

import numpy as np

from . import fields

SOURCES = {
    2022: "https://firstfrc.blob.core.windows.net/frc2022/FieldAssets/RAPIDREACT2022Field-STEP.zip",
    2023: "https://firstfrc.blob.core.windows.net/frc2023/FieldAssets/CHARGEDUP2023Field-STEP.zip",
    2024: "https://firstfrc.blob.core.windows.net/frc2024/FieldAssets/CRESCENDO2024Field-STEP.zip",
    2025: "https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025Field-STEP.zip",
    2026: "https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/FE-2026-rev-rebuilt-playing-field.step",
}
# FIRST's drawing packages. They name each part's material; used where the CAD carries no colors
# (the 2024 STEP is one gray throughout, so its clear polycarbonate would render opaque).
DRAWINGS = {
    2022: ["https://firstfrc.blob.core.windows.net/frc2022/FieldAssets/2022FieldDrawings-RAPIDREACTSpecific.pdf",
           "https://firstfrc.blob.core.windows.net/frc2022/FieldAssets/2022FieldDrawings-Evergreen.pdf"],
    2023: ["https://firstfrc.blob.core.windows.net/frc2023/FieldAssets/2023FieldDrawings.zip"],
    2024: ["https://firstfrc.blob.core.windows.net/frc2024/FieldAssets/2024FieldDrawings.pdf",
           "https://firstfrc.blob.core.windows.net/frc2024/FieldAssets/2024FieldDrawings-Evergreen.pdf"],
    2025: ["https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025FieldDrawings.pdf"],
    2026: ["https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dwg-complete.pdf"],
}
# Material classes the renderers know (see render/isaac_scene.py CAD_CLASSES), matched against a
# drawing's MATERIAL/FINISH text.
MATERIAL_PATTERNS = [
    # Spellings include 2026's OCR ("ALUMI NUM", "STE EL", "HOPE" for HDPE).
    ("polycarbonate", r"poly\s?carb|lexan|acrylic"), ("hdpe", r"hdpe|\bhope\b|poly\s?ethylene|uhmw"),
    ("aluminum", r"alum\s?i\s?n|6061|5052|3003"),
    ("steel", r"\bst\s?e\s?el\b|galvan|low carbon|\b\d+\s?ga\.?\s+carbon"), ("rubber", r"rubber|neoprene"),
]
MAX_RESIDUAL_M = 0.02  # a panel farther than this from its official tag fails the alignment


def root() -> Path:
    env = os.environ.get("FRCSIM_FIELD_CAD")
    if env:
        return Path(env)
    return Path(__file__).resolve().parents[2] / "datasets" / "data" / "field_cad"


def year_dir(year: int) -> Path:
    return root() / str(year)


def fetch(year: int, log=print) -> Path:
    """Download and unpack the season's STEP; returns the STEP path."""
    if year not in SOURCES:
        raise ValueError(f"no FIRST field CAD source for {year}; have {sorted(SOURCES)}")
    src = year_dir(year) / "source"
    src.mkdir(parents=True, exist_ok=True)
    url = SOURCES[year]
    dl = src / url.rsplit("/", 1)[1]
    if not dl.exists():
        log(f"[frcsim] downloading {url}")
        urllib.request.urlretrieve(url, dl)
    if dl.suffix.lower() == ".zip":
        with zipfile.ZipFile(dl) as z:
            for n in z.namelist():
                if n.lower().endswith((".step", ".stp")) and not (src / Path(n).name).exists():
                    (src / Path(n).name).write_bytes(z.read(n))
    steps = sorted(p for p in src.iterdir() if p.suffix.lower() in (".step", ".stp"))
    if not steps:
        raise RuntimeError(f"no STEP file in {src}")
    return max(steps, key=lambda p: p.stat().st_size)


def convert(year: int, lod: int = 2, inspect_only: bool = False, log=print) -> Path:
    """STEP -> USD through Isaac Sim's CAD converter; returns the USD path. With inspect_only,
    only rewrites field.info.json from the existing USD (seconds, not minutes)."""
    from .render.isaac_backend import find_isaac_python

    exe = find_isaac_python()
    if not exe:
        raise RuntimeError("converting CAD needs Isaac Sim (FRCSIM_ISAAC_PYTHON)")
    out = year_dir(year) / "field.usd"
    script = Path(__file__).parent / "render" / "isaac_cad.py"
    if inspect_only:
        cmd = [exe, "-I", str(script), "--output", str(out), "--inspect-only"]
    else:
        step = fetch(year, log=log)
        cmd = [exe, str(script), "--input", str(step), "--output", str(out), "--lod", str(lod)]
    proc = subprocess.run(cmd, stdin=subprocess.DEVNULL, capture_output=True, text=True, encoding="utf-8", errors="replace")
    for line in proc.stdout.splitlines():
        if line.startswith("[frcsim]"):
            log(line)
    if proc.returncode or not out.exists():
        raise RuntimeError(f"CAD conversion failed ({proc.returncode}):\n{proc.stdout[-3000:]}\n{proc.stderr[-3000:]}")
    return out


def drawing_cells(year: int, log=print) -> dict[str, str]:
    """Part number (e.g. 'GE24105') -> the MATERIAL/FINISH text of its drawing, from FIRST's drawing
    package (needs poppler's pdftotext). The package is downloaded, read and deleted (2026's is
    300 MB); source/drawing_cells.json keeps the text. Empty when the season has no drawings
    listed or pdftotext is missing."""
    if year not in DRAWINGS:
        return {}
    src = year_dir(year) / "source"
    cache = src / "drawing_cells.json"
    if cache.exists():
        return json.loads(cache.read_text(encoding="utf-8"))
    exe = shutil.which("pdftotext")
    if not exe:
        log(f"[frcsim] {year}: pdftotext not found; CAD parts keep the CAD's colors")
        return {}
    src.mkdir(parents=True, exist_ok=True)
    out = {}
    for url in DRAWINGS[year]:
        dl = src / url.rsplit("/", 1)[1]
        if not dl.exists():
            log(f"[frcsim] downloading {url}")
            urllib.request.urlretrieve(url, dl)
        pdfs, tmp = [dl], None
        if dl.suffix.lower() == ".zip":
            tmp = Path(tempfile.mkdtemp(dir=src))
            with zipfile.ZipFile(dl) as z:
                names = [n for n in z.namelist() if n.lower().endswith(".pdf")]
                pdfs = []
                for k, n in enumerate(names):
                    q = tmp / f"{k}.pdf"  # no member paths on disk
                    q.write_bytes(z.read(n))
                    pdfs.append(q)
        for pdf in pdfs:
            text = subprocess.run([exe, "-layout", str(pdf), "-"], capture_output=True, text=True,
                                  encoding="latin-1", check=True).stdout
            out.update(parse_drawing_cells(text))
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)
        dl.unlink()
    cache.write_text(json.dumps(out, indent=1, sort_keys=True), encoding="utf-8")
    log(f"[frcsim] {year}: MATERIAL/FINISH for {len(out)} parts from FIRST's drawings")
    return out


def drawing_materials(year: int, log=print) -> dict[str, str]:
    """Part number -> material class (MATERIAL_PATTERNS), for parts whose drawing names one."""
    out = {}
    for part, cell in drawing_cells(year, log=log).items():
        cls = material_class(cell)
        if cls:
            out[part] = cls
    return out


def material_class(cell: str) -> str | None:
    """Material class of a drawing's MATERIAL/FINISH text; HDPE with its stated color
    (hdpe_black, hdpe_white, hdpe_natural; plain hdpe when none). None when unclear."""
    found = [k for k, rx in MATERIAL_PATTERNS if re.search(rx, cell, re.I)]
    if len(found) != 1:
        return None
    if found[0] == "hdpe":
        colors = {c for c in ("black", "white", "natural", "red", "blue") if re.search(rf"\b{c}\b", cell, re.I)}
        if len(colors) == 1:
            c = colors.pop()
            return f"alliance_{c}" if c in ("red", "blue") else "hdpe_" + c
    return found[0]


def parse_drawing_cells(text: str) -> dict[str, str]:
    """Each drawing page's title block has the drawing number (e.g. 'C GE-24105') and a
    MATERIAL/FINISH cell whose text sits in the lines below it, in the same columns."""
    out = {}
    for page in text.split("\f"):
        nums = re.findall(r"\b[A-D]\s+((?:GE|FE)-\d{4,6}(?:-\d+)?)\b", page)
        i = page.find("MATERIAL/FINISH")
        if nums and i >= 0:
            col = i - page.rfind("\n", 0, i) - 1
            cell = " ".join(" ".join(line[col:col + 26].split()) for line in page[i:].split("\n")[1:6]).strip()
            if cell:
                out[nums[-1].replace("-", "")] = cell
            continue
        part, cell = _scanned_title_block(page)
        if part and cell:
            out[part] = cell
    return out


def _scanned_title_block(page: str):
    """2026's drawings are scans with an OCR text layer: the number comes out spaced
    ('DWG NO.  FE-0001 4-01') and the material sits in the title block, beside the title. Returns
    (part number as the CAD names it, e.g. 'FE00014', title-block text) or (None, None)."""
    m = re.search(r"DWG\s*NO\.?\s+((?:GE|FE)\s*-\s*[\d ]{4,8})", page)
    if not m:
        return None, None
    digits = re.sub(r"\D", "", m.group(1))
    if len(digits) < 5:
        return None, None
    lines = page[:m.start()].split("\n")
    top = max((k for k, ln in enumerate(lines) if re.search(r"\bNAME\b.*\bDATE\b", ln)), default=None)
    if top is None:
        return None, None
    col = lines[top].find("NAME")
    block = " ".join(" ".join(ln[max(0, col - 45):].split()) for ln in lines[top + 1:])
    return m.group(1)[:2] + digits[:5], block


def parse_drawing_materials(text: str) -> dict[str, str]:
    out = {}
    for part, cell in parse_drawing_cells(text).items():
        cls = material_class(cell)
        if cls:
            out[part] = cls
    return out


def _kabsch(P, Q):
    """Rotation R and translation t minimizing |R P + t - Q| (rows are points)."""
    cp, cq = P.mean(0), Q.mean(0)
    H = (P - cp).T @ (Q - cq)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cq - R @ cp


def _axis_rotations():
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            R = np.zeros((3, 3))
            for i, (j, s) in enumerate(zip(perm, signs)):
                R[i, j] = s
            if np.linalg.det(R) > 0:
                yield R


def fit(panels_m: np.ndarray, targets_m: np.ndarray, labels=None, target_ids=None, iters: int = 30):
    """Rigid fit of CAD tag points (meters, CAD axes) to official tag face centers, with
    nearest-neighbor correspondences, from each of the 24 axis-aligned starting rotations.
    Among starts that fit about equally well (a symmetric field fits rotated 180 degrees too), the
    one that agrees with more CAD labels wins. Returns (R, t, assignment, residuals)."""
    results = []
    for R0 in _axis_rotations():
        R, t = R0, targets_m.mean(0) - R0 @ panels_m.mean(0)
        for _ in range(iters):
            moved = panels_m @ R.T + t
            d = np.linalg.norm(moved[:, None, :] - targets_m[None, :, :], axis=2)
            assign = d.argmin(1)
            R_new, t_new = _kabsch(panels_m, targets_m[assign])
            if np.allclose(R_new, R) and np.allclose(t_new, t):
                break
            R, t = R_new, t_new
        res = np.linalg.norm(panels_m @ R.T + t - targets_m[assign], axis=1)
        unique = len(set(assign.tolist())) == len(assign)
        agree = sum(int(labels[i] == target_ids[a]) for i, a in enumerate(assign)) if labels is not None else 0
        results.append((not unique, float(np.sqrt(np.mean(res ** 2))), -agree, R, t, assign, res))
    best_rms = min(r[1] for r in results if not r[0]) if any(not r[0] for r in results) else min(r[1] for r in results)
    close = [r for r in results if not r[0] and r[1] <= best_rms * 1.5 + 0.005] or results
    best = min(close, key=lambda r: (r[2], r[1]))
    return best[3:]


def align(year: int, variant: str | None = None, log=print) -> dict:
    """Fit the converted CAD to the official layout of (year, variant); writes and returns the result."""
    d = year_dir(year)
    info = json.loads((d / "field.info.json").read_text(encoding="utf-8"))
    mpu = float(info["metersPerUnit"])
    spec = fields.load_field(year, variant)
    panels = info["tag_panels"]
    if year in LANDMARKS:
        return _align_by_landmarks(year, d, info, spec, log)
    if len(panels) < 3:
        raise RuntimeError(f"{year} CAD: found {len(panels)} tag parts; can't align")
    tags = spec.tags
    Q = np.array([t.pose[:3, 3] for t in tags])  # official tag face centers
    ids = [t.id for t in tags]
    # Pass 1: part centers (within a panel thickness of the face). Pass 2: each part's vinyl sheet
    # nearest its official face, which is the tag face itself.
    C = np.array([p["center"] for p in panels]) * mpu
    labels = [p["label"] for p in panels]
    R, t, assign, res = fit(C, Q, labels, ids)
    P = []
    for p, c, a in zip(panels, C, assign):
        cands = [np.array(f) * mpu for f in p["faces"]] or [c]
        P.append(min(cands, key=lambda f: np.linalg.norm(R @ f + t - Q[a])))
    P = np.array(P)
    R, t, assign, res = fit(P, Q, labels, ids)
    T = np.eye(4)
    T[:3, :3] = R * mpu  # CAD stage units -> meters in the field frame
    T[:3, 3] = t
    per_tag = []
    for p, a, r in zip(panels, assign, res):
        per_tag.append({"id": tags[a].id, "cad_label": p["label"], "residual_m": float(r), "path": p["path"]})
    per_tag.sort(key=lambda x: x["id"])
    missing = sorted(set(t.id for t in tags) - {x["id"] for x in per_tag})
    dup = sorted({x["id"] for x in per_tag if sum(y["id"] == x["id"] for y in per_tag) > 1})
    out = {
        "year": year, "variant": spec.variant, "usd": str(d / "field.usd"), "default_prim": info.get("default_prim"),
        "T_field_cad": T.tolist(),
        "rms_m": float(np.sqrt(np.mean(res ** 2))), "max_m": float(res.max()),
        "label_mismatches": [x for x in per_tag if x["cad_label"] != x["id"]],
        "missing_ids": missing, "duplicate_ids": dup,
        "tags": per_tag,
        # Renderers draw their own tags, tag panels and carpet.
        "hide": [p["path"] for p in panels] + info.get("floors", []),
        "materials": _body_materials(year, info, log),
        "ok": bool(res.max() <= MAX_RESIDUAL_M and not missing and not dup),
    }
    (d / f"align-{spec.variant or 'default'}.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    log(f"[frcsim] {year} {spec.variant or ''} CAD aligned: {len(panels)} panels, rms {out['rms_m'] * 1000:.1f} mm, "
        f"max {out['max_m'] * 1000:.1f} mm, label mismatches {[(x['cad_label'], x['id']) for x in out['label_mismatches']]}, "
        f"missing {missing}, {'OK' if out['ok'] else 'FAILED'}")
    return out


# Seasons whose field had no AprilTags. Their CAD uses the frame every season's CAD uses (inches,
# Y up, origin at the field center), which leaves one choice: which alliance's end is WPILib x = 0.
# It is settled by WPILib's unofficial tag layout for that year, whose tags sit on field elements:
# CAD assembly -> the WPILib tag ids on it. A tag lies on its element's face, so its distance to
# the element's bounding box is ~0 in the right orientation and meters in the wrong one. A field
# that is point-symmetric (2022) fits both ways; then the parts named for an alliance decide:
# blue's end is WPILib x = 0.
LANDMARKS = {
    2022: {"GE22100": [1, 2, 11, 12],              # hangars (tags on the truss)
           "GE22000": [5, 6, 7, 15, 16, 17],       # terminals
           "GE22300": [40, 41, 42, 43, 50, 51, 52, 53]},  # hub, lower and upper
}
MAX_LANDMARK_M = 0.15  # a tag farther than this from its element's box fails the alignment


def _align_by_landmarks(year: int, d: Path, info: dict, spec, log=print) -> dict:
    import robotpy_apriltag as ra
    from pxr import Usd, UsdGeom

    mpu = float(info["metersPerUnit"])
    layout = ra.AprilTagFieldLayout.loadField(getattr(ra.AprilTagField, spec.wpilib_field))
    tag_xy = {int(t.ID): np.array([t.pose.X(), t.pose.Y()]) for t in layout.getTags()}
    st = Usd.Stage.Open(str(d / "field.usd"))
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    boxes = {k: [] for k in LANDMARKS[year]}  # CAD-unit (x, z) ranges per assembly instance
    side_x = {"red": [], "blue": []}  # CAD x of parts named for an alliance
    for prim in st.Traverse():
        name = re.sub(r"^tn__", "", prim.GetName())
        hit = re.search(r"(?:^|_)(red|blue)(?:_|$)", name, re.I)
        if hit:
            r = bc.ComputeWorldBound(prim).ComputeAlignedRange()
            if not r.IsEmpty():
                side_x[hit.group(1).lower()].append((r.GetMin()[0] + r.GetMax()[0]) / 2)
        for k in boxes:
            if re.match(rf"{k}(?![0-9])", name):
                r = bc.ComputeWorldBound(prim).ComputeAlignedRange()
                if not r.IsEmpty():
                    boxes[k].append((np.array(r.GetMin()), np.array(r.GetMax())))
    fits = []
    for a in (-1.0, 1.0):  # field x = a * cad x; field y = -a * cad z; field z = cad y
        R = np.array([[a, 0, 0], [0, 0, -a], [0, 1, 0]])
        t = np.array([spec.length / 2, spec.width / 2, 0.0])
        res = []
        for k, ids in LANDMARKS[year].items():
            rects = []
            for lo, hi in boxes[k]:
                c = np.array([R @ (lo * mpu), R @ (hi * mpu)])[:, :2] + t[:2]
                rects.append((c.min(0), c.max(0)))
            for i in ids:
                q = tag_xy[i]
                res.append(min(float(np.linalg.norm(np.maximum(0, np.maximum(lo - q, q - hi)))) for lo, hi in rects))
        fits.append((R, t, np.array(res), a))
    ok = [f for f in fits if f[2].max() <= MAX_LANDMARK_M]
    if len(ok) == 2:  # symmetric: blue's parts go to the low-x end
        if not (side_x["red"] and side_x["blue"]):
            raise RuntimeError(f"{year} CAD fits both orientations and names no red/blue parts to choose")
        blue_cad_x = float(np.mean(side_x["blue"])) - float(np.mean(side_x["red"]))
        ok = [f for f in ok if f[3] * blue_cad_x < 0]
    R, t, res, a = min(ok or fits, key=lambda f: f[2].max())
    T = np.eye(4)
    T[:3, :3] = R * mpu
    T[:3, 3] = t
    out = {
        "year": year, "variant": spec.variant, "usd": str(d / "field.usd"), "default_prim": info.get("default_prim"),
        "T_field_cad": T.tolist(), "method": "landmarks (no AprilTags; WPILib's unofficial tag layout)",
        "rms_m": float(np.sqrt(np.mean(res ** 2))), "max_m": float(res.max()),
        "label_mismatches": [], "missing_ids": [], "duplicate_ids": [], "tags": [],
        "hide": list(info.get("floors", [])),
        "materials": _body_materials(year, info, log),
        "ok": bool(res.max() <= MAX_LANDMARK_M),
    }
    (d / f"align-{spec.variant or 'default'}.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    log(f"[frcsim] {year} CAD aligned by landmarks: field x = {a:+.0f} * CAD x, {len(res)} tags on elements, "
        f"rms {out['rms_m'] * 1000:.0f} mm, max {out['max_m'] * 1000:.0f} mm, {'OK' if out['ok'] else 'FAILED'}")
    return out


def _body_materials(year: int, info: dict, log=print) -> dict[str, str]:
    """Body path -> material class, by part number, from FIRST's drawings (the CAD's colors are
    display colors). A body whose parts disagree, or that has no known part, keeps the CAD's
    material (see appearance.CAD_COLOR_CLASSES)."""
    mats = drawing_materials(year, log=log)
    out = {}
    for body, parts in info.get("bodies", {}).items():
        # CAD part FE0000101 is item 01 of drawing FE-00001
        classes = {mats.get(p) or mats.get(p[:7]) for p in parts} - {None}
        if len(classes) == 1:
            out[body] = classes.pop()
    return out


def load(year: int, variant: str | None = None, log=print) -> dict:
    """The aligned CAD for a scenario: converts and aligns on first use."""
    spec_variant = fields.load_field(year, variant).variant
    d = year_dir(year)
    f = d / f"align-{spec_variant or 'default'}.json"
    if not (d / "field.usd").exists():
        convert(year, log=log)
    if not f.exists() or f.stat().st_mtime < (d / "field.info.json").stat().st_mtime:
        align(year, variant, log=log)
    a = json.loads(f.read_text(encoding="utf-8"))
    if not a["ok"]:
        raise RuntimeError(
            f"{year} {spec_variant or ''} field CAD alignment failed (max residual {a['max_m'] * 1000:.1f} mm); see {f}. "
            "FIRST publishes one field CAD per season, which matches one layout (the welded field in 2025 "
            "and 2026); use that variant, or cad: false for the procedural field.")
    return a
