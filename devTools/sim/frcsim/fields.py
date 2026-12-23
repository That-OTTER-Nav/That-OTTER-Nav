"""FRC field definitions: AprilTag layouts from WPILib, tag families and sizes, tag textures.

Tag poses follow WPILib: the tag's +x axis points out of its printed face, +z is up, so +y is the
viewer's right. The tag's corners, in the detector's order (0 bottom-left, then counter-clockwise
as seen by the viewer), are (0, -s/2, -s/2), (0, s/2, -s/2), (0, s/2, s/2), (0, -s/2, s/2), the
same vertices as PhotonVision's TargetModel.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from . import geometry as geo

INCH = 0.0254

# WPILib field enum name per (year, variant). Variant None picks the first listed.
_WPILIB_FIELDS = {
    (2022, None): "k2022RapidReact",
    (2023, None): "k2023ChargedUp",
    (2024, None): "k2024Crescendo",
    (2025, "welded"): "k2025ReefscapeWelded",
    (2025, "andymark"): "k2025ReefscapeAndyMark",
    (2026, "welded"): "k2026RebuiltWelded",
    (2026, "andymark"): "k2026RebuiltAndyMark",
}

# Tag family and black-square edge length per year. 2023 used 16h5 (6 in), 2024+ 36h11 (6.5 in).
# Families and black-square sizes from FIRST: 2023 Tag16h5 with a 6 in black square (FIRST blog,
# 9 Nov 2022); 2024-2026 Tag36h11, 6.5 in (game manuals and AprilTag user guides). Layout
# positions are checked against FIRST's field drawings in tests/test_first_tables.py.
_TAG_SPECS = {
    2023: ("tag16h5", 6.0 * INCH),
}
# FIRST's 2022 field had no AprilTags. Its tags come from layouts/2022-rapidreact.json: WPILib's
# unofficial k2022RapidReact layout (24 tags on the hub, hangars, terminals and alliance walls,
# point-symmetric to 9 mm), checked against FIRST's 2022 field CAD (every tag within 14 mm of the
# element face it is on). Tag36h11, 6.5 in, as the seasons after it. The file is a WPILib
# AprilTagFieldLayout that PhotonVision imports as is.
_LAYOUT_FILES = {2022: Path(__file__).with_name("layouts") / "2022-rapidreact.json"}
_DEFAULT_TAG_SPEC = ("tag36h11", 6.5 * INCH)

# Black-border width in cells and total width in cells (including the 1-cell white border).
_FAMILY_CELLS = {"tag36h11": (8, 10), "tag16h5": (6, 8)}
_ARUCO_DICTS = {"tag36h11": cv2.aruco.DICT_APRILTAG_36h11, "tag16h5": cv2.aruco.DICT_APRILTAG_16h5}

# Typical FRC field size, used for pre-tag fields.
DEFAULT_FIELD_LENGTH = 16.541
DEFAULT_FIELD_WIDTH = 8.211


@dataclass
class Tag:
    id: int
    pose: np.ndarray  # 4x4 field-from-tag transform

    def corners_world(self, size: float) -> np.ndarray:
        """The four black-border corners in the world frame, detector order, shape (4, 3)."""
        h = size / 2.0
        local = np.array([[0, -h, -h], [0, h, -h], [0, h, h], [0, -h, h]], dtype=float)
        return geo.transform_points(self.pose, local)


@dataclass
class FieldSpec:
    year: int | None
    variant: str | None
    length: float
    width: float
    family: str
    tag_size: float  # black-border edge, meters
    tags: list[Tag] = field(default_factory=list)
    wpilib_field: str | None = None

    @property
    def tag_full_size(self) -> float:
        black, total = _FAMILY_CELLS[self.family]
        return self.tag_size * total / black

    def tag(self, tag_id: int) -> Tag:
        for t in self.tags:
            if t.id == tag_id:
                return t
        raise KeyError(tag_id)


def available_fields() -> list[tuple[int, str | None]]:
    return list(_WPILIB_FIELDS)


def load_field(year: int | None, variant: str | None = None, tags: bool = True) -> FieldSpec:
    """Load a field. year=None gives a pre-tag field of the default size; tags=False gives that
    year's field without tags."""
    family, size = _TAG_SPECS.get(year, _DEFAULT_TAG_SPEC)
    if year is None:
        return FieldSpec(None, None, DEFAULT_FIELD_LENGTH, DEFAULT_FIELD_WIDTH, family, size)
    key = (year, variant)
    if key not in _WPILIB_FIELDS:
        matches = [k for k in _WPILIB_FIELDS if k[0] == year and (variant is None)]
        if not matches:
            raise ValueError(f"no WPILib field for year={year} variant={variant}; have {available_fields()}")
        key = matches[0]
    import robotpy_apriltag as ra

    name = _WPILIB_FIELDS[key]
    layout = ra.AprilTagFieldLayout.loadField(getattr(ra.AprilTagField, name))
    spec = FieldSpec(
        year, key[1], layout.getFieldLength(), layout.getFieldWidth(), family, size, wpilib_field=name
    )
    if tags and year in _LAYOUT_FILES:
        layout = ra.AprilTagFieldLayout(str(_LAYOUT_FILES[year]))
    if tags:
        for t in layout.getTags():
            p = t.pose
            q = p.rotation().getQuaternion()
            R = geo.quat_to_matrix([q.W(), q.X(), q.Y(), q.Z()])
            spec.tags.append(Tag(int(t.ID), geo.make_T(R, [p.X(), p.Y(), p.Z()])))
    return spec


def field_layout_json(spec: FieldSpec) -> dict:
    """WPILib AprilTagFieldLayout JSON for field.json."""
    tags = []
    for t in spec.tags:
        q = geo.matrix_to_quat(t.pose[:3, :3])
        tags.append(
            {
                "ID": t.id,
                "pose": {
                    "translation": {"x": t.pose[0, 3], "y": t.pose[1, 3], "z": t.pose[2, 3]},
                    "rotation": {"quaternion": {"W": q[0], "X": q[1], "Y": q[2], "Z": q[3]}},
                },
            }
        )
    return {"tags": tags, "field": {"length": spec.length, "width": spec.width}}


def tag_image(family: str, tag_id: int, px_per_cell: int = 16) -> np.ndarray:
    """Full tag image (white border included), upright: the detector reports corner 0 bottom-left.

    OpenCV's AprilTag dictionaries generate the marker rotated 180 degrees from that orientation
    (checked in tests/test_fields.py), so the image is rotated back.
    """
    black, total = _FAMILY_CELLS[family]
    d = cv2.aruco.getPredefinedDictionary(_ARUCO_DICTS[family])
    img = cv2.aruco.generateImageMarker(d, tag_id, black * px_per_cell)
    img = cv2.rotate(img, cv2.ROTATE_180)
    b = (total - black) // 2 * px_per_cell
    return cv2.copyMakeBorder(img, b, b, b, b, cv2.BORDER_CONSTANT, value=255)


def write_tag_textures(spec: FieldSpec, out_dir: Path, px_per_cell: int = 16, white=0.80, black=0.04) -> dict[int, str]:
    """Tag textures for renderers, with printed-paper albedos baked in (sRGB-encoded): matte white
    paper ~0.8, black ink ~0.04. Returns paths relative to out_dir's parent."""
    out_dir.mkdir(parents=True, exist_ok=True)

    def enc(x):
        return int(round(255 * (12.92 * x if x <= 0.0031308 else 1.055 * x ** (1 / 2.4) - 0.055)))

    paths = {}
    for t in spec.tags:
        p = out_dir / f"{spec.family}_{t.id:03d}.png"
        if not p.exists():
            img = tag_image(spec.family, t.id, px_per_cell)
            cv2.imwrite(str(p), np.where(img > 127, enc(white), enc(black)).astype(np.uint8))
        paths[t.id] = f"{out_dir.name}/{p.name}"
    return paths
