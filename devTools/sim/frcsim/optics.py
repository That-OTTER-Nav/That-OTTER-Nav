"""Lenses and sensors: projections, the OpenCV distortion fitted to them, and presets.

A lens is defined physically: a projection r = f g(theta) from ray angle to image radius and the
horizontal field of view across the sensor. The dataset's calibration is the OpenCV model fitted
to that projection: 5 coefficients (k1, k2, p1, p2, k3) when they fit to `FIT_TOLERANCE_PX`, else
the 8-coefficient rational model (k1, k2, p1, p2, k3, k4, k5, k6), which PhotonVision's OPENCV8
calibration uses and which fits every preset lens to well under 0.02 px. Rendering and ground truth
both use the fitted model, so they agree exactly; `fit_error_px` reports how far it is from the
ideal projection.
"""

from __future__ import annotations

from dataclasses import dataclass
from importlib import resources

import numpy as np
import yaml

FIT_TOLERANCE_PX = 0.02
MAX_RESOLUTION = (1280, 800)  # largest camera output, whatever the sensor offers

PROJECTIONS = {
    "rectilinear": np.tan,
    "equidistant": lambda t: t,
    "equisolid": lambda t: 2 * np.sin(t / 2),
    "stereographic": lambda t: 2 * np.tan(t / 2),
    "orthographic": np.sin,
}


@dataclass
class Lens:
    projection: str = "rectilinear"
    hfov_deg: float = 70.0
    blend: float = 1.0
    vignetting_power: float = 0.0
    blur_px: tuple = (0.0, 0.0)
    lateral_ca_px: float = 0.0

    @classmethod
    def from_config(cls, c: dict) -> "Lens":
        known = {k: c[k] for k in cls.__dataclass_fields__ if k in c}
        if "blur_px" in known:
            b = known["blur_px"]
            known["blur_px"] = (float(b), float(b)) if np.isscalar(b) else (float(b[0]), float(b[1]))
        if known.get("projection", "rectilinear") not in PROJECTIONS:
            raise ValueError(f"unknown lens projection {known['projection']!r}; have {sorted(PROJECTIONS)}")
        return cls(**known)

    def radius(self, theta):
        """Normalized image radius (units of focal length) of a ray at angle theta."""
        w = 0.0 if self.projection == "rectilinear" else float(self.blend)
        return (1 - w) * np.tan(theta) + w * PROJECTIONS[self.projection](theta)


def fit_lens(lens: Lens, width: int, height: int):
    """Returns (focal length px, OpenCV distortion (5 or 8), max fit error px over the image)."""
    half_fov = np.radians(lens.hfov_deg) / 2
    if half_fov >= np.pi / 2:
        raise ValueError(f"hfov {lens.hfov_deg} deg: a pinhole model needs under 180 degrees")
    f = (width / 2) / lens.radius(half_fov)
    r_corner = np.hypot(width / 2, height / 2) / f
    # The ray angle that lands on the image corner (radius is increasing in theta).
    lo, hi = 0.0, np.pi / 2 - 1e-4
    if lens.radius(hi) < r_corner:
        raise ValueError(f"lens {lens}: the image corner is past 90 degrees off axis")
    for _ in range(80):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if lens.radius(mid) < r_corner else (lo, mid)
    theta = np.linspace(1e-4, min(hi * 1.02, np.pi / 2 - 1e-3), 800)
    ru, rd = np.tan(theta), lens.radius(theta)
    if lens.projection == "rectilinear" or np.allclose(ru, rd):
        return f, np.zeros(5), 0.0
    # 5-term: rd = ru (1 + k1 ru^2 + k2 ru^4 + k3 ru^6)
    A = np.column_stack([ru ** 3, ru ** 5, ru ** 7])
    k = np.linalg.lstsq(A, rd - ru, rcond=None)[0]
    model = ru + A @ k
    err = f * np.abs(model - rd).max()
    if err <= FIT_TOLERANCE_PX and np.all(np.diff(model) > 0):
        return f, np.array([k[0], k[1], 0.0, 0.0, k[2]]), float(err)
    # Rational: rd (1 + k4 ru^2 + k5 ru^4 + k6 ru^6) = ru (1 + k1 ru^2 + k2 ru^4 + k3 ru^6), linear in k.
    A = np.column_stack([ru ** 3, ru ** 5, ru ** 7, -rd * ru ** 2, -rd * ru ** 4, -rd * ru ** 6])
    k = np.linalg.lstsq(A, rd - ru, rcond=None)[0]
    model = ru * (1 + k[0] * ru ** 2 + k[1] * ru ** 4 + k[2] * ru ** 6) / (1 + k[3] * ru ** 2 + k[4] * ru ** 4 + k[5] * ru ** 6)
    err = f * np.abs(model - rd).max()
    if not np.all(np.diff(model) > 0):
        raise ValueError(f"lens {lens}: no monotonic OpenCV fit")
    return f, np.array([k[0], k[1], 0.0, 0.0, k[2], k[3], k[4], k[5]]), float(err)


def load_presets() -> dict:
    with resources.files(__package__).joinpath("camera_presets.yaml").open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def expand_camera(cams: dict) -> dict:
    """A scenario's `robot.cameras` with its sensor and lens presets filled in under the keys it
    sets itself. `sensor: ov9281` adds resolution, color, shutter, noise; `lens: wide_100` (or a
    dict, optionally with `preset:`) becomes the lens dict."""
    import copy

    from .scenario import deep_merge

    presets = load_presets()
    cams = copy.deepcopy(cams)
    s = cams.get("sensor")
    if isinstance(s, str):
        if s not in presets["sensors"]:
            raise ValueError(f"unknown camera sensor {s!r}; have {sorted(presets['sensors'])}")
        base = {k: v for k, v in presets["sensors"][s].items() if k != "comment"}
        cams = deep_merge(base, cams)
    lens = cams.get("lens")
    if lens is not None:
        if isinstance(lens, str):
            lens = {"preset": lens}
        name = lens.get("preset")
        if name:
            if name not in presets["lenses"]:
                raise ValueError(f"unknown lens {name!r}; have {sorted(presets['lenses'])}")
            lens = deep_merge(presets["lenses"][name], lens)
        cams["lens"] = lens
    return cams


def expand_cam1(cams: dict) -> dict:
    """The final `robot.cameras` with cam1's own camera expanded. `cam1_sensor: ov9782` (or
    `cam1: {sensor: ..., lens: ..., exposure_ms: ...}`) gives cam1 its own sensor preset
    (resolution, color, shutter, noise) and, with `lens`, its own optics; what cam1 doesn't set is
    the pair's. Mount, baseline and trigger (frame rate) stay shared: the two cameras are on one
    bar and triggered together."""
    import copy

    from .scenario import deep_merge

    cams = copy.deepcopy(cams)
    s1 = cams.pop("cam1_sensor", None)
    c1 = copy.deepcopy(cams.get("cam1") or {})
    if s1:
        c1.setdefault("sensor", s1)
    if not c1:
        cams.pop("cam1", None)
        return cams
    presets = load_presets()
    out = {}
    if isinstance(c1.get("sensor"), str):
        name = c1["sensor"]
        if name not in presets["sensors"]:
            raise ValueError(f"unknown camera sensor {name!r}; have {sorted(presets['sensors'])}")
        out = {k: copy.deepcopy(v) for k, v in presets["sensors"][name].items() if k != "comment"}
        out["sensor"] = name
    lens = c1.get("lens")
    if lens is not None:
        if isinstance(lens, str):
            lens = {"preset": lens}
        if lens.get("preset"):
            if lens["preset"] not in presets["lenses"]:
                raise ValueError(f"unknown lens {lens['preset']!r}; have {sorted(presets['lenses'])}")
            lens = deep_merge(presets["lenses"][lens["preset"]], lens)
        out["lens"] = lens
    out = deep_merge(out, {k: v for k, v in c1.items() if k not in ("sensor", "lens")})
    if out.get("sensor") == cams.get("sensor") and set(out) <= {"sensor"} | set(SENSOR_KEYS) | {"resolution", "shutter"}:
        cams.pop("cam1", None)  # the same camera twice: a matched pair
        return cams
    cams["cam1"] = out
    return cams


def cap_resolution(cams: dict) -> dict:
    """Both cameras' output limited to MAX_RESOLUTION. A larger sensor is scaled down whole, as its
    binned modes are: same field of view, square pixels, even sizes for the video encoder."""
    out = dict(cams)
    if out.get("resolution"):
        w, h = out["resolution"]
        s = min(MAX_RESOLUTION[0] / w, MAX_RESOLUTION[1] / h)
        if s < 1:
            out["resolution"] = [int(w * s + 1e-6) // 2 * 2, int(h * s + 1e-6) // 2 * 2]
    if out.get("cam1"):
        out["cam1"] = cap_resolution(out["cam1"])
    return out


SENSOR_KEYS = ("color", "cfa", "qe", "mono_rgb", "noise", "bit_depth")


def camera_for(cams: dict, index: int) -> dict:
    """One camera's settings: the pair's, with cam1's own sensor, optics or exposure where it has
    them (a heterogeneous pair)."""
    from .scenario import deep_merge

    base = {k: v for k, v in cams.items() if k != "cam1"}
    c1 = cams.get("cam1")
    if index == 0 or not c1:
        return base
    if "sensor" in c1:  # another sensor: none of cam0's sensor-specific values carry over
        for k in SENSOR_KEYS:
            base.pop(k, None)
    if "lens" in c1:
        base.pop("hfov_deg", None)
        base.pop("distortion", None)
    elif "hfov_deg" in c1:
        base.pop("lens", None)
    return deep_merge(base, c1)
