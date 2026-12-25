"""Scenario files (YAML) -> fully resolved simulation objects.

A scenario plus a seed determines the dataset. Every random choice draws from a named stream,
`rng(name)`, seeded from (seed, crc32(name)), so streams don't shift when another part of the
scenario changes. See scenarios/README.md for the schema.
"""

from __future__ import annotations

import copy
import zlib
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from . import camera as cam
from . import disturbances as dist
from . import fields
from . import geometry as geo
from . import imu
from .motion import ScriptedPath, TeleopTrace
from .trajectory import Trajectory

DEFAULTS = {
    "name": "unnamed",
    "seed": 0,
    "description": "",
    "field": {"year": 2024, "variant": None, "tags": True, "mesh": None, "cad": False},
    "timing": {"start_s": 1.0, "lead_s": 0.5, "hold_s": 0.5, "duration_s": None},
    "robot": {
        "drivetrain": "swerve",
        "frame_m": [0.8, 0.8, 0.25],
        "motion": {
            "type": "path",
            # Defaults from FRC robot logs (2024 swerve, teams 1257, 2204, 1741; teleop while
            # moving): speed p90 2.6-3.4 m/s, acceleration p90 7-8 m/s^2 (0.5 s window). See
            # devTools/datasets README, "FRC robot logs".
            "max_speed": 3.4,
            "max_accel": 7.5,
            "max_lateral_accel": 5.0,
            "pause_s": 0.3,
            "heading": "tangent",
            "segments": [],
            "trace_csv": None,
            "trace_yaw_degrees": False,
            "trace_window_s": None,
            "trace_mirror": None,
            "smooth_s": 0.05,
        },
        "imu": {"preset": "navx2_mxp", "offset_m": [0.0, 0.0, 0.15], "yaw_deg": 0.0, "overrides": {}},
        "cameras": {
            "mount": {"xyz_m": [0.25, 0.0, 0.45], "tilt_up_deg": 15.0, "yaw_deg": 0.0, "roll_deg": 0.0},
            "baseline_m": 0.10,
            "resolution": [1280, 800],
            "hfov_deg": 70.0,
            "fps": 60.0,
            "exposure_ms": 1.0,
            "distortion": [0.0, 0.0, 0.0, 0.0, 0.0],
            "shutter": {"type": "global", "readout_ms": 0.0},
            "color": "gray",
            "noise": {"full_well_e": 8000.0, "read_noise_e": 3.0, "gamma": 2.2},
        },
    },
    "conditions": {
        "lighting": "arena",
        "brightness": 1.0,
        "flicker": {"hz": 120.0, "depth": 0.0},
        "motion_blur": True,
        "crowd_density": 0.5,
        "clutter": 12,
        "background": "stands",  # "none": no venue at all
        "venue": "gym",  # gym | hall | arena (venue.py)
    },
    "disturbances": {
        "vibration": {"preset": "auto", "scale": 1.0},
        "impacts": [],
        "random_impacts": None,
        "wheel_slip": {},
        "occluders": {"robots": [], "random_robots": 0, "trace_robots": []},
        "lens_obstruction": None,
        "dust": [],
        "random_dust": None,
        "dropouts": [],
        "random_dropouts": None,
    },
    "render": {"backend": "isaac", "engine": "cycles", "samples": 32, "denoise": True, "max_frames": None},
    "outputs": {"gt_rate_hz": 200.0, "odometry_rate_hz": 50.0, "images": True},
}


def deep_merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def load(path_or_dict, seed=None, overrides=None) -> dict:
    if isinstance(path_or_dict, (str, Path)):
        p = Path(path_or_dict)
        with open(p, encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        raw.setdefault("name", p.stem)
        base_dir = p.parent
    else:
        raw = dict(path_or_dict)
        base_dir = Path.cwd()
    raw = _expand_presets(raw)
    cfg = deep_merge(DEFAULTS, raw)
    if overrides:
        cfg = deep_merge(cfg, _expand_presets(overrides))
    if seed is not None:
        cfg["seed"] = int(seed)
    from . import optics

    cfg["robot"]["cameras"] = optics.cap_resolution(optics.expand_cam1(cfg["robot"]["cameras"]))
    cfg["_base_dir"] = str(base_dir.resolve())
    return cfg


def _expand_presets(raw: dict) -> dict:
    """Camera sensor/lens presets sit between the defaults and what the scenario sets itself."""
    cams = ((raw or {}).get("robot") or {}).get("cameras")
    if not cams or not ("sensor" in cams or "lens" in cams):
        return raw
    from . import optics

    if cams.get("lens") is not None and ({"hfov_deg", "distortion"} & set(cams)):
        raise ValueError("robot.cameras: set either lens (which defines hfov and distortion) or hfov_deg/distortion")
    out = copy.deepcopy(raw)
    out["robot"]["cameras"] = optics.expand_camera(cams)
    return out


def rng_for(seed: int, name: str) -> np.random.Generator:
    return np.random.default_rng([int(seed) & 0xFFFFFFFF, zlib.crc32(name.encode())])


@dataclass
class Occluder:
    """Another robot moving through the scene: a published robot model (robots.yaml), or a box
    when model is None. size is its footprint and height (path checks; the box)."""

    size: tuple
    color: tuple
    path: ScriptedPath
    model: str | None = None
    alliance: str = "red"


@dataclass
class Sim:
    cfg: dict
    field: fields.FieldSpec
    trajectory: Trajectory
    rig: cam.StereoRig
    T_CS: np.ndarray
    imu_params: dict
    t0: float
    t1: float
    frame_times: np.ndarray
    occluders: list

    def rng(self, name) -> np.random.Generator:
        return rng_for(self.cfg["seed"], name)

    def T_S_cam(self, i):
        return geo.inv_T(self.T_CS) @ self.rig.T_chassis_cam(i)

    def T_world_cam(self, i, t):
        """World-from-camera (optical) at times t, shape (N, 4, 4)."""
        b = self.trajectory.body(t)
        return b.T @ self.T_S_cam(i)


def build(cfg: dict) -> Sim:
    seed = cfg["seed"]
    fc = cfg["field"]
    field = fields.load_field(fc["year"], fc.get("variant"), tags=bool(fc.get("tags", True)))
    rc = cfg["robot"]
    mc = rc["motion"]
    timing = cfg["timing"]
    t_motion = timing["start_s"] + timing["lead_s"]
    if mc["type"] == "path":
        if not mc["segments"]:
            raise ValueError("motion.type path needs at least one segment")
        planar = ScriptedPath(
            mc["segments"],
            rc["drivetrain"],
            mc["heading"],
            mc["max_speed"],
            mc["max_accel"],
            mc["max_lateral_accel"],
            mc["pause_s"],
            start_time_s=t_motion,
        )
    elif mc["type"] == "trace":
        csv = Path(cfg["_base_dir"]) / mc["trace_csv"]
        planar = TeleopTrace.from_csv(csv, window_s=mc["trace_window_s"], mirror=mc["trace_mirror"],
                                      field_size=(field.length, field.width), smooth_s=mc["smooth_s"],
                                      yaw_in_degrees=mc["trace_yaw_degrees"], start_time_s=t_motion)
    else:
        raise ValueError(f"unknown motion type {mc['type']!r}")

    t0 = float(timing["start_s"])
    t1 = planar.end_time + float(timing["hold_s"])
    if timing.get("duration_s"):
        t1 = t0 + float(timing["duration_s"])

    ic = rc["imu"]
    T_CS = geo.mount_transform(ic["offset_m"], 0.0, 0.0, ic["yaw_deg"])

    dc = cfg["disturbances"]
    disturbances = []
    vc = dc.get("vibration") or {}
    vpreset = vc.get("preset", "auto")
    if vpreset == "auto":
        vpreset = rc["drivetrain"]
    if vpreset != "none" and vc.get("scale", 1.0) > 0:
        disturbances.append(
            dist.Vibration(
                vpreset,
                float(vc.get("scale", 1.0)),
                t0 - 0.1,
                t1 + 0.1,
                lambda t: np.linalg.norm(planar.eval(t).vxy, axis=1),
                lambda t: planar.eval(t).dyaw,
                rng_for(seed, "vibration"),
            )
        )
    for imp in dc.get("impacts") or []:
        disturbances.append(dist.Impact(**imp))
    ri = dc.get("random_impacts")
    if ri:
        disturbances.extend(
            dist.random_impacts(
                rng_for(seed, "impacts"),
                t_motion,
                planar.end_time,
                ri.get("rate_hz", 0.2),
                tuple(ri.get("dv_range", (0.2, 1.0))),
                tuple(ri.get("peak_g_range", (3.0, 12.0))),
                ri.get("kick_dps", 60.0),
            )
        )
    traj = Trajectory(planar, disturbances, T_CS)

    cc = rc["cameras"]
    w, h = cc["resolution"]
    from . import optics

    def model_of(c):
        w, h = c["resolution"]
        if c.get("lens"):
            lens = optics.Lens.from_config(c["lens"])
            f, coeffs, _ = optics.fit_lens(lens, w, h)
            return cam.CameraModel(int(w), int(h), f, f, (w - 1) / 2.0, (h - 1) / 2.0, coeffs)
        return cam.CameraModel.from_hfov(w, h, c["hfov_deg"], c["distortion"])

    model = model_of(cc)
    model1 = model_of(optics.camera_for(cc, 1)) if cc.get("cam1") else None
    mount = cc["mount"]
    rig = cam.StereoRig(
        model,
        float(cc["baseline_m"]),
        cam.rig_mount(mount["xyz_m"], mount.get("tilt_up_deg", 0.0), mount.get("yaw_deg", 0.0), mount.get("roll_deg", 0.0)),
        model1,
    )
    fps = float(cc["fps"])
    n_frames = int(np.floor((t1 - t0) * fps)) + 1
    frame_times = t0 + np.arange(n_frames) / fps
    mf = cfg["render"].get("max_frames")
    if mf:
        frame_times = frame_times[: int(mf)]

    occ = _occluders(cfg, field, rng_for(seed, "occluders"), t_motion, t1)
    return Sim(cfg, field, traj, rig, T_CS, imu.preset(ic["preset"], ic.get("overrides")), t0, t1, frame_times, occ)


def _occluders(cfg, field, rng, t_start, t_end):
    from . import robots

    oc = cfg["disturbances"].get("occluders") or {}
    out = []
    colors = [(0.7, 0.1, 0.1), (0.1, 0.2, 0.7)]
    catalog = robots.catalog()
    models = robots.enabled()
    mrng = rng_for(cfg["seed"], "robot_models")

    def model_of(r):
        """A robot's model: its `model` key ("box" for none), else drawn from the catalog."""
        m = r.get("model", "auto")
        if m == "auto":
            return models[mrng.integers(len(models))] if models else None
        return None if m in (None, "box") else m

    def occluder(r, size, color, path):
        m = model_of(r)
        alliance = r.get("alliance") or ("red" if len(out) % 2 == 0 else "blue")
        size = tuple(catalog[m]["size_m"]) if m and "size_m" not in r else size
        return Occluder(size, tuple(r.get("color", colors[0] if alliance == "red" else colors[1])), path, m, alliance)

    for r in oc.get("robots") or []:
        p = ScriptedPath(r["segments"], "swerve", "tangent", r.get("max_speed", 2.5), r.get("max_accel", 3.0), 3.0,
                         r.get("pause_s", 0.3), start_time_s=t_start + r.get("delay_s", 0.0))
        out.append(occluder(r, tuple(r.get("size_m", [0.9, 0.9, 1.0])), None, p))
    # Robots that replay real match traces: {trace_csv, window_s: [t0, t1], mirror, smooth_s, size_m}.
    for r in oc.get("trace_robots") or []:
        p = TeleopTrace.from_csv(Path(cfg["_base_dir"]) / r["trace_csv"], window_s=r.get("window_s"),
                                 mirror=r.get("mirror"), field_size=(field.length, field.width),
                                 smooth_s=r.get("smooth_s", 0.5), start_time_s=t_start)
        out.append(occluder(r, tuple(r.get("size_m", [0.9, 0.9, 1.0])), None, p))
    for k in range(int(oc.get("random_robots", 0))):
        pts = np.column_stack([rng.uniform(1.5, field.length - 1.5, 4), rng.uniform(1.0, field.width - 1.0, 4)])
        p = ScriptedPath([{"waypoints": pts.tolist()}], "swerve", "tangent", rng.uniform(1.5, 3.0), 3.0, 3.0, 0.0,
                         start_time_s=t_start + rng.uniform(0, 1.0))
        size = (rng.uniform(0.75, 1.0), rng.uniform(0.75, 1.0), rng.uniform(0.5, 1.2))
        out.append(occluder({}, size, None, p))
    return out


def interior_tag_xy(field) -> list:
    """Floor positions of tags on structures inside the field (solid in the CAD scene)."""
    return [tag.pose[:2, 3] for tag in field.tags
            if min(tag.pose[0, 3], field.length - tag.pose[0, 3], tag.pose[1, 3], field.width - tag.pose[1, 3]) >= 0.3]


def path_problem(name, xy, field, others=(), margin=0.45, tag_clear=0.7, robot_clear=0.75, interior=None):
    """Why a robot's path (xy samples) is physically impossible, or None: leaving the field, driving
    through a tag-bearing structure, or through another robot (bumpers touch at ~0.8 m)."""
    if not np.all((xy[:, 0] > margin) & (xy[:, 0] < field.length - margin)
                  & (xy[:, 1] > margin) & (xy[:, 1] < field.width - margin)):
        return f"{name} leaves the field"
    for p in (interior_tag_xy(field) if interior is None else interior):
        d = float(np.min(np.linalg.norm(xy - p, axis=1)))
        if d < tag_clear:
            return f"{name} passes {d:.2f} m from a tag structure"
    for oname, oxy in others:
        d = float(np.min(np.linalg.norm(xy - oxy, axis=1)))
        if d < robot_clear:
            return f"{name} passes {d:.2f} m from {oname}"
    return None


def clearance_problems(sim, n=2000, **kw) -> list[str]:
    """Physical plausibility of every robot's path (not of what the cameras will see)."""
    t = np.linspace(sim.t0, sim.t1, n)
    interior = interior_tag_xy(sim.field)
    paths = [("robot", sim.trajectory.planar)] + [(f"other robot {i}", o.path) for i, o in enumerate(sim.occluders)]
    out, done = [], []
    for name, pl in paths:
        xy = pl.eval(t).xy
        prob = path_problem(name, xy, sim.field, done, interior=interior, **kw)
        if prob:
            out.append(prob)
        done.append((name, xy))
    return out


def resolved_yaml(cfg: dict) -> str:
    c = {k: v for k, v in cfg.items() if not k.startswith("_")}
    return yaml.safe_dump(c, sort_keys=False)
