"""Scenario variations for the pre-rendered library.

A scenario file fixes what a dataset is *about*: field year and variant, drivetrain, camera
sensor and lens, lighting preset, faults, and the shape of its path. Each variation k draws
everything else from what real FRC robots do, so that how well VIO or tag detection does on the
library is a measurement of the algorithm, not a property the library was tuned for:

- Variations are never rejected for what the robot would or would not see. A draw is retried
  only when it is physically impossible (a robot leaving the field or driving through a
  tag-bearing structure that is solid in the CAD scene; scenario.clearance_problems).
- Every value records whether it is measured (from FRC robot logs, devTools/datasets README
  "FRC robot logs") or assumed, in photonvision.json -> variation.

Sources of each axis:

  ego motion, trace scenarios   measured: a different real match window per variation from the
                                licensed trace pool (vioconv tracepool), randomly mirrored
  ego motion, path scenarios    measured: speed and acceleration limits from one real match
                                period (its 95th percentiles); assumed: waypoint jitter 0.25 m
  other robots                  measured: 5 (every FRC match has six robots, three per
                                alliance), each replaying a distinct real match window from the
                                pool, mirrored onto its alliance's half; assumed: which published
                                robot design each is (uniform over robots.yaml), its stickers,
                                added polycarbonate and mechanism motion (robots.py)
  collisions                    measured: 0.07 Hz of > 2 g in-band events, velocity change
                                0.5-2.0 m/s (accelerometer logs, two teams); assumed: the spike
                                shape (3-12 g, logs at 50 Hz cannot see it)
  hard_match scenarios          two of the other robots drive into the ego robot instead
                                (contact.py; assumed: when and how fast), and on the 2026 field it
                                replays real 2026 match play when those traces are at hand
  vibration level               measured: log-normal robot-to-robot spread, sigma 0.2
  camera mount                  assumed: height +-0.10 m, tilt +-8 deg around the scenario's
  lighting, crowd               assumed: brightness log-normal sigma 0.2; crowd density 0.3-1.0
  venue                         observed kinds (gym, hall, arena; venue.py, from FIRST's photo
                                albums and robot POV video); assumed: their shares (venue.KIND_SHARE)
  second camera                 assumed: half the rigs matched; the rest pair the scenario's
                                camera with one from CAMERA_POOL (own sensor and lens). The library
                                is global shutter only: rolling models keep their optics
  IMU device                    measured: drawn in proportion to how many FRC Java robot
                                projects on GitHub import each device's class (code search,
                                Dec 2026; IMU_SHARE below)
"""

from __future__ import annotations

import copy
import json
import zlib
from pathlib import Path

import numpy as np

from . import scenario as sc

OTHER_ROBOTS = 5
MATCH_PLAY_SHARES = 4
MAX_BLEND_M = 1.0  # match play: vision corrections in the log no larger than this, spread over about 2 s
DEFENDERS, CONTACT_EVERY_S = 2, 5.0  # hard_match: at least this often, 3 at the fewest
IMPACT_RATE_HZ = 0.07
IMPACT_DV = (0.5, 2.0)
IMPACT_PEAK_G = (3.0, 12.0)
VIBRATION_LOG_SD = 0.2
WAYPOINT_JITTER_M = 0.25
HARD_JITTER_M = 0.08  # hard_match paths cross terrain in lanes 1.5-1.9 m wide
MOUNT_HEIGHT_M = 0.10
MOUNT_TILT_DEG = 8.0
BRIGHTNESS_LOG_SD = 0.2
CROWD = (0.3, 1.0)
MAX_TRIES = 1000  # hits push hard-match robots around, so many of their draws are impossible
# GitHub code search hits for the device's Java import (language:Java), Dec 2026. navX: the Kauai
# Labs package is the navX-MXP era, the Studica package is navX2; ADIS16448 counts with ADIS16470.
# The stereo pair's second camera (assumed: no data on how teams pair cameras). Half the rigs are
# matched modules; the rest pair the scenario's camera with one drawn from cameras FRC robots
# carry (assumed list: Arducam OV9281/OV9782/OV2311/AR0234 boards with M12 lenses, the LifeCam
# HD-3000, the Raspberry Pi v1 camera), each with its own resolution, lens and color filter. The
# last two have rolling shutters; the library renders them with a global one.
MATCHED_PAIR_SHARE = 0.5
CAMERA_POOL = [("ov9281", "standard_70"), ("ov9281", "wide_100"), ("ov9782", "standard_70"), ("ov9782", "wide_100"),
               ("ov2311", "standard_70"), ("ar0234", "wide_100"), ("lifecam_hd3000", "lifecam"), ("ov5647_rolling", "narrow_50")]
IMU_SHARE = {"navx_mxp": 5176, "navx2_mxp": 960, "pigeon2": 2812, "pigeon1": 968, "adxrs450": 1248,
             "adis16470": 494 + 137, "canandgyro": 141}


class TracePool:
    def __init__(self, index_path):
        self.path = Path(index_path)
        self.dir = self.path.parent
        idx = json.loads(self.path.read_text(encoding="utf-8"))
        self.traces = idx["traces"]
        self.periods = [p for p in idx["periods"] if p.get("speed_p95") and p.get("accel_p95")]
        # Match play on another year's field (index_2026.json: over its bumps), if it is on this computer.
        self.match_play = {}
        for f in self.dir.glob("index_20*.json"):
            self.match_play[int(f.stem[6:])] = [
                t for t in json.loads(f.read_text(encoding="utf-8"))["traces"]
                if t["crossings"] >= 2 and t["max_blend_m"] < MAX_BLEND_M]

    def traces_for(self, phase, min_length, driving=True):
        """Windows for the ego robot: at least min_length long and, with driving, ones where the
        robot covers at least half a meter per second on average (the scenario is about a
        driving robot)."""
        pool = [t for t in self.traces if t["phase"] == phase
                and (not driving or t.get("distance_m", 1e9) >= 0.5 * t["length_s"])]
        out = [t for t in pool if t["length_s"] >= min_length - 1e-6]
        if not out:  # fall back to the longest of that phase
            longest = max(t["length_s"] for t in pool)
            out = [t for t in pool if t["length_s"] == longest]
        return out

    def others_for(self, phase, duration_s, min_fraction=0.6):
        """Windows for other robots, parked ones included at their real frequency: at least
        min_fraction of the clip (a robot whose window ends holds its last pose)."""
        out = [t for t in self.traces if t["phase"] == phase and t["length_s"] >= min_fraction * duration_s - 1e-6]
        return out or [t for t in self.traces if t["phase"] == phase]

    def file(self, t):
        return str((self.dir / t["file"]).resolve())


def phase_of(cfg):
    return "auto" if cfg["name"].startswith("auto") else "teleop"


def _rng(cfg, k, attempt=0):
    return np.random.default_rng([int(cfg["seed"]) & 0xFFFFFFFF, zlib.crc32(cfg["name"].encode()), k, attempt])


_START_X: dict = {}


def _start_x(path):
    if path not in _START_X:
        with open(path, encoding="utf-8") as f:
            row = next(ln for ln in f if ln.strip() and not ln.startswith("#"))
        _START_X[path] = float(row.split(",")[1])
    return _START_X[path]


def _place_others(sim, pool, phase, duration_s, rng, ego_log=None, tries=300, defenders=()):
    """Five other robots replaying distinct real match windows, three per alliance as in a match:
    two start on the ego robot's half of the field, three on the other (fewer by the DEFENDERS that
    drive into the ego robot: their sampled paths). Each is mirrored (x or
    180 deg to change sides, none or y to stay) and placed only where it is physically possible
    (scenario.path_problem). Returns the trace_robots list, or None."""
    from . import robots, terrain
    from .motion import TeleopTrace

    catalog = robots.catalog()
    models = robots.enabled()
    f = sim.field
    L, W = f.length, f.width
    t = np.linspace(sim.t0, sim.t1, 2000)
    t_start = sim.trajectory.planar.start_time
    ego_xy = sim.trajectory.chassis(t)[0][:, :2]
    solid = sc.solid_of(sim)
    ego_side = int(ego_xy[0, 0] >= L / 2)
    interior = sc.interior_tag_xy(f)
    choices = pool.others_for(phase, duration_s)
    used = {ego_log}  # one window per match log: windows of one log overlap
    placed, done = [], [("robot", ego_xy), *((f"defender {i}", d) for i, d in enumerate(defenders))]
    for want_side in [ego_side] * 2 + [1 - ego_side] * (3 - len(defenders)):
        for _ in range(tries):
            tr = choices[rng.integers(len(choices))]
            path = pool.file(tr)
            if (tr["collection"], tr["log"]) in used:
                continue
            side = int(_start_x(path) >= L / 2)
            mirror = (["x", "xy"] if side != want_side else [None, "y"])[rng.integers(2)]
            pl = TeleopTrace.from_csv(path, mirror=mirror, field_size=(L, W), smooth_s=0.5, start_time_s=t_start)
            xy = pl.eval(t).xy
            name = f"other robot {len(placed)}"
            if sc.path_problem(name, xy, f, done, interior=interior, solid=solid):
                continue
            if sim.ground and np.abs(np.diff(terrain.corner_heights(sim.ground, xy, pl.eval(t).yaw), axis=0)).max() > 0.05:
                continue  # it would climb the side of a bump
            used.add((tr["collection"], tr["log"]))
            done.append((name, xy))
            model = models[rng.integers(len(models))] if models else None
            placed.append({"trace_csv": path, "mirror": mirror, "model": model,
                           "alliance": "blue" if want_side == 0 else "red",
                           "size_m": list(catalog[model]["size_m"]) if model else
                           [float(rng.uniform(0.75, 1.0)), float(rng.uniform(0.75, 1.0)), float(rng.uniform(0.5, 1.2))]})
            break
        else:
            return None
    return placed


def _rest_s(cfg):
    """Seconds of a trace scenario that aren't trace: rest before and after, and the eases."""
    return cfg["timing"]["lead_s"] + cfg["timing"]["hold_s"] + cfg["robot"]["motion"]["ease_s"]


_FAST: dict = {}


def _fast_match(cfg, k, pool, choices):
    """The drivable windows with the most driving of one match; every variation gets another match, the
    fastest ones first. Without a drivable window, the half of CHOICES with the most driving."""
    from .motion import TeleopTrace

    speed = lambda t: t["distance_m"] / t["length_s"]
    key = (cfg["name"], str(pool.path), len(choices))
    if key not in _FAST:
        sim = sc.build(cfg)
        f, by_log = sim.field, {}
        rule = dict(interior=sc.interior_tag_xy(f), solid=sc.solid_of(sim), tag_clear=sc.BUMPER_CLEAR_M)
        for t in choices:
            path = TeleopTrace.from_csv(pool.file(t), smooth_s=0.5, ease_s=cfg["robot"]["motion"]["ease_s"])
            xy = path.eval(np.arange(path.start_time, path.end_time, 0.04)).xy
            if sc.path_problem("robot", xy, f, **rule) is None:
                by_log.setdefault((t["collection"], t["log"]), []).append(t)
        _FAST[key] = sorted(by_log.values(), key=lambda ts: -max(map(speed, ts)))
    matches = _FAST[key]
    if not matches:
        return sorted(choices, key=lambda t: -speed(t))[: max(1, len(choices) // 2)]
    ts = matches[k % len(matches)]
    return [t for t in ts if speed(t) >= 0.8 * max(map(speed, ts))]


def _draw(cfg, k, pool: TracePool, rng, duration_s, attempt=0):
    ph = phase_of(cfg)
    hard = bool(cfg.get("hard_match"))
    rc = cfg["robot"]
    mc = rc["motion"]
    over = {"robot": {"motion": {}, "cameras": {"mount": {}}}, "disturbances": {}, "conditions": {}}
    info = {}

    play = pool.match_play.get(cfg["field"]["year"]) if hard else None
    if play:  # real match play on this very field; every variation another window
        order = np.random.default_rng(int(cfg["seed"])).permutation(len(play))
        share = order[k % MATCH_PLAY_SHARES :: MATCH_PLAY_SHARES]  # so that no two of them draw the same
        t = play[share[(k // MATCH_PLAY_SHARES + attempt) % len(share)]]
        mirror = "xy" if rng.uniform() < 0.5 else None
        over["robot"]["motion"].update(type="trace", trace_csv=pool.file(t), trace_window_s=None, trace_mirror=mirror,
                                       smooth_s=0.5, ease_s=1.0)
        info["ego_trace"] = {"value": {**{k2: t[k2] for k2 in ("file", "collection", "license", "log", "t0", "t1", "crossings", "retraced")},
                                       "mirror": mirror}, "source": "measured"}
    elif mc["type"] == "trace":
        L = duration_s
        if hard:
            L -= _rest_s(cfg)
        choices = pool.traces_for(ph, L)
        if hard:
            choices = _fast_match(cfg, k, pool, choices)
        t = choices[rng.integers(len(choices))]
        mirror = "x" if rng.uniform() < 0.5 else None
        over["robot"]["motion"].update(trace_csv=pool.file(t), trace_window_s=None, trace_mirror=mirror, smooth_s=0.5)
        info["ego_trace"] = {"value": {**{k2: t[k2] for k2 in ("file", "collection", "license", "log", "t0", "t1")},
                                       "mirror": mirror}, "source": "measured"}
    else:
        per = [p for p in pool.periods if p["phase"] == ph] or pool.periods
        if hard:  # the faster half of the real match periods
            per = sorted(per, key=lambda p: -p["speed_p95"])[: max(1, len(per) // 2)]
        jitter = HARD_JITTER_M if hard else WAYPOINT_JITTER_M
        p = per[rng.integers(len(per))]
        vmax = float(np.clip(p["speed_p95"], 0.8, mc["max_speed"] if hard else 5.0))
        amax = float(np.clip(p["accel_p95"], 1.5, 12.0))
        segs = copy.deepcopy(mc["routes"][k % len(mc["routes"])] if mc["routes"] else mc["segments"])
        end = moved_end = None
        shift = rng.normal(0, jitter, 2) if hard and rc["drivetrain"] == "tank" else None
        for s in segs:
            w = np.asarray(s["waypoints"], float)
            # A hard tank path reverses along itself, so it shifts as a whole.
            moved = (w + (shift if shift is not None else rng.normal(0, jitter, w.shape))).round(3)
            if end is not None and np.allclose(w[0], end):
                moved[0] = moved_end  # a shared waypoint moves once, or the robot would teleport
            end, moved_end = w[-1], moved[-1].copy()
            s["waypoints"] = moved.tolist()
        over["robot"]["motion"].update(max_speed=vmax, max_accel=amax, max_lateral_accel=min(amax, 8.0), segments=segs)
        info["motion_limits"] = {"value": {"max_speed": vmax, "max_accel": amax, "from_log": p["log"].split("frc-log-collection")[-1],
                                           "period": [p["t0"], p["t1"]]}, "source": "measured"}
        info["waypoint_jitter_m"] = {"value": jitter, "source": "assumed"}

    over["disturbances"]["occluders"] = {"robots": [], "random_robots": 0, "trace_robots": []}

    if hard:
        pass  # opponents hit it: variation() plans the contacts
    else:
        over["disturbances"]["random_impacts"] = {"rate_hz": IMPACT_RATE_HZ, "dv_range": list(IMPACT_DV),
                                                  "peak_g_range": list(IMPACT_PEAK_G)}
        info["impacts"] = {"value": over["disturbances"]["random_impacts"],
                           "source": "measured rate and dv; assumed peak_g (logs sample at 50 Hz)"}
    vs = float(np.exp(rng.normal(0, VIBRATION_LOG_SD)))
    base_vs = float((cfg["disturbances"].get("vibration") or {}).get("scale", 1.0))
    over["disturbances"]["vibration"] = {"scale": base_vs * vs}
    info["vibration_scale"] = {"value": base_vs * vs, "source": "measured spread"}

    names = [n for n in IMU_SHARE if not (hard and n == "adxrs450")]  # hard runs are about 6-axis IMUs
    w = np.array([IMU_SHARE[n] for n in names], float)
    dev = names[rng.choice(len(names), p=w / w.sum())]
    over["robot"]["imu"] = {"preset": dev}
    info["imu"] = {"value": dev, "source": "measured share of FRC robot code"}

    mount = rc["cameras"]["mount"]
    xyz = list(mount["xyz_m"])
    xyz[2] = float(max(0.12, xyz[2] + rng.uniform(-MOUNT_HEIGHT_M, MOUNT_HEIGHT_M)))
    tilt = float(mount["tilt_up_deg"] + rng.uniform(-MOUNT_TILT_DEG, MOUNT_TILT_DEG))
    over["robot"]["cameras"]["mount"] = {"xyz_m": xyz, "tilt_up_deg": tilt}
    info["camera_mount"] = {"value": {"xyz_m": xyz, "tilt_up_deg": tilt}, "source": "assumed range"}

    b = float(cfg["conditions"].get("brightness", 1.0) * np.exp(rng.normal(0, BRIGHTNESS_LOG_SD)))
    crowd = float(rng.uniform(*CROWD))
    over["conditions"].update(brightness=b, crowd_density=crowd)
    info["lighting"] = {"value": {"brightness": b, "crowd_density": crowd}, "source": "assumed range"}

    if cfg["conditions"].get("background", "stands") != "none":
        from . import venue

        kinds = list(venue.KIND_SHARE)
        kind = str(rng.choice(kinds, p=[venue.KIND_SHARE[k] for k in kinds]))
        over["conditions"]["venue"] = kind
        info["venue"] = {"value": kind, "source": "observed venue kinds; assumed shares"}

    # The second camera: often the same module (a matched pair), else another camera FRC robots
    # carry, with its own sensor and lens. The rolling-shutter negative control keeps
    # its matched pair: it isolates the shutter.
    s0 = rc["cameras"].get("sensor") or "custom"
    l0 = (rc["cameras"].get("lens") or {}).get("preset") if isinstance(rc["cameras"].get("lens"), dict) else rc["cameras"].get("lens")
    control = rc["cameras"]["shutter"]["type"] == "rolling"
    if not control and rng.uniform() >= MATCHED_PAIR_SHARE:
        options = [c for c in CAMERA_POOL if (c[0], c[1]) != (s0, l0)]
        sensor, lens = options[rng.integers(len(options))]
        over["robot"]["cameras"]["cam1"] = {"sensor": sensor, "lens": lens, "shutter": {"type": "global", "readout_ms": 0.0}}
        info["stereo_cameras"] = {"value": {"cam0": [s0, l0], "cam1": [sensor, lens]},
                                  "source": "assumed: pool of cameras FRC robots carry, uniform; matched-pair share assumed"}
    else:
        info["stereo_cameras"] = {"value": "matched", "source": "negative control" if control else "assumed matched-pair share"}
    return over, info


def _defend(sim, rng):
    """Two opponents who drive into the robot throughout the run: (impacts, robots, log), or None if
    they don't get enough blows in, a head-on and a corner among them."""
    from . import contact, robots, terrain

    catalog, models = robots.catalog(), robots.enabled()
    names = [models[rng.integers(len(models))] if models else None for _ in range(DEFENDERS)]
    sizes = [tuple(catalog[m]["size_m"]) if m else (0.9, 0.9, 0.8) for m in names]
    interior, solid, f = sc.interior_tag_xy(sim.field), sc.solid_of(sim), sim.field
    free = lambda xy: sc.path_problem("defender", xy, f, interior=interior, solid=solid,
                                       tag_clear=sc.BUMPER_CLEAR_M if solid else 0.7, solid_clear=0.45) is None
    ego_free = lambda xy: sc.path_problem("robot", xy, f, interior=interior, solid=solid,
                                          tag_clear=sc.BUMPER_CLEAR_M if solid else 0.7) is None
    around = np.array([[a, b] for a in (-0.5, 0, 0.5) for b in (-0.5, 0, 0.5)])

    def level(xy):
        p = (xy[:, None] + around).reshape(-1, 2)
        return float(terrain.ground_height(f.year, f.length, p[:, 0], p[:, 1]).max()) < 0.005

    planar = sim.trajectory.planar
    enough = max(3, (planar.end_time - planar.start_time) / CONTACT_EVERY_S)
    for _ in range(6):
        got = contact.plan(planar.eval, planar.start_time, planar.end_time, rng, sizes, free, level, ego_free)
        if got and len(got[2]) >= enough and {c["kind"] for c in got[2]} == {"head_on", "corner"} and all(got[1]):
            break
    else:
        return None
    x = planar.eval(np.array([planar.start_time])).xy[0, 0]
    alliance = "red" if x < f.length / 2 else "blue"
    return got[0], [{"knots": k, "size_m": list(s), "model": m or "box", "alliance": alliance}
                    for k, s, m in zip(got[1], sizes, names)], got[2]


def variation(scenario_path, k: int, pool: TracePool):
    """(seed, overrides, info) for variation k of a scenario; deterministic in (scenario, k)."""
    cfg = sc.load(scenario_path)
    base = sc.build(cfg)
    duration = float(base.t1 - base.t0)
    # Distinct per scenario and variation (two scenarios may share a base seed).
    seed = zlib.crc32(f"{cfg['name']}:{cfg['seed']}:{k}".encode()) & 0x7FFFFFFF
    ph = phase_of(cfg)
    problems = []
    for attempt in range(MAX_TRIES):
        rng = _rng(cfg, k, attempt)
        over, info = _draw(cfg, k, pool, rng, duration, attempt)
        try:
            sim = sc.build(sc.load(scenario_path, seed=seed, overrides=over))
        except ValueError as e:  # e.g. a jittered tank path that would need a turn in place
            problems = [f"robot path impossible: {e}"]
            continue
        problems = sc.clearance_problems(sim)
        if problems:
            continue
        ego = (info.get("ego_trace") or {}).get("value")
        defended = []
        if cfg.get("hard_match"):
            hits = _defend(sim, rng)
            if hits is None:
                problems = ["no room for the defenders"]
                continue
            over["disturbances"]["impacts"], over["disturbances"]["occluders"]["knot_robots"], log = hits
            info["contacts"] = {"value": log, "source": "assumed: when, where and how fast opponents hit; computed: what it does (contact.py)"}
            try:
                sim = sc.build(sc.load(scenario_path, seed=seed, overrides=over))
            except ValueError as e:
                problems = [str(e)]
                continue
            problems = sc.clearance_problems(sim)
            if problems:
                continue
            t = np.linspace(sim.t0, sim.t1, 2000)
            defended = [o.path.eval(t).xy for o in sim.occluders]
        others = _place_others(sim, pool, ph, duration, rng, ego and (ego["collection"], ego["log"]), defenders=defended)
        if others is None:
            problems = ["no room for five other robots"]
            continue
        over["disturbances"]["occluders"]["trace_robots"] = others
        problems = sc.clearance_problems(sc.build(sc.load(scenario_path, seed=seed, overrides=over)))
        if not problems:
            if defended:
                info["defenders"] = {"value": [{"model": o["model"], "alliance": o["alliance"]}
                                               for o in over["disturbances"]["occluders"]["knot_robots"]], "source": "assumed"}
            info["other_robots"] = {"value": [{"file": Path(o["trace_csv"]).name, "mirror": o["mirror"]} for o in others],
                                    "source": "measured (count and 3 per alliance: FRC rules; motion: distinct real match windows)"}
            info["other_robot_models"] = {"value": [{"model": o["model"], "alliance": o["alliance"]} for o in others],
                                          "source": "assumed: uniform over robots.yaml's published designs (KitBot, WCP "
                                                    "Competitive Concept, Everybot); their looks (stickers, added "
                                                    "polycarbonate, mechanism motion) also assumed"}
            info["k"] = k
            info["attempts"] = attempt + 1
            return seed, over, info
    raise RuntimeError(f"{cfg['name']} variation {k}: no physically valid draw in {MAX_TRIES} tries "
                       f"(last: {problems})")
