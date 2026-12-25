"""Modify existing datasets (plan item 5.8): any dataset in the FORMAT.md layout, real or simulated.

- augment_imu: add drivetrain vibration (speed-scaled, from the ground truth) and optional shock
  spikes to imu0. The camera motion is real and can't be changed, so these are IMU-side effects
  only: vibration displacement is micrometers, but shocks are recorded as IMU-only artifacts in
  photonvision.json, not as robot motion.
- augment_photometric: exposure gain, transfer curve, light flicker, added read noise and a lens
  obstruction on every camera image.
- insert_tags: draw AprilTags from a WPILib layout (in the dataset's world frame) into the images,
  through the ground-truth camera pose, intrinsics and distortion, brightness-matched to the local
  image, in linear light (the dataset's gamma from photonvision.json). With occlusion=True, real
  objects in front of a tag (from stereo depth, realtags.OcclusionMasker) hide it; otherwise tags
  are always drawn in front. realtags.place_tags finds a layout on the scene's real surfaces.
  Writes field.json so `frcsim validate` checks the result against the stock detector. Tags are
  motion-blurred over the exposure of the camera under test (exposure_s, or a global-shutter sensor
  preset), from the ground-truth poses across it: the dataset's own camera, often 10+ ms, isn't the
  one being tested (an FRC AprilTag pipeline runs ~1 ms). The background keeps the recording blur. Blur in
  linear light followed by the gamma curve pulls corners inward by about the blur size on
  gamma-encoded images (see README, *Cameras*); validation linearizes, so it measures geometry.

The source dataset is never modified: the destination is a copy (images hard-linked where the
filesystem allows, until a step rewrites them).
"""

from __future__ import annotations

import json
import os
import shutil
import zlib
from pathlib import Path

import cv2
import numpy as np

from . import geometry as geo
from .disturbances import Impact, Vibration
from .postprocess import DistortionMap, flicker_gain, frame_rng, obstruction_mask
from .render.opencv_backend import TagTextureCache, draw_tags_layer
from .validate import camera_poses, read_field, read_sensor_yaml


def _copy_dataset(src: Path, dst: Path, frames=False):
    """Copy a dataset by hard links. frames=True: the augmenter rewrites camera frames, so a dataset
    stored as lossless video is unpacked to PNGs in the copy (and the copy's video dropped)."""
    src, dst = Path(src), Path(dst)
    if dst.exists():
        shutil.rmtree(dst)

    def link_or_copy(s, d):
        try:
            os.link(s, d)
        except OSError:
            shutil.copy2(s, d)

    shutil.copytree(src, dst, copy_function=link_or_copy)
    if frames:
        from . import videostore

        videostore.unpack(dst)
        for name in videostore.VIDEOS:
            for v in (dst / "mav0").glob(f"cam*/{name}"):
                v.unlink()
    return src, dst


def _rewrite(path: Path, data: bytes | str):
    """Replace a (possibly hard-linked) file without touching the source's copy."""
    path.unlink()
    if isinstance(data, str):
        path.write_text(data, encoding="utf-8")
    else:
        path.write_bytes(data)


def _meta_note(dst: Path, note: str, **fields):
    p = dst / "photonvision.json"
    meta = json.loads(p.read_text(encoding="utf-8")) if p.exists() else {"format": "photonvision-vio-dataset", "version": 1}
    meta["notes"] = (meta.get("notes") or "") + f" | augmented: {note}"
    meta.setdefault("augmentations", []).append({"step": note, **fields})
    meta.update({k: v for k, v in fields.items() if k in ("tag_family", "tag_size_m")})
    _rewrite(p, json.dumps(meta, indent=2)) if p.exists() else p.write_text(json.dumps(meta, indent=2), encoding="utf-8")


def _load_gt(root: Path):
    gt = np.loadtxt(root / "mav0" / "state_groundtruth_estimate0" / "data.csv", delimiter=",", comments="#", ndmin=2)
    return gt[:, 0] * 1e-9, gt[:, 1:4], gt[:, 4:8]


def _rng(seed, name):
    return np.random.default_rng([int(seed) & 0xFFFFFFFF, zlib.crc32(name.encode())])


def augment_imu(src, dst, vibration="swerve", scale=1.0, seed=0, shock_rate_hz=0.0, log=print):
    src, dst = _copy_dataset(src, dst)
    imu_csv = dst / "mav0" / "imu0" / "data.csv"
    a = np.loadtxt(imu_csv, delimiter=",", comments="#", ndmin=2)
    t = a[:, 0] * 1e-9
    tg, p, q = _load_gt(dst)
    # Speed and yaw rate from ground truth (smoothed over ~50 ms).
    v = np.gradient(p, tg, axis=0)
    k = max(1, int(round(0.05 / np.median(np.diff(tg)))))
    ker = np.ones(k) / k
    speed_g = np.convolve(np.linalg.norm(v[:, :2], axis=1), ker, mode="same")
    R = geo.quat_to_matrix(q)
    yaw_g = np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0]))
    yr_g = np.convolve(np.gradient(yaw_g, tg), ker, mode="same")
    vib = Vibration(vibration, scale, t[0] - 0.1, t[-1] + 0.1,
                    lambda x: np.interp(x, tg, speed_g), lambda x: np.interp(x, tg, yr_g), _rng(seed, "aug/vibration"))
    st = vib.eval(t)
    shocks = []
    if shock_rate_hz > 0:
        rng = _rng(seed, "aug/shocks")
        tt = t[0]
        while True:
            tt += rng.exponential(1.0 / shock_rate_hz)
            if tt >= t[-1]:
                break
            shocks.append(Impact(t=float(tt), dv_mps=float(rng.uniform(0.1, 0.4)), direction_deg=float(rng.uniform(0, 360)),
                                 peak_g=float(rng.uniform(3, 10)), recover_s=0.05,
                                 kick_dps=[float(x) for x in rng.normal(0, 30, 3)]))
    for s in shocks:
        e = s.eval(t)
        st.dacc += e.dacc
        st.deul_d1 += e.deul_d1
    # Into the sensor frame: specific-force change R^T da; small-angle body rates ~ Euler rates.
    Ri = np.stack([np.interp(t, tg, R[:, i, j]) for i in range(3) for j in range(3)], 1).reshape(-1, 3, 3)
    a[:, 4:7] += np.einsum("nji,nj->ni", Ri, st.dacc)
    a[:, 1:4] += st.deul_d1
    lines = [imu_csv.read_text(encoding="utf-8").splitlines()[0]]
    lines += [f"{int(r[0])}," + ",".join(f"{x:.9f}" for x in r[1:]) for r in a]
    _rewrite(imu_csv, "\n".join(lines) + "\n")
    _meta_note(dst, f"imu vibration={vibration} scale={scale} shocks={len(shocks)} (IMU-only)", seed=seed,
               shocks=[s.t for s in shocks])
    log(f"[augment] imu: {len(a)} samples, vibration {vibration} x{scale}, {len(shocks)} shocks -> {dst}")


def _cams(dst):
    return [c for c in ("cam0", "cam1") if (dst / "mav0" / c / "data.csv").exists()]


def _frames(dst, cam):
    rows = [ln.split(",") for ln in (dst / "mav0" / cam / "data.csv").read_text().splitlines() if ln and not ln.startswith("#")]
    return [(int(r[0]), r[1].strip()) for r in rows]


def augment_photometric(src, dst, seed=0, gain=1.0, gamma=1.0, noise_e=0.0, flicker_depth=0.0, flicker_hz=120.0,
                        obstruction=0.0, exposure_s=1e-3, full_well_e=8000.0, log=print):
    src, dst = _copy_dataset(src, dst, frames=True)
    phase = float(_rng(seed, "aug/flicker").uniform(0, 2 * np.pi))
    n = 0
    for cam in _cams(dst):
        mask = None
        for k, (ts, fn) in enumerate(_frames(dst, cam)):
            p = dst / "mav0" / cam / "data" / fn
            img = cv2.imread(str(p), cv2.IMREAD_UNCHANGED)
            if mask is None and obstruction > 0:
                mask = obstruction_mask(img.shape[1], img.shape[0], {"coverage": obstruction}, _rng(seed, f"aug/obst/{cam}"))
            x = (img.astype(np.float32) / 255.0) ** 2.2
            g = gain * np.asarray(flicker_gain(ts * 1e-9, exposure_s, flicker_hz, flicker_depth, phase), dtype=np.float32)
            x = x * g
            if mask is not None:
                m = mask if x.ndim == 2 else mask[..., None]
                x = x * (1 - 0.85 * m) + cv2.GaussianBlur(x, (0, 0), 25) * 0.6 * 0.85 * m
            if noise_e > 0:
                x = x + frame_rng(seed, f"aug/{cam}", k).normal(0, noise_e / full_well_e, x.shape).astype(np.float32)
            out = np.clip(np.clip(x, 0, 1) ** (1 / (2.2 * gamma)) * 255, 0, 255).round().astype(np.uint8)
            ok, buf = cv2.imencode(".png", out)
            _rewrite(p, buf.tobytes())
            n += 1
    _meta_note(dst, f"photometric gain={gain} gamma={gamma} noise_e={noise_e} flicker={flicker_depth} obstruction={obstruction}",
               seed=seed)
    log(f"[augment] photometric: {n} images -> {dst}")


def tag_exposure(exposure_s=None, sensor=None):
    """The exposure (s) tags are blurred over: the camera under test's, not the dataset's. `sensor`
    names a camera_presets.yaml sensor (global shutter only); its exposure is `exposure_s`, or 1 ms,
    the scenarios' default and typical of a manual-exposure AprilTag pipeline."""
    if sensor is not None:
        from .optics import load_presets

        sh = load_presets()["sensors"][sensor]["shutter"]
        if sh["type"] != "global":
            raise ValueError(f"{sensor}: rolling shutter; inserted tags model global shutters only")
    return 1e-3 if exposure_s is None else float(exposure_s)


def _subframe_offsets(model, T_lo, T_hi, tags, size, exposure_s, max_step_px=0.5, max_n=32):
    """Times (s, relative to the frame) to average a tag over: enough that no corner moves more
    than max_step_px between neighbours."""
    if exposure_s <= 0:
        return np.zeros(1)
    move = 0.0
    for t in tags:
        c = t.corners_world(size)
        a, za = model.project(T_lo, c)
        b, zb = model.project(T_hi, c)
        if np.all(za > 0.05) and np.all(zb > 0.05):
            move = max(move, float(np.max(np.linalg.norm(a - b, axis=1))))
    n = int(np.clip(np.ceil(move / max_step_px) + 1, 2, max_n)) if move > max_step_px else 1
    return np.zeros(1) if n == 1 else np.linspace(-exposure_s / 2, exposure_s / 2, n)


def insert_tags(src, dst, layout, family="tag36h11", tag_size=0.1651, blur_sigma=0.3, occlusion=False,
                exposure_s=None, sensor=None, log=print):
    """exposure_s / sensor: the camera under test's shutter (tag_exposure). The tags are averaged
    over the ground-truth camera poses across that exposure, centered on the frame time; the real
    background keeps the recording camera's blur. exposure_s=0: no motion blur."""
    exposure_s = tag_exposure(exposure_s, sensor)
    src, dst = _copy_dataset(src, dst, frames=True)
    from .realtags import OcclusionMasker
    from .validate import sensor_gamma

    gamma = sensor_gamma(json.loads((dst / "photonvision.json").read_text(encoding="utf-8")))
    from .fields import _FAMILY_CELLS

    black, total = _FAMILY_CELLS[family]
    layout = Path(layout)
    tags = read_field(layout)
    tag_dicts = [{"id": t.id, "T": t.pose.reshape(-1).tolist(), "family": family, "full_size": tag_size * total / black}
                 for t in tags]
    textures = TagTextureCache()
    n = n_blurred = 0
    for c, cam in enumerate(_cams(dst)):
        model, _ = read_sensor_yaml(dst / "mav0" / cam / "sensor.yaml")
        pad, _ = model.padded_for_distortion()
        dmap = DistortionMap(model, pad)
        cam_d = {"fx": pad.fx, "fy": pad.fy, "cx": pad.cx, "cy": pad.cy}
        frames = _frames(dst, cam)
        t_ns = np.array([f[0] for f in frames], dtype=np.int64)
        T_wc, _ = camera_poses(dst, c, t_ns)
        half = int(round(exposure_s * 0.5e9))
        T_lo, _ = camera_poses(dst, c, t_ns - half)
        T_hi, _ = camera_poses(dst, c, t_ns + half)
        masker = OcclusionMasker(src, c) if occlusion else None
        for (ts, fn), T, Tl, Th in zip(frames, T_wc, T_lo, T_hi):
            p = dst / "mav0" / cam / "data" / fn
            img = cv2.imread(str(p), cv2.IMREAD_UNCHANGED)
            lin = (img.astype(np.float32) / 255.0) ** gamma
            gray = lin if lin.ndim == 2 else lin.mean(axis=2)

            def shade(tag, gray=gray, T=T):
                # Match the tag's white to the local scene brightness around where it lands.
                uv, d = model.project(T, np.asarray(tag["T"]).reshape(4, 4)[:3, 3][None])
                u, v = np.round(uv[0]).astype(int)
                if d[0] <= 0 or not (0 <= u < model.width and 0 <= v < model.height):
                    return 1.0
                r = 40
                patch = gray[max(v - r, 0):v + r, max(u - r, 0):u + r]
                # White paper is usually the brightest thing nearby: put it at or above the local
                # 90th percentile, never so dark that the white border loses its contrast.
                return float(np.clip(np.percentile(patch, 90) / 0.6, 0.45, 1.5)) if patch.size else 1.0

            offsets = _subframe_offsets(model, Tl, Th, tags, tag_size, exposure_s)
            if len(offsets) == 1:
                color, alpha = draw_tags_layer(pad.width, pad.height, cam_d, T, tag_dicts, textures, shade=shade)
            else:
                # Motion blur: average the tag layer over the exposure (linear light)
                subs, _ = camera_poses(dst, c, ts + np.round(offsets * 1e9).astype(np.int64))
                color = alpha = 0
                for Ts in subs:
                    cl, al = draw_tags_layer(pad.width, pad.height, cam_d, Ts, tag_dicts, textures, shade=shade)
                    color, alpha = color + cl / len(subs), alpha + al / len(subs)
                n_blurred += 1
            if alpha.max() <= 0:
                continue
            color, alpha = dmap.apply(color), dmap.apply(alpha)
            if masker is not None:
                vis = masker.visible(ts, fn, T, tag_dicts)
                color, alpha = color * vis, alpha * vis
            if blur_sigma > 0:
                color = cv2.GaussianBlur(color, (0, 0), blur_sigma)
                alpha = cv2.GaussianBlur(alpha, (0, 0), blur_sigma)
            if lin.ndim == 3:
                color, alpha = color[..., None], alpha[..., None]
            out = lin * (1 - alpha) + color
            out = np.clip(np.clip(out, 0, 1) ** (1 / gamma) * 255, 0, 255).round().astype(img.dtype)
            ok, buf = cv2.imencode(".png", out)
            _rewrite(p, buf.tobytes())
            n += 1
    fj = dst / "field.json"
    if fj.exists():
        fj.unlink()
    shutil.copy2(layout, fj)
    _meta_note(dst, f"inserted {len(tags)} {family} tags from {layout.name}" + (" with stereo occlusion" if occlusion else ""),
               tag_family=family, tag_size_m=tag_size, tag_exposure_s=exposure_s, tag_sensor=sensor)
    log(f"[augment] tags: drew into {n} images ({n_blurred} motion-blurred over {exposure_s * 1e3:.2f} ms) -> {dst}")
