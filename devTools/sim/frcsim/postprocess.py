"""Sensor post-processing shared by every renderer: renders arrive as linear-light images of the
padded, undistorted camera; this applies lens distortion, light flicker, exposure, lens
obstruction, shot and read noise, and the output transfer curve, then quantizes to 8 bits.

Noise for camera c, frame k draws from rng(seed, "noise/c", k), so frames can be processed in any
order or in parallel and still reproduce.
"""

from __future__ import annotations

import zlib

import cv2
import numpy as np

from .camera import CameraModel

REFERENCE_EXPOSURE_S = 1e-3


def srgb_to_linear(x):
    x = np.asarray(x, dtype=np.float32)
    return np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)


def frame_rng(seed, cam_name, k):
    return np.random.default_rng([int(seed) & 0xFFFFFFFF, zlib.crc32(f"noise/{cam_name}".encode()), int(k)])


class DistortionMap:
    """For each output (distorted) pixel, where to sample the padded undistorted render."""

    def __init__(self, model: CameraModel, padded: CameraModel):
        self.identity = not model.has_distortion
        if self.identity:
            return
        u, v = np.meshgrid(np.arange(model.width, dtype=np.float64), np.arange(model.height, dtype=np.float64))
        und = model.undistort_pixels(np.stack([u.ravel(), v.ravel()], 1))
        dx = padded.cx - model.cx
        dy = padded.cy - model.cy
        self.mapx = (und[:, 0] + dx).reshape(model.height, model.width).astype(np.float32)
        self.mapy = (und[:, 1] + dy).reshape(model.height, model.width).astype(np.float32)

    def apply(self, img):
        if self.identity:
            return img
        return cv2.remap(img, self.mapx, self.mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def flicker_gain(t_center, exposure_s, hz, depth, phase, rows=None, readout_s=0.0):
    """Mean of 1 + depth cos(2 pi hz t + phase) over the exposure window. With a rolling shutter,
    one value per row (row r exposes at t + (r / rows - 0.5) * readout)."""
    if depth == 0:
        return 1.0
    if rows is not None and readout_s > 0:
        t = t_center + (np.arange(rows) / rows - 0.5) * readout_s
    else:
        t = np.asarray(t_center, dtype=float)
    x = np.pi * hz * exposure_s
    sinc = np.sinc(x / np.pi) if exposure_s > 0 else 1.0
    return 1.0 + depth * sinc * np.cos(2 * np.pi * hz * t + phase)


def obstruction_mask(width, height, spec, rng):
    """A soft smudge blob covering roughly spec['coverage'] of the frame, entering from an edge."""
    if not spec:
        return None
    cov = float(spec.get("coverage", 0.1))
    m = np.zeros((height, width), np.float32)
    edge = rng.integers(0, 4)
    r = np.sqrt(cov * width * height / np.pi) * 1.3
    cx = {0: 0, 1: width, 2: rng.uniform(0, width), 3: rng.uniform(0, width)}[int(edge)]
    cy = {0: rng.uniform(0, height), 1: rng.uniform(0, height), 2: 0, 3: height}[int(edge)]
    for _ in range(6):
        ox, oy = rng.normal(0, r * 0.3, 2)
        cv2.circle(m, (int(cx + ox), int(cy + oy)), int(r * rng.uniform(0.5, 0.9)), 1.0, -1)
    k = int(spec.get("softness_px", 60)) | 1
    return cv2.GaussianBlur(m, (k, k), 0)


class SensorModel:
    def __init__(self, sim, manifest, cam_index):
        cfg = sim.cfg
        cc = cfg["robot"]["cameras"]
        cond = cfg["conditions"]
        self.seed = cfg["seed"]
        self.name = f"cam{cam_index}"
        self.model = sim.rig.cam
        mc = manifest["camera"]
        padded = CameraModel(mc["width"], mc["height"], mc["fx"], mc["fy"], mc["cx"], mc["cy"])
        self.dist = DistortionMap(self.model, padded)
        self.exposure = manifest["shutter"]["exposure_s"]
        self.readout = manifest["shutter"]["readout_s"]
        self.gain = self.exposure / REFERENCE_EXPOSURE_S
        nz = cc["noise"]
        self.full_well = float(nz["full_well_e"])
        self.read_noise = float(nz["read_noise_e"])
        self.gamma = float(nz.get("gamma", 2.2))
        self.color = cc.get("color", "gray") == "color"
        fl = cond.get("flicker") or {}
        self.flicker_hz = float(fl.get("hz", 120.0))
        self.flicker_depth = float(fl.get("depth", 0.0))
        self.flicker_phase = float(sim.rng("flicker").uniform(0, 2 * np.pi))
        lo = cfg["disturbances"].get("lens_obstruction")
        if lo and self.name in lo.get("cams", ["cam0"]):
            self.mask = obstruction_mask(self.model.width, self.model.height, lo, sim.rng(f"obstruction/{self.name}"))
            self.mask_strength = float(lo.get("opacity", 0.85))
        else:
            self.mask = None

    def process(self, linear, k, t):
        """linear: float32 (H_pad, W_pad[, 3]) linear light at the reference exposure -> uint8."""
        img = linear
        if img.ndim == 3 and not self.color:
            img = img[..., 2] * 0.2126 + img[..., 1] * 0.7152 + img[..., 0] * 0.0722  # BGR
        img = self.dist.apply(img.astype(np.float32))
        g = flicker_gain(t, self.exposure, self.flicker_hz, self.flicker_depth, self.flicker_phase,
                         rows=img.shape[0], readout_s=self.readout)
        g = np.asarray(g, dtype=np.float32)
        if g.ndim == 1:
            g = g[:, None] if img.ndim == 2 else g[:, None, None]
        img = img * (self.gain * g)
        if self.mask is not None:
            blurred = cv2.GaussianBlur(img, (0, 0), 25) * 0.6
            m = self.mask * self.mask_strength
            if img.ndim == 3:
                m = m[..., None]
            img = img * (1 - m) + blurred * m
        rng = frame_rng(self.seed, self.name, k)
        e = np.clip(img, 0, None) * self.full_well
        e = e + rng.normal(0, 1, e.shape).astype(np.float32) * np.sqrt(e) + rng.normal(0, self.read_noise, e.shape).astype(np.float32)
        x = np.clip(e / self.full_well, 0, 1) ** (1.0 / self.gamma)
        return np.round(x * 255).astype(np.uint8)
