"""Sensor post-processing shared by every renderer: renders arrive as linear-light images of the
padded, undistorted camera; this applies the lens (distortion with anti-alias pre-filtering,
lateral chromatic aberration, vignetting, blur), light flicker, exposure, lens obstruction, and
the sensor, then quantizes to 8 bits.

Sensors are mono (luminance) or color. A color sensor sees camera RGB (scene sRGB through a
channel-crosstalk matrix, times each channel's sensitivity), samples it through its Bayer filter,
adds shot and read noise per photosite, quantizes at its ADC depth, and is demosaiced (OpenCV
edge-aware), white balanced and color corrected back to sRGB, as a camera ISP does. Output is BGR.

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
    """For each output (distorted) pixel, where to sample the padded undistorted render.

    With `lateral_ca_px`, also one map per color channel: red is magnified so it lands that many
    pixels outward of green at the image corner, blue the same inward. Where the lens compresses
    the render (wide lenses, toward the corners), the render is pre-blurred in proportion, so
    bilinear sampling doesn't alias."""

    def __init__(self, model: CameraModel, padded: CameraModel, lateral_ca_px: float = 0.0):
        self.identity = not model.has_distortion and not lateral_ca_px
        u, v = np.meshgrid(np.arange(model.width, dtype=np.float64), np.arange(model.height, dtype=np.float64))
        c = np.array([model.cx, model.cy])
        pix = np.stack([u.ravel(), v.ravel()], 1)
        und = model.undistort_pixels(pix) if model.has_distortion else pix
        # Ray angle of each output pixel (for vignetting).
        self.theta = np.arctan(np.hypot((und[:, 0] - model.cx) / model.fx, (und[:, 1] - model.cy) / model.fy)).reshape(model.height, model.width)
        self.radius = (np.hypot(u - model.cx, v - model.cy) / np.hypot(model.width / 2, model.height / 2)).astype(np.float32)
        if self.identity:
            return
        dx, dy = padded.cx - model.cx, padded.cy - model.cy

        def maps(und):
            return ((und[:, 0] + dx).reshape(model.height, model.width).astype(np.float32),
                    (und[:, 1] + dy).reshape(model.height, model.width).astype(np.float32))

        self.mapx, self.mapy = maps(und)
        self.channel_maps = None
        if lateral_ca_px:
            s = lateral_ca_px / np.hypot(model.width / 2, model.height / 2)
            self.channel_maps = []
            for scale in (1 - s, 1.0, 1 + s):  # B, G, R
                p = c + (pix - c) / scale  # the output pixel whose green sample lands here
                self.channel_maps.append(maps(model.undistort_pixels(p) if model.has_distortion else p))
        # Local compression: render pixels per output pixel (sqrt of the map's Jacobian determinant).
        gx_u, gx_v = np.gradient(self.mapx, axis=1), np.gradient(self.mapx, axis=0)
        gy_u, gy_v = np.gradient(self.mapy, axis=1), np.gradient(self.mapy, axis=0)
        comp = np.sqrt(np.abs(gx_u * gy_v - gx_v * gy_u))
        sigma = 0.5 * np.sqrt(np.clip(comp ** 2 - 1, 0, None))
        self.levels = [0.0] + [s for s in (0.6, 1.2, 2.4, 4.8) if s < sigma.max() * 1.5]
        self.level_sigma = np.clip(sigma, 0, self.levels[-1]).astype(np.float32)

    def _remap(self, img, mx, my):
        # Lanczos: bilinear resampling softens edges enough to move detected tag corners (0.40 vs
        # 0.32 px mean error with a 70 degree lens; 0.23 px for an unresampled pinhole image).
        return cv2.remap(img, mx, my, cv2.INTER_LANCZOS4, borderMode=cv2.BORDER_REPLICATE)

    def _sample(self, img, mx, my):
        if len(self.levels) == 1:
            return self._remap(img, mx, my)
        out, prev, prev_s = None, self._remap(img, mx, my), 0.0
        sig = self.level_sigma if img.ndim == 2 else self.level_sigma[..., None]
        out = prev.copy()
        for s in self.levels[1:]:
            cur = self._remap(cv2.GaussianBlur(img, (0, 0), s), mx, my)
            w = np.clip((sig - prev_s) / (s - prev_s), 0, 1)
            out += (cur - prev) * w
            prev, prev_s = cur, s
        return out

    def apply(self, img):
        if self.identity:
            return img
        if img.ndim == 3 and self.channel_maps:
            return np.stack([self._sample(np.ascontiguousarray(img[..., k]), *self.channel_maps[k]) for k in range(3)], -1)
        return self._sample(img, self.mapx, self.mapy)


# Camera RGB from linear sRGB (rows: camera R, G, B): nominal crosstalk of a Bayer filter. Rows sum
# to 1 so a neutral stays neutral before the channels' sensitivities. The ISP inverts it.
CAM_FROM_SRGB = np.array([[0.80, 0.17, 0.03], [0.10, 0.80, 0.10], [0.03, 0.17, 0.80]])
# OpenCV names Bayer codes after the second row's pattern: an RGGB sensor is COLOR_BayerBG.
_BAYER_CODES = {"RGGB": cv2.COLOR_BayerBG2BGR_EA, "BGGR": cv2.COLOR_BayerRG2BGR_EA,
                "GRBG": cv2.COLOR_BayerGB2BGR_EA, "GBRG": cv2.COLOR_BayerGR2BGR_EA}


def bayer_index(cfa: str, height: int, width: int) -> np.ndarray:
    """BGR channel index (0 B, 1 G, 2 R) of each photosite."""
    k = {"B": 0, "G": 1, "R": 2}
    tile = np.array([[k[cfa[0]], k[cfa[1]]], [k[cfa[2]], k[cfa[3]]]])
    return np.tile(tile, ((height + 1) // 2, (width + 1) // 2))[:height, :width]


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
        from .optics import camera_for

        cfg = sim.cfg
        cc = camera_for(cfg["robot"]["cameras"], cam_index)  # a mixed pair's cam1 has its own sensor
        cond = cfg["conditions"]
        self.seed = cfg["seed"]
        self.name = f"cam{cam_index}"
        self.model = sim.rig.model(cam_index)
        mc = (manifest.get("cameras") or [manifest["camera"]] * 2)[cam_index]
        padded = CameraModel(mc["width"], mc["height"], mc["fx"], mc["fy"], mc["cx"], mc["cy"])
        self.color = cc.get("color", "gray") == "color"
        w = np.asarray(cc.get("mono_rgb", [0.36, 0.42, 0.22]), np.float32)  # R, G, B (camera_presets.yaml)
        self.mono_bgr = w[::-1] / w.sum()
        lens = cc.get("lens") or {}
        self.dist = DistortionMap(self.model, padded, float(lens.get("lateral_ca_px", 0.0)) if self.color else 0.0)
        p = float(lens.get("vignetting_power", 0.0))
        self.vignette = (np.cos(self.dist.theta) ** p).astype(np.float32) if p else None
        blur = lens.get("blur_px", [0.0, 0.0])
        self.blur = (float(blur), float(blur)) if np.isscalar(blur) else (float(blur[0]), float(blur[1]))
        sh = (manifest.get("shutters") or [manifest["shutter"]] * 2)[cam_index]
        self.exposure = sh["exposure_s"]
        self.readout = sh["readout_s"]
        self.gain = self.exposure / REFERENCE_EXPOSURE_S
        nz = cc["noise"]
        self.full_well = float(nz["full_well_e"])
        self.read_noise = float(nz["read_noise_e"])
        self.gamma = float(nz.get("gamma", 2.2))
        self.bits = cc.get("bit_depth")
        if self.color:
            self.cfa = str(cc.get("cfa", "RGGB")).upper()
            if self.cfa not in _BAYER_CODES:
                raise ValueError(f"unknown Bayer pattern {self.cfa!r}; have {sorted(_BAYER_CODES)}")
            qe = np.asarray(cc.get("qe", [1.0, 1.0, 1.0]), dtype=np.float32)  # R, G, B
            P = np.eye(3)[::-1]  # RGB <-> BGR
            self.cam_from_srgb = (P @ CAM_FROM_SRGB @ P).astype(np.float32)  # in BGR order
            self.qe_bgr = qe[::-1].copy()
            # White balance relative to green, then the inverse crosstalk (the ISP's color matrix).
            self.wb = (qe[1] / self.qe_bgr).astype(np.float32)
            self.ccm = np.linalg.inv(self.cam_from_srgb).astype(np.float32)
            self.cfa_index = bayer_index(self.cfa, self.model.height, self.model.width)
        else:
            self.qe = float(cc.get("qe", 1.0)) if np.isscalar(cc.get("qe", 1.0)) else 1.0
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
        from .camfaults import dust_events, dust_mask

        self.dust = [(e["t_s"], dust_mask(self.model.width, self.model.height, e)) for e in dust_events(sim) if e["cam"] == self.name]

    def _lens_blur(self, img):
        c, e = self.blur
        if c <= 0 and e <= 0:
            return img
        a = cv2.GaussianBlur(img, (0, 0), c) if c > 0 else img
        if abs(e - c) < 1e-6:
            return a
        b = cv2.GaussianBlur(img, (0, 0), e) if e > 0 else img
        w = np.clip(self.dist.radius, 0, 1) ** 2
        return a + (b - a) * (w if img.ndim == 2 else w[..., None])

    def _adc(self, e):
        """Electrons -> [0, 1] signal, quantized at the ADC depth if the sensor has one."""
        x = np.clip(e / self.full_well, 0, 1)
        if self.bits:
            levels = float(2 ** int(self.bits) - 1)
            x = np.round(x * levels) / levels
        return x

    def process(self, linear, k, t):
        """linear: float32 (H_pad, W_pad[, 3]) linear light at the reference exposure -> uint8
        (H, W) for a mono sensor, (H, W, 3) BGR for a color one."""
        img = linear.astype(np.float32)
        if self.color and img.ndim == 2:
            img = np.repeat(img[..., None], 3, axis=2)
        if not self.color and img.ndim == 3:
            img = img @ self.mono_bgr  # the bare sensor's response, not photopic luminance
        img = self.dist.apply(img)
        if self.vignette is not None:
            img = img * (self.vignette if img.ndim == 2 else self.vignette[..., None])
        img = self._lens_blur(img)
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
        landed = [m for t_on, m in self.dust if t >= t_on]
        if landed:
            m = np.clip(sum(landed), 0, 0.95)
            scatter = cv2.GaussianBlur(img, (0, 0), 15) * 0.25  # light the speck scatters over itself
            if img.ndim == 3:
                m = m[..., None]
            img = img * (1 - m) + scatter * m
        rng = frame_rng(self.seed, self.name, k)
        if not self.color:
            e = np.clip(img * self.qe, 0, None) * self.full_well
            e = e + rng.normal(0, 1, e.shape).astype(np.float32) * np.sqrt(e) + rng.normal(0, self.read_noise, e.shape).astype(np.float32)
            x = self._adc(e) ** (1.0 / self.gamma)
            return np.round(x * 255).astype(np.uint8)
        # Color: camera RGB, Bayer sampling, noise per photosite, ADC, demosaic, white balance, CCM.
        cam = np.clip(img @ self.cam_from_srgb.T, 0, None) * self.qe_bgr
        mosaic = np.take_along_axis(cam, self.cfa_index[..., None], axis=2)[..., 0]
        e = mosaic * self.full_well
        e = e + rng.normal(0, 1, e.shape).astype(np.float32) * np.sqrt(e) + rng.normal(0, self.read_noise, e.shape).astype(np.float32)
        raw = np.round(self._adc(e) * 65535).astype(np.uint16)
        rgb = cv2.demosaicing(raw, _BAYER_CODES[self.cfa]).astype(np.float32) / 65535.0
        rgb = np.clip((rgb * self.wb) @ self.ccm.T, 0, 1) ** (1.0 / self.gamma)
        return np.round(rgb * 255).astype(np.uint8)
