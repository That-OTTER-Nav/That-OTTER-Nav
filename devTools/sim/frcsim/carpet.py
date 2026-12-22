"""Field carpet albedo, matched to FIRST's field photos.

Measured on FIRST's 2024 field photo album (top-down carpet shots with 2 in white tape for scale and
a white reference, e.g. P1090363). Linear light, relative to the white tape taken as albedo 0.8.
Camera JPEGs add a contrast curve: the AprilTag in the same album reads black/white 0.016-0.033
where matte print is ~0.05, a power of about 1.1-1.3 on linear light, so the measurements are
divided by 1.2 (contrast) and raised to 1/1.2 (mean):

    mean albedo          0.06-0.10 (0.047 as measured)       -> MEAN_ALBEDO 0.08
    contrast (std/mean) of the luminance averaged over square blocks of side d:
        d   1 mm  2 mm  4 mm  8 mm  16 mm  32 mm
            0.41  0.28  0.18  0.12  0.09   0.06    (as measured: 0.50 0.34 0.22 0.15 0.11 0.085)
    color                neutral gray within white balance  -> gray

Larger scales (seams, wear) aren't measurable in the photos (lighting gradients dominate); the
texture keeps 4% at 128 mm and 2% at 512 mm. The texture is log-normal: log-albedo is a sum of
noise bands an octave apart, weights fitted to the table above (see test_carpet).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

MEAN_ALBEDO = 0.08
MM_PER_PX = 1.0
SIZE_PX = 4096  # one tile: 4.1 m of carpet, repeated
# Log-albedo noise bands: wavelength [mm] -> standard deviation.
BANDS = {2.5: 0.214, 5: 0.174, 10: 0.116, 20: 0.036, 40: 0.081, 80: 0.018, 160: 0.018,
         320: 0.021, 640: 0.021, 1280: 0.013, 2560: 0.013}
TARGET_CONTRAST = {1: 0.41, 2: 0.28, 4: 0.18, 8: 0.12, 16: 0.09, 32: 0.06, 128: 0.04, 512: 0.02}


def albedo(seed: int, n: int = SIZE_PX, mm_per_px: float = MM_PER_PX) -> np.ndarray:
    """Tileable n x n linear albedo (float32)."""
    rng = np.random.default_rng(seed)
    fy = np.fft.fftfreq(n)[:, None] * n
    fx = np.fft.rfftfreq(n)[None, :] * n
    r = np.maximum(np.hypot(fy, fx), 1e-9)
    filt = np.zeros_like(r)
    for lam, sd in BANDS.items():
        g = np.exp(-0.5 * (np.log(r / (n * mm_per_px / lam)) / 0.35) ** 2)
        # irfft2 of white noise times g has variance mean(g^2) over the full spectrum
        filt += sd * g / np.sqrt(_mean_sq_full(g, n))
    white = np.fft.rfft2(rng.standard_normal((n, n), dtype=np.float32))
    log_alb = np.fft.irfft2(white * filt, s=(n, n)).astype(np.float32)
    a = np.exp(log_alb)
    return (MEAN_ALBEDO * a / a.mean()).astype(np.float32)


def _mean_sq_full(g_half: np.ndarray, n: int) -> float:
    """mean(g^2) over the full n x n spectrum, from the rfft half (columns 1..n/2-1 count twice)."""
    w = np.full(g_half.shape[1], 2.0)
    w[0] = 1.0
    if n % 2 == 0:
        w[-1] = 1.0
    return float((g_half ** 2 * w).sum() / (n * n))


def contrast_by_scale(alb: np.ndarray, mm_per_px: float = MM_PER_PX, scales=TARGET_CONTRAST) -> dict:
    out = {}
    for mm in scales:
        k = max(1, int(round(mm / mm_per_px)))
        h, w = (alb.shape[0] // k) * k, (alb.shape[1] // k) * k
        b = alb[:h, :w].reshape(h // k, k, w // k, k).mean(axis=(1, 3))
        out[mm] = float(b.std() / b.mean())
    return out


def write(path, seed: int) -> dict:
    """Write the carpet as an 8-bit sRGB-encoded gray PNG; returns {path, tile_m}."""
    import cv2

    a = albedo(seed)
    enc = np.where(a <= 0.0031308, 12.92 * a, 1.055 * np.power(a, 1 / 2.4) - 0.055)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), np.clip(enc * 255 + 0.5, 0, 255).astype(np.uint8))
    return {"path": str(path), "tile_m": SIZE_PX * MM_PER_PX / 1000.0}
