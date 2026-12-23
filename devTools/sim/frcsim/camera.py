"""Pinhole cameras with radial-tangential distortion, and the stereo rig.

Pixel coordinates follow OpenCV: the center of the top-left pixel is (0, 0), so an ideal camera's
principal point is ((w - 1) / 2, (h - 1) / 2). Renderers place the optical axis at the image
center, so that is the principal point every renderer here produces.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

from . import geometry as geo


@dataclass
class CameraModel:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    # OpenCV order (k1, k2, p1, p2, k3[, k4, k5, k6]); EuRoC sensor.yaml takes the first four,
    # k3 and the rational k4..k6 go in distortion_k3 / distortion_rational.
    distortion: np.ndarray = field(default_factory=lambda: np.zeros(5))

    @classmethod
    def from_hfov(cls, width, height, hfov_deg, distortion=None):
        fx = (width / 2.0) / np.tan(np.radians(hfov_deg) / 2.0)
        d = np.zeros(5) if distortion is None else np.asarray(distortion, dtype=float)
        if d.size < 5:
            d = np.concatenate([d, np.zeros(5 - d.size)])
        return cls(int(width), int(height), fx, fx, (width - 1) / 2.0, (height - 1) / 2.0, d)

    @property
    def K(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    @property
    def has_distortion(self) -> bool:
        return bool(np.any(self.distortion != 0))

    def project(self, T_world_cam: np.ndarray, pts_world: np.ndarray):
        """Project world points; returns (uv (N, 2), depth (N,)). T is world-from-camera (optical)."""
        T_cw = geo.inv_T(T_world_cam)
        pc = geo.transform_points(T_cw, pts_world)
        rvec, _ = cv2.Rodrigues(np.eye(3))
        uv, _ = cv2.projectPoints(pc.reshape(-1, 1, 3), rvec, np.zeros(3), self.K, self.distortion)
        return uv.reshape(-1, 2), pc[:, 2]

    def padded_for_distortion(self, margin_px: int = 8) -> tuple["CameraModel", int]:
        """An undistorted camera, with the same focal length and a symmetric pixel margin, that
        covers every ray this camera sees. Renderers draw it; post-processing remaps to self."""
        if not self.has_distortion:
            return self, 0
        u = np.arange(self.width, dtype=np.float64)
        v = np.arange(self.height, dtype=np.float64)
        border = np.concatenate(
            [
                np.stack([u, np.zeros_like(u)], 1),
                np.stack([u, np.full_like(u, self.height - 1)], 1),
                np.stack([np.zeros_like(v), v], 1),
                np.stack([np.full_like(v, self.width - 1), v], 1),
            ]
        )
        und = self.undistort_pixels(border)
        excess = max(
            -und[:, 0].min(),
            und[:, 0].max() - (self.width - 1),
            -und[:, 1].min(),
            und[:, 1].max() - (self.height - 1),
            0.0,
        )
        m = int(np.ceil(excess)) + margin_px
        pad = CameraModel(self.width + 2 * m, self.height + 2 * m, self.fx, self.fy, self.cx + m, self.cy + m)
        return pad, m

    def undistort_pixels(self, uv: np.ndarray) -> np.ndarray:
        """Distorted pixels -> ideal (undistorted) pixels of the same K."""
        src = uv.reshape(-1, 1, 2).astype(np.float64)
        crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-9)
        if hasattr(cv2, "undistortPointsIter"):  # OpenCV 4.x name for the criteria overload
            pts = cv2.undistortPointsIter(src, self.K, self.distortion, None, self.K, crit)
        else:
            pts = cv2.undistortPoints(src, self.K, self.distortion, R=None, P=self.K, criteria=crit)
        return pts.reshape(-1, 2)

    def sensor_yaml(self, T_BS: np.ndarray, rate_hz: float, comment: str = "") -> str:
        d = self.distortion
        rows = ", ".join(f"{x:.12g}" for x in T_BS.reshape(-1))
        return (
            f"# {comment}\n"
            "sensor_type: camera\n"
            f"comment: {comment}\n"
            "T_BS:\n  cols: 4\n  rows: 4\n"
            f"  data: [{rows}]\n"
            f"rate_hz: {rate_hz:g}\n"
            f"resolution: [{self.width}, {self.height}]\n"
            "camera_model: pinhole\n"
            f"intrinsics: [{self.fx:.12g}, {self.fy:.12g}, {self.cx:.12g}, {self.cy:.12g}]\n"
            "distortion_model: radial-tangential\n"
            f"distortion_coefficients: [{d[0]:.12g}, {d[1]:.12g}, {d[2]:.12g}, {d[3]:.12g}]\n"
            f"distortion_k3: {d[4]:.12g}\n"
            + (f"distortion_rational: [{d[5]:.12g}, {d[6]:.12g}, {d[7]:.12g}]\n" if d.size > 5 and np.any(d[5:] != 0) else "")
        )


@dataclass
class StereoRig:
    """Two cameras on a rigid bar. cam0 (left, the reference) sits at +baseline/2 along the rig's
    y axis (robot left), cam1 at -baseline/2. They share the trigger; cam1 has its own model
    (resolution, intrinsics, distortion) in a heterogeneous pair, else cam0's."""

    cam: CameraModel
    baseline: float
    T_chassis_rig: np.ndarray  # chassis-from-rig body frame (x forward, y left, z up)
    cam1: CameraModel | None = None

    def model(self, index: int) -> CameraModel:
        return self.cam1 if index == 1 and self.cam1 is not None else self.cam

    def T_chassis_cam(self, index: int) -> np.ndarray:
        """Chassis-from-camera (OpenCV optical frame) for camera 0 or 1."""
        y = self.baseline / 2.0 if index == 0 else -self.baseline / 2.0
        T_rig_cam = geo.make_T(geo.R_BODY_CV, [0.0, y, 0.0])
        return self.T_chassis_rig @ T_rig_cam


def rig_mount(xyz, tilt_up_deg=0.0, yaw_deg=0.0, roll_deg=0.0) -> np.ndarray:
    """Chassis-from-rig transform. tilt_up_deg > 0 points the cameras above the horizon (a negative
    WPILib pitch)."""
    return geo.mount_transform(xyz, roll_deg, -tilt_up_deg, yaw_deg)
