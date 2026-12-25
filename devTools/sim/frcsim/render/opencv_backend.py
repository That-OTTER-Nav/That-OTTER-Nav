"""CPU tag renderer: draws each AprilTag's texture into the image with its exact homography over a
flat gray background. No floor, props, lighting or occlusion. It exists for tests, CI and quick
datasets, and as the tag-insertion renderer for augmenting real datasets."""

from __future__ import annotations

import cv2
import numpy as np

from .. import geometry as geo
from ..fields import tag_image
from ..postprocess import srgb_to_linear

SUPERSAMPLE = 3


def _K(cam, s=1):
    # Pixel centers: hi-res u_hi = s * u + (s - 1) / 2.
    return np.array([[cam["fx"] * s, 0, cam["cx"] * s + (s - 1) / 2], [0, cam["fy"] * s, cam["cy"] * s + (s - 1) / 2], [0, 0, 1]])


class TagTextureCache:
    def __init__(self):
        self._c = {}

    def get(self, family, tag_id):
        key = (family, tag_id)
        if key not in self._c:
            self._c[key] = srgb_to_linear(tag_image(family, tag_id, 16).astype(np.float32) / 255.0)
        return self._c[key]


def draw_tags_layer(width, height, cam, T_world_cam, tags, textures: TagTextureCache, albedo=0.8,
                    s=SUPERSAMPLE, shade=None):
    """Render tags alone: returns (color, alpha) float32 images at (height, width), antialiased.
    `shade(tag) -> float` scales a tag's brightness (to match local lighting in real images)."""
    K = _K(cam, s)
    T_cw = geo.inv_T(T_world_cam)
    items = []
    for tag in tags:
        T_wt = np.asarray(tag["T"]).reshape(4, 4)
        half = tag["full_size"] / 2
        # Texture corners: top-left, top-right, bottom-right, bottom-left as seen from the front.
        local = np.array([[0, -half, half], [0, half, half], [0, half, -half], [0, -half, -half]])
        pc = geo.transform_points(T_cw @ T_wt, local)
        if np.any(pc[:, 2] < 0.05):
            continue
        normal_c = (T_cw @ T_wt)[:3, 0]
        if np.dot(normal_c, pc.mean(axis=0)) >= 0:  # back face
            continue
        uv = (pc @ K.T)[:, :2] / pc[:, 2:3]
        items.append((pc.mean(axis=0)[2], tag, uv))
    color = np.zeros((height * s, width * s), np.float32)
    alpha = np.zeros_like(color)
    for _, tag, uv in sorted(items, key=lambda x: -x[0]):
        tex = textures.get(tag["family"], tag["id"]) * albedo
        if shade is not None:
            tex = tex * shade(tag)
        th, tw = tex.shape[:2]
        src = np.array([[0, 0], [tw, 0], [tw, th], [0, th]], np.float32) - 0.5
        H = cv2.getPerspectiveTransform(src, uv.astype(np.float32))
        x0, y0 = np.floor(uv.min(0)).astype(int) - 2
        x1, y1 = np.ceil(uv.max(0)).astype(int) + 2
        x0, y0 = max(x0, 0), max(y0, 0)
        x1, y1 = min(x1, width * s), min(y1, height * s)
        if x1 <= x0 or y1 <= y0:
            continue
        Ht = np.array([[1, 0, -x0], [0, 1, -y0], [0, 0, 1]]) @ H
        size = (x1 - x0, y1 - y0)
        warped = cv2.warpPerspective(tex, Ht, size, flags=cv2.INTER_NEAREST)
        mask = cv2.warpPerspective(np.ones_like(tex), Ht, size, flags=cv2.INTER_NEAREST)
        c, a = color[y0:y1, x0:x1], alpha[y0:y1, x0:x1]
        color[y0:y1, x0:x1] = c * (1 - mask) + warped * mask
        alpha[y0:y1, x0:x1] = np.maximum(a, mask)
    down = (width, height)
    return cv2.resize(color, down, interpolation=cv2.INTER_AREA), cv2.resize(alpha, down, interpolation=cv2.INTER_AREA)


def draw_tags(base, cam, T_world_cam, tags, textures: TagTextureCache, albedo=0.8, s=SUPERSAMPLE, shade=None):
    """Composite tags over `base` (float32 linear, grayscale, the camera's resolution)."""
    h, w = base.shape[:2]
    color, alpha = draw_tags_layer(w, h, cam, T_world_cam, tags, textures, albedo, s, shade)
    # color is premultiplied by coverage after the area downsample.
    return base * (1 - alpha) + color


def render(manifest, start=0, stop=None):
    """Yield (frame_index, [linear_cam0, linear_cam1]) at the padded camera resolution."""
    cam_list = manifest.get("cameras") or [manifest["camera"]] * 2  # each camera its own model
    textures = TagTextureCache()
    bgs = [np.full((c["height"], c["width"]), 0.12, np.float32) for c in cam_list]
    frames = manifest["frames"][start:stop]
    for fr in frames:
        mid = min(fr["sub"], key=lambda s: abs(s["dt"]))
        out = []
        for c in (0, 1):
            T = np.asarray(mid["cams"][c]).reshape(4, 4)
            out.append(draw_tags(bgs[c].copy(), cam_list[c], T, manifest["tags"], textures))
        yield fr["index"], out
