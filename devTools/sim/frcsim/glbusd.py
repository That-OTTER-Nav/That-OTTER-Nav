"""glTF binary (.glb) -> USD, for mesh models (Dozer, from Printables) beside the STEP robots.

Reads triangle primitives with their node transforms and each material's base color (glTF
colors are linear, as USD's). Textures are not read. The USD keeps glTF's units (meters) and up
axis (+y); robots.yaml says how to place it.
"""

from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np

_COMPONENTS = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
_WIDTH = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


def read_glb(path: Path) -> tuple[dict, bytes]:
    b = Path(path).read_bytes()
    magic, version, _ = struct.unpack("<4sII", b[:12])
    if magic != b"glTF" or version != 2:
        raise ValueError(f"{path}: not a glTF 2 binary")
    off, doc, blob = 12, None, b""
    while off < len(b):
        n, kind = struct.unpack("<I4s", b[off:off + 8])
        chunk = b[off + 8:off + 8 + n]
        if kind == b"JSON":
            doc = json.loads(chunk)
        elif kind == b"BIN\x00":
            blob = chunk
        off += 8 + n
    return doc, blob


def _accessor(doc, blob, i) -> np.ndarray:
    a = doc["accessors"][i]
    v = doc["bufferViews"][a["bufferView"]]
    dt = np.dtype(_COMPONENTS[a["componentType"]])
    w = _WIDTH[a["type"]]
    start = v.get("byteOffset", 0) + a.get("byteOffset", 0)
    stride = v.get("byteStride", 0) or dt.itemsize * w
    rows = np.frombuffer(blob, np.uint8, count=stride * (a["count"] - 1) + dt.itemsize * w, offset=start)
    out = np.lib.stride_tricks.as_strided(rows, shape=(a["count"], dt.itemsize * w), strides=(stride, 1)).copy()
    return out.view(dt).reshape(a["count"], w) if w > 1 else out.view(dt).reshape(-1)


def _node_matrix(n) -> np.ndarray:
    if "matrix" in n:
        return np.array(n["matrix"], float).reshape(4, 4).T  # column-major
    T = np.eye(4)
    x, y, z, w = n.get("rotation", [0, 0, 0, 1])
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T[:3, :3] = R * np.array(n.get("scale", [1, 1, 1]))
    T[:3, 3] = n.get("translation", [0, 0, 0])
    return T


def convert(glb: Path, usd: Path, log=print) -> Path:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

    doc, blob = read_glb(glb)
    stage = Usd.Stage.CreateNew(str(usd))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Model")
    stage.SetDefaultPrim(root.GetPrim())
    mats = []
    for i, m in enumerate(doc.get("materials", [])):
        pbr = m.get("pbrMetallicRoughness", {})
        mat = UsdShade.Material.Define(stage, f"/Model/Looks/Mat_{i}")
        sh = UsdShade.Shader.Define(stage, f"/Model/Looks/Mat_{i}/pbr")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*pbr.get("baseColorFactor", [0.8] * 4)[:3]))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(pbr.get("roughnessFactor", 0.5)))
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(pbr.get("metallicFactor", 0.0)))
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        mats.append(mat)
    count = 0

    def walk(ni, parent):
        nonlocal count
        n = doc["nodes"][ni]
        M = parent @ _node_matrix(n)
        if "mesh" in n:
            for pi, prim in enumerate(doc["meshes"][n["mesh"]]["primitives"]):
                if prim.get("mode", 4) != 4:
                    continue
                P = _accessor(doc, blob, prim["attributes"]["POSITION"]).astype(float)
                P = (M @ np.c_[P, np.ones(len(P))].T).T[:, :3]
                idx = _accessor(doc, blob, prim["indices"]).astype(int) if "indices" in prim else np.arange(len(P))
                me = UsdGeom.Mesh.Define(stage, f"/Model/node{ni}_p{pi}")
                me.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(P.astype(np.float32)))
                me.CreateFaceVertexCountsAttr(Vt.IntArray([3] * (len(idx) // 3)))
                me.CreateFaceVertexIndicesAttr(Vt.IntArray(idx.tolist()))
                me.CreateSubdivisionSchemeAttr("none")
                if "NORMAL" in prim["attributes"]:
                    N = _accessor(doc, blob, prim["attributes"]["NORMAL"]).astype(float) @ M[:3, :3].T
                    N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
                    me.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(N.astype(np.float32)))
                    me.SetNormalsInterpolation("vertex")
                if "material" in prim:
                    UsdShade.MaterialBindingAPI.Apply(me.GetPrim()).Bind(mats[prim["material"]])
                count += 1
        for c in n.get("children", []):
            walk(c, M)

    for ni in doc["scenes"][doc.get("scene", 0)]["nodes"]:
        walk(ni, np.eye(4))
    stage.GetRootLayer().Save()
    log(f"[frcsim] {glb.name} -> {usd}: {count} meshes, {len(mats)} materials")
    return usd
