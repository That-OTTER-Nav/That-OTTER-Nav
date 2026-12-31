"""XFeat's results for the images a replay asked for, to replay it where there is no NPU.

    python results.py xfeat.onnx <results>.missing <results> [threads]

The file's format: vio-core/src/main/native/cpp/frontend/XFeat.cpp, Recorded. What it computes is
XFeat::Decode's.
"""

import struct
import sys

import cv2
import numpy as np
import onnxruntime

ROWS, COLS, CELL = 480, 640, 8
MAX_POINTS = 1000


def normalize(d):
    return d / np.maximum(np.linalg.norm(d, axis=-1, keepdims=True), 1e-9)


def between(grid, x, y):
    """The grid's value at pixels, with cells' values in their middles."""
    gx = np.clip((x + 0.5) / CELL - 0.5, 0, grid.shape[1] - 1.001)
    gy = np.clip((y + 0.5) / CELL - 0.5, 0, grid.shape[0] - 1.001)
    u, v = gx.astype(int), gy.astype(int)
    a, b = (gx - u)[:, None], (gy - v)[:, None]
    top = (1 - a) * grid[v, u] + a * grid[v, u + 1]
    bottom = (1 - a) * grid[v + 1, u] + a * grid[v + 1, u + 1]
    return (1 - b) * top + b * bottom


def peak(before, at, after):
    bend = before - 2 * at + after
    down = np.where(bend < 0, bend, -1)
    return np.where(bend < 0, np.clip(0.5 * (before - after) / down, -0.5, 0.5), 0)


def decode(feats, keypoints, heatmap, rows, cols):
    r, c = (rows + CELL - 1) // CELL, (cols + CELL - 1) // CELL
    dense = normalize(feats[0].transpose(1, 2, 0)[:r, :c])
    p = np.exp(keypoints[0] - keypoints[0].max(0))
    p = (p / p.sum(0))[:64, :r, :c]
    score = p.reshape(CELL, CELL, r, c).transpose(2, 0, 3, 1).reshape(r * CELL, c * CELL)
    score = score.astype(np.float32)
    corner = (score > 0.05) & (score == cv2.dilate(score, np.ones((5, 5), np.uint8)))
    corner[0] = corner[rows - 1 :] = False
    corner[:, 0] = corner[:, cols - 1 :] = False
    y, x = np.nonzero(corner)
    trust = between(heatmap[0, 0, :r, :c, None], x, y)[:, 0]
    best = np.argsort(-score[y, x] * trust, kind="stable")[:MAX_POINTS]
    x, y = x[best], y[best]
    at = score[y, x]
    points = np.stack(
        [
            x + peak(score[y, x - 1], at, score[y, x + 1]),
            y + peak(score[y - 1, x], at, score[y + 1, x]),
        ],
        1,
    )
    return points.astype(np.float32), normalize(between(dense, x, y)), dense


def main(model, wanted, out, threads=4):
    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = int(threads)
    session = onnxruntime.InferenceSession(model, options)
    done = set()
    with open(wanted, "rb") as images, open(out, "ab") as results:
        while len(head := images.read(16)) == 16:
            key, rows, cols = struct.unpack("<Qii", head)
            gray = np.frombuffer(images.read(rows * cols), np.uint8).reshape(rows, cols)
            if key in done:
                continue
            done.add(key)
            x = np.pad(gray, ((0, ROWS - rows), (0, COLS - cols)), mode="edge").astype(np.float32)
            x = (x - gray.mean()) / np.sqrt(gray.var() + 1e-5)
            x = x.astype(np.float32)
            cells = x.reshape(60, CELL, 80, CELL).transpose(1, 3, 0, 2).reshape(1, 64, 60, 80)
            points, descriptors, dense = decode(
                *session.run(
                    ["feats", "keypoints", "heatmap"],
                    {"image": x[None, None], "cells": np.ascontiguousarray(cells)},
                ),
                rows,
                cols,
            )
            results.write(struct.pack("<Qiii", key, len(points), *dense.shape[:2]))
            results.write(points.tobytes())
            for d in (descriptors, dense):
                results.write(np.clip(np.rint(d * 127), -127, 127).astype(np.int8).tobytes())
    print(f"{len(done)} images")


if __name__ == "__main__":
    main(*sys.argv[1:])
