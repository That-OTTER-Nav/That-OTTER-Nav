"""XFeat as one ONNX of fixed size, without the parts that vio-core does itself.

    python export.py <accelerated_features> xfeat.onnx [picture]

in   image  [1,1,480,640]  gray, zero mean and unit deviation
     cells  [1,64,60,80]   the same pixels, sorted by their place in a cell of 8 x 8
out  feats [1,64,60,80], keypoints [1,65,60,80] (logits), heatmap [1,1,60,80]

With a picture it also checks the ONNX against the original.
"""

import sys

import numpy as np
import torch
import torch.nn.functional as F


class Whole(torch.nn.Module):
    def __init__(self, net):
        super().__init__()
        self.net = net

    def forward(self, image, cells):
        n = self.net
        x1 = n.block1(image)
        x2 = n.block2(x1 + n.skip1(image))
        x3 = n.block3(x2)
        x4 = n.block4(x3)
        x5 = n.block5(x4)
        x4 = F.interpolate(x4, (60, 80), mode="bilinear")
        x5 = F.interpolate(x5, (60, 80), mode="bilinear")
        feats = n.block_fusion(x3 + x4 + x5)
        return feats, n.keypoint_head(cells), n.heatmap_head(feats)


def main(repo, out, picture=None):
    sys.path.insert(0, repo)
    from modules.model import XFeatModel

    net = XFeatModel().eval()
    net.load_state_dict(torch.load(f"{repo}/weights/xfeat.pt", map_location="cpu", weights_only=True))
    if picture:
        import cv2

        gray = cv2.resize(cv2.imread(picture, 0), (640, 480)).astype(np.float32)
    else:
        gray = np.random.default_rng(0).uniform(0, 255, (480, 640)).astype(np.float32)
    x = torch.tensor(gray)[None, None]
    image = (x - x.mean()) / torch.sqrt(x.var(unbiased=False) + 1e-5)
    inputs = (image, F.pixel_unshuffle(image, 8))
    names = ["feats", "keypoints", "heatmap"]
    torch.onnx.export(
        Whole(net).eval(),
        inputs,
        out,
        input_names=["image", "cells"],
        output_names=names,
        opset_version=13,
        dynamo=False,
    )
    import onnxruntime

    session = onnxruntime.InferenceSession(out)
    got = session.run(names, {"image": inputs[0].numpy(), "cells": inputs[1].numpy()})
    with torch.no_grad():
        want = net(x)
    for name, a, b in zip(names, want, got):
        print(f"{name}: differs from the original by at most {np.abs(a.numpy() - b).max():.2g}")


if __name__ == "__main__":
    main(*sys.argv[1:])
