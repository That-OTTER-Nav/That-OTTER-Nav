# XFeat for the NPU

`vio-core` can use [XFeat](https://github.com/verlab/accelerated_features) (Apache-2.0), a small neural
network that finds and describes corners, to find features the tracker lost and to know remembered
places again. Both are off by default. See `vio/frontend/XFeat.h`.

## The model

`vio-core/models/xfeat.rnpu` holds XFeat's own weights in 16-bit numbers, for the NPU of an RK3588.
To make it again, with Python 3.12, `torch`, `onnx`, `onnxruntime` and `opencv-python`:

```
git clone https://github.com/verlab/accelerated_features
git clone https://github.com/ruisv/rcdl
python export.py accelerated_features xfeat.onnx
cd rcdl
PYTHONPATH=scripts python -m rnpu ../xfeat.onnx ../xfeat.rnpu --precision fp16 --plain-inputs --input-type f32
```

Use the commit of RCDL that `vio-core/third_party/rcdl/NOTICE` names. In 8-bit numbers the network is
a little faster, but only 70% of its corners stayed where they were.

## Replays without an NPU

Give `vioReplay` a results file instead of the model. The first run writes the images it needed to
`<file>.missing`; work out their results and run it again:

```
vioReplay <dataset> --xfeat results.bin --xfeat-recover
python results.py xfeat.onnx results.bin.missing results.bin
vioReplay <dataset> --xfeat results.bin --xfeat-recover
```

The images take up much space: about 0.3 MB each.
