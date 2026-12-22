"""Evaluate a dataset with a different IMU: a hard-linked copy whose imu0 is synthesized from the
ground truth through an frcsim device preset (frcsim.gtimu)."""

from __future__ import annotations

from pathlib import Path

from . import dataset  # noqa: F401  (puts devTools/sim on sys.path)


SIM_SOURCES = ("blender", "isaac-sim", "frcsim-opencv", "frcsim")
REAL_GT_CUTOFF_HZ = 20.0  # motion-capture ground truth is noisy; simulated ground truth is exact


def with_imu(src: Path, preset: str, cache: Path, seed: int = 0) -> Path:
    import json

    from frcsim.gtimu import with_preset

    meta = Path(src) / "photonvision.json"
    source = json.loads(meta.read_text(encoding="utf-8")).get("source") if meta.exists() else None
    cutoff = None if source in SIM_SOURCES else REAL_GT_CUTOFF_HZ

    src = Path(src)
    name = f"{src.parent.name}__{src.name}" if src.name.startswith("v") else src.name
    dst = Path(cache) / f"{name}__imu_{preset}_s{seed}"
    marker = dst / ".imu_done"
    if marker.exists():
        return dst
    with_preset(src, dst, preset, seed=seed, cutoff_hz=cutoff)
    marker.write_text(str(src), encoding="utf-8")
    return dst
