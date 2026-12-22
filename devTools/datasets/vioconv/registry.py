"""Benchmark dataset sources (plan item 4.1): where each comes from, what it has, its license.

Sizes are the download sizes the host lists. Vicon Room 2 (V2_*) is also on ETH's Research
Collection; add it here once its bundle link is checked. `fields` says what each dataset can feed:
stereo (two cameras, hardware-synced), shutter, imu, gt (ground truth), fiducials.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(frozen=True)
class Source:
    name: str
    url: str
    size_bytes: int
    license: str
    sequences: tuple
    stereo: bool = True
    shutter: str = "global"
    imu: bool = True
    gt: str = ""
    camera: dict = field(default_factory=dict)
    notes: str = ""


_EUROC_LICENSE = "In Copyright - Non-Commercial Use Permitted (ETH Research Collection)"
# EuRoC's cameras: Aptina MT9V034, 752x480 mono global shutter, linear output (no gamma curve).
_EUROC_CAM = {"sensor": "MT9V034", "color": "gray", "gamma": 1.0, "bit_depth": 8, "resolution": [752, 480]}

SOURCES = {
    "euroc_vicon_room1": Source(
        "euroc_vicon_room1",
        "https://www.research-collection.ethz.ch/bitstreams/02ecda9a-298f-498b-970c-b7c44334d880/download",
        int(5762.35 * 1024 * 1024), _EUROC_LICENSE, ("V1_01_easy", "V1_02_medium", "V1_03_difficult"),
        gt="Vicon (state_groundtruth_estimate0)", camera=_EUROC_CAM),
    "euroc_machine_hall": Source(
        "euroc_machine_hall",
        "https://www.research-collection.ethz.ch/bitstreams/7b2419c1-62b5-4714-b7f8-485e5fe3e5fe/download",
        int(12096.15 * 1024 * 1024), _EUROC_LICENSE,
        ("MH_01_easy", "MH_02_easy", "MH_03_medium", "MH_04_difficult", "MH_05_difficult"),
        gt="Leica position + estimated orientation (state_groundtruth_estimate0)", camera=_EUROC_CAM),
}


def sequence_source(seq: str) -> Source:
    for s in SOURCES.values():
        if seq in s.sequences:
            return s
    raise KeyError(f"unknown sequence {seq!r}")
