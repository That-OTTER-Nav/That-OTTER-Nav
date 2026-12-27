"""The camera setups compared, and the renders they need.

Every setup differs from CONTROL in one thing. The drives, scenes, lights and other robots are the same
for all of them, so a difference between two setups comes from the cameras alone.

The left camera is the reference, and setups that differ only in the distance between the cameras
share its images: one more render then gives right cameras for two of them.
"""

from __future__ import annotations

from dataclasses import dataclass, replace


@dataclass(frozen=True)
class Setup:
    baseline_m: float = 0.20
    height_m: float = 0.50
    tilt_up_deg: float = 10.0
    lens: str = "standard_70"

    @property
    def fov_deg(self):
        return int(self.lens.split("_")[1])


CONTROL = Setup()
SWEEPS = {
    "baseline_m": [0.06, 0.10, 0.30, 0.40],
    "height_m": [0.25, 0.90],
    "tilt_up_deg": [-10.0, 30.0],
    "lens": ["narrow_50", "wide_100", "fisheye_120"],
}
SETUPS = {"control": CONTROL, **{f"{k.split('_')[0]}_{v:g}" if k != "lens" else f"fov_{v.split('_')[1]}": replace(CONTROL, **{k: v})
                                 for k, vs in SWEEPS.items() for v in vs}}
FORWARD_M = 0.30  # the cameras ahead of the robot's center


@dataclass(frozen=True)
class Render:
    """Two cameras side by side, at Y_M (left is positive) on SETUP's mount."""

    setup: Setup
    y_m: tuple[float, float]


def left_y(s: Setup):
    """The left camera stays where the control's is, whatever the distance to the right one."""
    return CONTROL.baseline_m / 2


def plan():
    """({render name: Render}, {setup name: ((render, camera) left, (render, camera) right)})"""
    y0 = left_y(CONTROL)
    renders, pairs = {}, {}
    for name, s in SETUPS.items():
        if s.baseline_m == CONTROL.baseline_m:
            renders[name] = Render(s, (y0, y0 - s.baseline_m))
            pairs[name] = ((name, 0), (name, 1))
    others = [n for n, s in SETUPS.items() if s.baseline_m != CONTROL.baseline_m]
    for k in range(0, len(others), 2):
        two = others[k : k + 2]
        r = "rights_" + "_".join(n.split("_")[1] for n in two)
        renders[r] = Render(CONTROL, tuple(y0 - SETUPS[n].baseline_m for n in two))
        for i, n in enumerate(two):
            pairs[n] = (("control", 0), (r, i))
    return renders, pairs
