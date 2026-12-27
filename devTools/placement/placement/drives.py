"""The drives: the library's, with other cameras on the robot.

Chosen before anything was scored, by what they are and not by how VIO does on them: every season,
autonomous and teleop, tank and swerve, slow and fast, and all three kinds of venue.
"""

from __future__ import annotations

from pathlib import Path

import yaml

LIBRARY = Path("D:/frc-sim-library/v3")
OUT = Path("D:/frc-sim-library/placement")
DRIVES = [
    "auto_2023_chargedup_tank/v06",  # gym, up to 3.2 m/s
    "teleop_trace_2024/v05",  # arena, a real match replayed
    "auto_2026_welded_tower/v02",  # hall, 3.1 m/s
    "teleop_2025_welded_reef/v02",  # gym, 1.2 m/s, around the reef
    "auto_2022_rapidreact_tank/v02",  # hall, dim
    "auto_trace_2024/v09",  # hall, a real autonomous replayed
]
FPS = 30.0
FRAMES = 240


def scenario(drive, render, frames=FRAMES):
    """The library's scenario with RENDER's two cameras instead of its own."""
    c = yaml.safe_load((LIBRARY / drive / "sim" / "scenario.yaml").read_text(encoding="utf-8"))
    s, (a, b) = render.setup, render.y_m
    c["robot"]["cameras"] = {
        "mount": {"xyz_m": [0.30, (a + b) / 2, s.height_m], "tilt_up_deg": s.tilt_up_deg, "yaw_deg": 0.0, "roll_deg": 0.0},
        "baseline_m": a - b,
        "sensor": "ov9281",
        "lens": s.lens,
        "fps": FPS,
        "exposure_ms": c["robot"]["cameras"]["exposure_ms"],
    }
    # Faults that hit a random camera or time would make the setups differ in more than one thing
    c["disturbances"].update(lens_obstruction=None, dust=[], random_dust=None, dropouts=[], random_dropouts=None)
    c["render"].update(backend="isaac", max_frames=frames)
    c["name"] = drive.replace("/", "_")
    return c
