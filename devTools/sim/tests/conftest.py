import copy

import pytest


def close_range_scenario(**over):
    """A short swerve run in front of the 2024 blue speaker tags (7, 8), close enough to decode."""
    cfg = {
        "name": "test_close",
        "seed": 7,
        "field": {"year": 2024},
        "timing": {"start_s": 1.0, "lead_s": 0.2, "hold_s": 0.2},
        "robot": {
            "drivetrain": "swerve",
            "motion": {
                "max_speed": 1.0,
                "max_accel": 3.0,
                "max_lateral_accel": 3.0,
                "segments": [{"waypoints": [[3.2, 4.6], [2.6, 5.4], [2.4, 6.0]]}],
                "heading": {"fixed_deg": 180},
            },
            "imu": {"preset": "ideal"},
            "cameras": {"mount": {"xyz_m": [0.3, 0.0, 0.5], "tilt_up_deg": 15}, "fps": 30, "exposure_ms": 1.0},
        },
        "disturbances": {"vibration": {"scale": 0.0}},
        "render": {"backend": "opencv"},
    }
    return _merge(cfg, over)


def _merge(a, b):
    out = copy.deepcopy(a)
    for k, v in b.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


@pytest.fixture
def close_cfg():
    return close_range_scenario
