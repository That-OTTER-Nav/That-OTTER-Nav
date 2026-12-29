"""Tests for imu_models.py. Run: python -m pytest devTools/datasets"""

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from imu_models import (  # noqa: E402
    GRAVITY,
    MODEL_FIELDS,
    ImuSimulator,
    Rng,
    load_preset,
    load_presets,
    specific_force,
)

EXPECTED = {
    "systemcore",
    "pigeon2",
    "pigeon3",
    "pigeon1",
    "navx-mxp",
    "navx2-mxp",
    "navx3",
    "canandgyro",
    "adxrs450",
    "adis16448",
    "adis16470",
    "pinpoint",
    "ideal",
}
KINDS = {"measured", "datasheet", "vendor", "dataset", "derived", "assumed"}


def test_every_preset_loads_with_provenance():
    presets = load_presets()
    names = [p.name for p in presets]
    assert set(names) == EXPECTED
    assert len(names) == len(set(names))
    for p in presets:
        if p.name == "ideal":
            continue
        for f in MODEL_FIELDS:
            entry = p.provenance[f]
            assert entry["kind"] in KINDS, (p.name, f)
            assert isinstance(entry["verified"], bool), (p.name, f)
            assert entry["value"], (p.name, f)


def test_assumed_numbers_are_never_marked_verified():
    for p in load_presets():
        for f, entry in p.provenance.items():
            if entry.get("kind") == "assumed":
                assert entry["verified"] is False, (p.name, f)


def test_systemcore_matches_its_spec_sheet():
    p = load_preset("systemcore")
    assert p.model["rate_hz"] == 400
    o = p.outputs
    assert o.raw_gyro and o.raw_accel and o.fused_yaw and o.fused_quaternion
    assert o.timestamped
    assert math.radians(125) <= p.model["gyro_range"] <= math.radians(4000) + 1e-6
    assert 4 * GRAVITY - 1e-6 <= p.model["accel_range"] <= 32 * GRAVITY + 1e-6
    # ST LSM6DSV32X datasheet, Table 3
    assert abs(p.model["gyro_noise_density"] - math.radians(2.8e-3)) < 1e-7
    assert abs(p.model["accel_noise_density"] - 80e-6 * GRAVITY) < 1e-6
    assert abs(p.model["gyro_lsb"] - math.radians(70e-3)) < 1e-6


def test_rejects_a_preset_without_provenance(tmp_path):
    data = json.loads(Path(load_presets.__defaults__[0]).read_text(encoding="utf-8"))
    del data["presets"][0]["provenance"]["rate_hz"]
    bad = tmp_path / "presets.json"
    bad.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ValueError, match="provenance"):
        load_presets(bad)
    with pytest.raises(KeyError):
        load_preset("no-such-imu")


def test_rng_matches_cpp():
    # Same numbers as ImuSimulatorTest.MatchesThePythonTwin in vio-core
    assert Rng(0).next_u64() == 0xE220A8397B1DCDAF
    r = Rng(42)
    assert r.normal() == pytest.approx(0.4147197504315306, abs=1e-15)
    assert r.normal() == pytest.approx(0.6526812221519429, abs=1e-15)
    assert r.normal() == pytest.approx(-0.8918862136277563, abs=1e-15)


def test_simulator_matches_cpp():
    sim = ImuSimulator(load_preset("systemcore"), 11)
    gyro = [
        [0.1075096, -0.2040239, 0.0],
        [0.1038445, -0.2015805, 0.2993165],
        [0.1014011, -0.2028022, 0.598633],
    ]
    accel = [
        [0.540818, 0.210584, 9.806514],
        [0.536032, 0.224942, 9.830444],
        [0.540818, 0.19144, 9.820872],
    ]
    yaw = [-6.952671723681192e-06, 0.20014291765418246, 0.3997814401420432]
    for i in range(3):
        s = sim.sample(
            i * 2_500_000, [0.1, -0.2, 0.3 * i], [0.5, 0.1, GRAVITY], 0.2 * i
        )
        assert s.timestamp_ns == i * 2_500_000
        np.testing.assert_allclose(s.gyro, gyro[i], atol=1e-9)
        np.testing.assert_allclose(s.accel, accel[i], atol=1e-9)
        assert s.yaw == pytest.approx(yaw[i], abs=1e-12)


def test_ideal_device_reports_the_truth():
    sim = ImuSimulator(load_preset("ideal"), 1)
    s = sim.sample(5_000_000, [0.1, -0.2, 0.3], [0.5, 0.0, GRAVITY], 0.7)
    np.testing.assert_allclose(s.gyro, [0.1, -0.2, 0.3], atol=1e-12)
    np.testing.assert_allclose(s.accel, [0.5, 0.0, GRAVITY], atol=1e-12)
    assert s.yaw == pytest.approx(0.7)


def test_white_noise_matches_the_density():
    p = load_preset("systemcore")
    p.model.update(
        gyro_bias_random_walk=0, accel_bias_random_walk=0, gyro_lsb=0, accel_lsb=0
    )
    sim = ImuSimulator(p, 3)
    step = int(1e9 / p.model["rate_hz"])
    err = np.array(
        [
            sim.sample(i * step, [0, 0, 0], [0, 0, GRAVITY], 0.0).gyro - sim.gyro_bias
            for i in range(20000)
        ]
    )
    expected = p.model["gyro_noise_density"] * math.sqrt(p.model["rate_hz"])
    np.testing.assert_allclose(err.std(axis=0) / expected, 1.0, atol=0.04)


def test_heading_only_devices():
    s = ImuSimulator(load_preset("pinpoint"), 1).sample(
        0, [0, 0, 1], [0, 0, GRAVITY], 0.3
    )
    assert s.gyro is None and s.accel is None and s.yaw is not None
    s = ImuSimulator(load_preset("adxrs450"), 1).sample(0, [1, 1, 50], [0, 0, 0], 0.0)
    assert s.accel is None
    assert s.gyro[0] == 0 and s.gyro[1] == 0
    assert s.gyro[2] == pytest.approx(
        load_preset("adxrs450").model["gyro_range"], abs=3e-4
    )


def test_untimestamped_devices_are_stamped_on_arrival():
    p = load_preset("pigeon1")
    s = ImuSimulator(p, 1).sample(10**9, [0, 0, 0], [0, 0, 0], 0.0)
    assert s.timestamp_ns == 10**9 + int(p.model["latency_s"] * 1e9)


def test_specific_force_reads_up_when_still():
    assert specific_force(np.eye(3), [0, 0, 0])[2] == pytest.approx(GRAVITY)
