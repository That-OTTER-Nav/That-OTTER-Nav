"""Gyro yaw error against tags: drift and scale are told apart, and hits are compared fairly."""

import numpy as np
import pytest

from vioconv import gyroyaw as Y
from vioconv.frclogs import G, Channel


def _match(drift, scale, noise=0.4, seed=0):
    rng = np.random.default_rng(seed)
    x = np.sort(rng.uniform(0, 150, 1500))
    yaw = 900 * np.sin(x / 40) + 2 * x  # a few turns each way
    return x, drift * x + scale * yaw + rng.normal(0, noise, len(x)), yaw


@pytest.mark.parametrize("drift, scale", [(0.02, 0.0), (0.0, 0.01), (-0.08, 0.002)])
def test_drift_and_scale_are_separated(drift, scale):
    f = Y.fit(*_match(drift, scale))
    assert f["drift_dps"] == pytest.approx(drift, abs=0.002)
    assert f["scale_pct"] == pytest.approx(100 * scale, abs=0.03)


def test_a_match_with_few_tags_gives_nothing():
    x, r, yaw = _match(0.02, 0)
    assert Y.fit(x[x < 30], r[x < 30], yaw[x < 30]) == {}


def test_a_yaw_jump_at_a_hit_stands_out_from_quiet_moments():
    x, r, _ = _match(0, 0)
    t = np.arange(0, 150, 0.02)
    a = np.zeros((len(t), 3))
    a[np.abs(t - 70) < 0.05, 0] = 3 * G
    h = Y.hits(Channel(t, a), x, r + 3.0 * (x > 70), 0, 150)
    assert h["hit_steps_deg"] == pytest.approx([3.0], abs=0.4)
    assert np.abs(h["quiet_steps_deg"]).max() < 0.5
    assert h["max_g"] == pytest.approx(3)
