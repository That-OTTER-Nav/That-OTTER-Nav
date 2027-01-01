"""Every FRC IMU on a dataset's own motion (frcsim/imudevices.py)."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from frcsim import disturbances as dist
from frcsim import imudevices, pipeline

G = 9.80665


@pytest.fixture(scope="module")
def dataset(tmp_path_factory):
    out = tmp_path_factory.mktemp("imudev") / "d"
    pipeline.generate("scenarios/teleop_2025_welded_reef.yaml", out, seed=3, backend="none", log=lambda *_: None,
                      overrides={"disturbances": {"impacts": [{"t": 4.0, "dv_mps": 1.0, "peak_g": 10.0}],
                                                  "random_impacts": None}})
    return out


def dead_reckon(raw, st, dt, n):
    a = np.array(raw)
    R, v, x = Rotation.from_matrix(st.R[0]), st.v[0].copy(), st.p[0].copy()
    for k in range(n):
        w, f = a[k:k + 2, 1:4].mean(0), a[k:k + 2, 4:7].mean(0)
        acc = (R * Rotation.from_rotvec(w * dt / 2)).apply(f) - [0, 0, G]
        x, v, R = x + v * dt + acc * dt * dt / 2, v + acc * dt, R * Rotation.from_rotvec(w * dt)
    return x, v


def test_ideal_device_reproduces_the_motion_through_an_impact(dataset):
    sim = imudevices.rebuild(dataset)
    raw, _, p, _ = imudevices.simulate(sim, "ideal", seed=1)
    t = np.array([r[0] for r in raw]) * 1e-9
    st = sim.trajectory.body(t)
    n = int(5 * p.model["rate_hz"])
    x, v = dead_reckon(raw, st, 1 / p.model["rate_hz"], n)
    assert np.linalg.norm(x - st.p[n]) < 0.15
    assert np.linalg.norm(v - st.v[n]) < 0.1


def test_an_impact_saturates_a_2g_part_but_not_a_16g_part(dataset):
    sim = imudevices.rebuild(dataset)
    peak = {}
    for d in ("navx-mxp", "systemcore"):
        raw, *_ = imudevices.simulate(sim, d, seed=1)
        a = np.array(raw)
        near = np.abs(a[:, 0] * 1e-9 - 4.0) < 0.05
        peak[d] = np.abs(a[near, 4:6]).max() / G
    assert peak["navx-mxp"] <= 2.01
    assert peak["systemcore"] > 5


def test_seed_and_heading_only_device(dataset):
    sim = imudevices.rebuild(dataset)
    a, b, c = (imudevices.simulate(sim, "pigeon2", s)[0] for s in (1, 1, 2))
    assert a == b and a != c
    raw, heading, *_ = imudevices.simulate(sim, "adxrs450", 1)
    assert raw is None and len(heading) > 100


def test_a_speed_jump_is_felt_in_full():
    class Planar:
        def eval(self, t):
            on = (np.atleast_1d(t) >= 1.0).astype(float)
            return type("S", (), {"vxy": np.stack([1.2 * on, 0 * on], 1), "axy": np.zeros((len(on), 2))})

    j = imudevices.SpeedJumps(Planar(), 0.0, 2.0)
    t = np.arange(0.5, 1.5, 1e-4)
    assert j.eval(t).dacc[:, 0].sum() * 1e-4 == pytest.approx(1.2, rel=1e-3)


def test_vibration_is_bounded_only_where_it_leaves_its_design(monkeypatch):
    monkeypatch.setattr(imudevices, "VIBRATION_LEVEL", {})  # as rendered
    rng = np.random.default_rng(0)
    speed = lambda t: np.where(np.asarray(t) < 1.0, 0.0, 3.0)  # starts instantly
    still = lambda t: np.zeros(len(t))
    v = dist.Vibration("swerve", 1.0, 0.0, 4.0, speed, still, rng)
    b = imudevices.BoundedVibration(v, "swerve", 1.0, speed, still)
    t = np.arange(0.0, 4.0, 1 / 2000)
    steady = t > 1.5
    assert np.abs(b.eval(t).dacc).max() <= 5 * max(b.rms.values()) + 1e-9
    np.testing.assert_allclose(b.eval(t).dacc[steady], v.eval(t).dacc[steady])


def test_the_accelerometer_shakes_as_hard_at_any_speed():
    def shaking(speed, preset):
        t = np.arange(0.0, 20.0, 1 / 1000)
        v, still = (lambda t: np.full(len(t), speed)), (lambda t: np.zeros(len(t)))
        inner = dist.Vibration(preset, 1.0, 0.0, 20.0, v, still, np.random.default_rng(1))
        st = imudevices.BoundedVibration(inner, preset, 1.0, v, still).eval(t)
        assert np.abs(np.cumsum(st.dacc[:, :2], 0) / 1000).max() < 0.25  # adds up to no speed
        return st.dacc[:, :2].std(), st.deul_d2.std(), inner.eval(t).deul_d2.std()

    slow, fast = shaking(1.0, "swerve"), shaking(4.0, "swerve")
    # As rendered it is four times as hard at 4 m/s. Near 22 Hz some of that is left, see _added
    assert fast[0] == pytest.approx(slow[0], rel=0.25)
    assert slow[0] == pytest.approx(0.55 * 4.0, rel=0.25)
    # What the images show too is left alone
    assert slow[1] == pytest.approx(slow[2], rel=0.01) and fast[1] == pytest.approx(fast[2], rel=0.01)
    assert shaking(0.0, "swerve")[0] < 1e-6
