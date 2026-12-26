import numpy as np

from frcsim import disturbances


def test_hand_tilt_is_smooth_and_starts_and_ends_level():
    h = disturbances.HandTilt(20, 0.2, 1.0, 13.0, np.random.default_rng(3))
    t = np.linspace(1.0, 13.0, 3001)
    s, e = h.eval(t), 1e-4
    a, b = h.eval(t - e), h.eval(t + e)
    inner = slice(5, -5)
    np.testing.assert_allclose(((b.deul - a.deul) / (2 * e))[inner], s.deul_d1[inner], atol=1e-5)
    np.testing.assert_allclose(((b.deul_d1 - a.deul_d1) / (2 * e))[inner], s.deul_d2[inner], atol=1e-3)
    np.testing.assert_allclose(((b.dpos - a.dpos) / (2 * e))[inner], s.dvel[inner], atol=1e-5)
    for x in (s.deul, s.dpos, s.deul_d1):
        assert np.abs(x[[0, -1]]).max() < 1e-3
    top = np.degrees(np.abs(s.deul[:, :2])).max(0)
    assert (top > 10).all() and (top < 20.1).all()
    assert 0 <= s.dpos[:, 2].min() + 1e-6 and s.dpos[:, 2].max() < 0.201
    assert not s.deul[:, 2].any() and not s.dpos[:, :2].any()
