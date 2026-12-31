import numpy as np
import pytest
from pvbench import skid


def test_turning_is_taken_out_of_the_modules():
    w = np.array([0.05, -0.02])
    v = np.array([[0.04, 0.01], [0.02, -0.03]])
    r = skid.MODULES
    moves = v[:, None] + w[:, None, None] * np.stack([-r[:, 1], r[:, 0]], 1)
    np.testing.assert_allclose(skid.translation(moves, w), np.repeat(v[:, None], 4, 1), atol=1e-12)


def test_spinning_modules_are_left_out():
    moves = np.tile([0.04, 0.0], (3, 4, 1))  # 2 m/s
    moves[1, 0] *= 2
    moves[2, :3] *= 1.8
    m, bad = skid.orbit(moves)
    np.testing.assert_allclose(m, np.tile([0.04, 0.0], (3, 1)))
    assert bad.tolist() == [False, True, True]


def test_noise_near_standstill_is_no_skid():
    moves = np.zeros((1, 4, 2))
    moves[0, 0, 0] = 0.2 * skid.DT  # one module at 0.2 m/s, the others still
    assert not skid.orbit(moves)[1].any()


def test_estimator_follows_the_given_motion_and_a_doubted_skid_is_corrected_sooner():
    pytest.importorskip("wpimath.estimator")
    t = np.arange(0, 2, skid.DT)
    yaw = 0.8 * t
    moves = np.tile([0.03, 0.01], (len(t) - 1, 1))
    start = (1.0, 2.0, 0.0)
    got = skid.estimate(t, moves[:, None], yaw, start, [])
    want = np.array(start[:2]) + skid._path(yaw, moves)
    np.testing.assert_allclose(got[:, :2], want, atol=2e-3)
    np.testing.assert_allclose(got[:, 2], yaw, atol=1e-6)

    slipped = moves.copy()
    slipped[50] += [0.5, 0]
    vision = [(t[52], t[53], (*want[52], yaw[52]), np.array([0.5, 0.5, 1.0]))]
    doubt = np.zeros(len(moves), bool)
    doubt[50] = True
    off = [np.linalg.norm(skid.estimate(t, slipped[:, None], yaw, start, vision, d)[-1, :2] - want[-1]) for d in (None, doubt)]
    assert off[1] < off[0] < 0.5


def test_no_estimate_accelerates_harder_than_friction_allows():
    yaw = np.full(101, 0.3)
    moves = np.zeros((100, 4, 2))
    moves[20:, :, 0] = 3 * skid.DT  # all wheels jump to 3 m/s at once
    m, slipping = skid.friction(moves, yaw)
    speed = m[:, 0] / skid.DT
    assert np.diff(speed).max() <= skid.FRICTION * skid.G * skid.DT + 1e-9
    assert slipping[20:30].all() and not slipping[60:].any()
    np.testing.assert_allclose(m[60:, 0], 3 * skid.DT, atol=1e-12)


def test_friction_known_values():
    """The same numbers as SwerveSlipCompensatorTest.matchesTheBench in photon-lib."""
    yaw = np.array([0, 0.02, 0.04, 0.06])
    moves = np.zeros((3, 4, 2))
    moves[:, :, 0] = np.array([[0.002, 0.002, 0.002, 0.002], [0.006, 0.006, 0.02, 0.006], [0.01, 0.05, 0.05, 0.012]])
    m, slipping = skid.friction(moves, yaw)
    want = [[2.0e-3, 0], [6.314374133e-3, -3.793954e-6], [1.0626414812e-2, -1.4553188e-5]]
    np.testing.assert_allclose(m, want, atol=1e-10)
    assert slipping.tolist() == [False, True, True]
