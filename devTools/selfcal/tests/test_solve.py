from dataclasses import replace

import numpy as np
import pytest

from selfcal import lens, solve, synthetic

SIZES = ((1280, 800), (1280, 800))
TRUE = np.array([[683.0, 0.001, 634.0, 405.0, -0.01, 0.002, 0, 0, 3e-4, -2e-4],
                 [690.0, -0.001, 645.0, 396.0, -0.012, 0.002, 0, 0, -2e-4, 1e-4]])


@pytest.fixture(scope="module")
def recording():
    return synthetic.recording(TRUE, SIZES, seed=3, seconds=12, tilt_deg=15, lift_m=0.2, noise=0.3, per_frame=80)


def test_normal_equations_match_numeric_gradient(recording):
    """The cost's slope along random directions, from the solver's gradient and by differences."""
    P = replace(recording, layout=(recording.tag_R, recording.tag_t))
    used = np.ones(len(P.cam), bool)
    rng = np.random.default_rng(0)
    n, m = len(P.R), len(P.tag_R)
    scale = np.concatenate([np.tile([1, 1e-3, 1, 1, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3], 2), np.full(6, 1e-3),
                            np.full(solve.NG - solve.EXT - 6, 1e-3), np.full(6 * n + 6 * m, 1e-3)])
    P = solve._apply(P, scale * rng.standard_normal(len(scale)), rng.normal(0, 1e-3, P.X.shape))
    P0 = P
    cost = lambda e, x, dX: solve._cost(solve._apply(P, e * x, e * dX), P0, used)
    # Each block alone, so one can't hide another
    starts = [0, 10, 20, solve.G_MOUNT, solve.G_BIAS, solve.G_SCALE, solve.G_TIME, solve.NG, solve.NG + 6 * n, len(scale)]
    grads = gradient(P, P0, used)
    for a, b in zip(starts[:-1], starts[1:]):
        x = np.zeros(len(scale))
        x[a:b] = scale[a:b] * rng.standard_normal(b - a)
        num = (cost(1e-3, x, 0 * P.X) - cost(-1e-3, x, 0 * P.X)) / 2e-3
        np.testing.assert_allclose(2 * grads @ x, num, rtol=2e-2, atol=1e-2 * abs(2 * np.abs(grads) @ np.abs(x)))


def gradient(P, P0, used):
    """Half the cost's gradient over the shared, pose and tag unknowns, from the Jacobians `_step` uses:
    with a huge damping the step is that gradient over the damped diagonal."""
    n, m = len(P.R), len(P.tag_R)
    out = {}
    keep_inv, keep_fac = np.linalg.inv, solve.cho_solve
    try:
        np.linalg.inv = lambda V: np.zeros_like(V)  # points held still
        solve.cho_solve = lambda F, b: out.setdefault("b", b)
        solve._step(P, P0, used, 0.0, np.ones(solve.NG, bool))
    finally:
        np.linalg.inv, solve.cho_solve = keep_inv, keep_fac
    assert len(out["b"]) == solve.NG + 6 * n + 6 * m
    return out["b"]


def spoil(P, seed=0):
    rng = np.random.default_rng(seed)
    L = P.lenses.copy()
    for c in (0, 1):
        L[c] += [15 * rng.choice([-1, 1]), 0, *rng.normal(0, 4, 2), 0.01, -0.002, 0, 0, 0, 0]
        L[c][[1, 8, 9]] = 0
    return replace(P, lenses=L, X=P.X + rng.normal(0, 0.03, P.X.shape), t=P.t + rng.normal(0, 0.01, P.t.shape),
                   ext=(P.ext[0] @ solve.exp(rng.normal(0, 0.01, 3)), P.ext[1] + rng.normal(0, 0.002, 3)))


def test_recovers_a_spoiled_lens(recording):
    start = spoil(recording)
    before = lens.compare(start.lenses[0], TRUE[0], SIZES[0])[0]
    r = solve.solve(start)
    for c in (0, 1):
        e = lens.summary(lens.compare(r.problem.lenses[c], TRUE[c], SIZES[c])[0])
        assert e["rms"] < 0.8, e
    assert np.sqrt(np.mean(before**2)) > 3
    assert abs(r.rms / np.sqrt(2) - 0.3) < 0.05


def test_with_the_lens_held_it_stays(recording):
    r = solve.solve(spoil(recording), fix_lens=True)
    np.testing.assert_array_equal(r.problem.lenses, spoil(recording).lenses)
    assert r.rms > 0.5  # 0.42 is the noise
