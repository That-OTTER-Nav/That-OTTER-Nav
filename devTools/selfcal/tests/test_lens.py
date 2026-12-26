import cv2
import numpy as np

from selfcal import lens

P = np.array([680.0, 0.002, 634.0, 405.0, -0.02, 0.004, -0.002, 0.0003, 4e-4, -3e-4])
SIZE = (1280, 800)


def rays():
    rng = np.random.default_rng(1)
    v = rng.normal(0, 0.6, (200, 3)) + [0, 0, 1.2]
    return v[v[:, 2] > 0.3]


def test_jacobians():
    X = rays()
    _, Jx, Jp = lens.project(P, X, True)
    for i in range(3):
        d = np.zeros(3)
        d[i] = 1e-6
        np.testing.assert_allclose((lens.project(P, X + d) - lens.project(P, X - d)) / 2e-6, Jx[:, :, i], rtol=1e-5, atol=1e-3)
    for i in range(lens.N):
        d = np.zeros(lens.N)
        d[i] = 1e-6 * max(1, abs(P[i]))
        num = (lens.project(P + d, X) - lens.project(P - d, X)) / (2 * d[i])
        np.testing.assert_allclose(num, Jp[:, :, i], rtol=1e-4, atol=1e-3)


def test_unproject_inverts_project():
    uv = lens.grid(SIZE)
    np.testing.assert_allclose(lens.project(P, lens.unproject(P, uv)), uv, atol=1e-6)


def test_opencv_round_trip():
    # Without tangential terms: OpenCV applies those before the lens bends the ray, this model after,
    # and in a wide image's corners the two can't match (0.5 px for P's)
    p = np.concatenate([P[:8], [0, 0]])
    K, d, err = lens.to_opencv(p, SIZE)
    assert err < 0.05
    q, err = lens.from_opencv(K, d, SIZE)
    assert err < 0.05
    assert lens.compare(q, p, SIZE)[0].max() < 0.1


def test_a_turned_camera_is_no_lens_error():
    # The same lens on a slightly turned camera isn't exactly a shifted principal point
    q = P.copy()
    q[lens.CX] += 5
    e, _ = lens.compare(q, P, SIZE)
    assert 0.02 < e.max() < 5
    assert lens.compare(P, P, SIZE)[0].max() < 1e-6
