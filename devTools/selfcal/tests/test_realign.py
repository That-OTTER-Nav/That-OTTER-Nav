import cv2
import numpy as np

from selfcal import lens, realign, solve

SIZE = (640, 400)
L = np.array([[400.0, 0, 322, 198, -0.02, 0.003, 0, 0, 0, 0], [395.0, 0, 316, 203, -0.015, 0.002, 0, 0, 0, 0]])


class Pictures:
    """Two cameras looking at a textured wall 2 m away, from places given as (R, t)."""

    def __init__(self, P):
        rng = np.random.default_rng(0)
        tex = cv2.GaussianBlur(rng.uniform(0, 255, (1600, 2400)).astype(np.float32), (0, 0), 3)
        tex = 128 + (tex - tex.mean()) * 40 / tex.std()
        u, v = np.meshgrid(np.arange(SIZE[0]), np.arange(SIZE[1]))
        uv = np.stack([u.ravel(), v.ravel()], 1).astype(float)
        self.img = {}
        for f in range(len(P.R)):
            for c in (0, 1):
                R, t = (a[0] for a in realign._camera_pose(P, np.array([c]), np.array([f])))
                d = lens.unproject(L[c], uv) @ R.T
                X = t + d * ((2 - t[2]) / d[:, 2])[:, None]
                m = (X[:, :2] * 400 + [1200, 800]).astype(np.float32).reshape(SIZE[1], SIZE[0], 2)
                self.img[c, f] = np.clip(cv2.remap(tex, m[..., 0], m[..., 1], cv2.INTER_CUBIC) + rng.normal(0, 2, m.shape[:2]), 0, 255).astype(np.uint8)

    def image(self, cam, stamp):
        return self.img[cam, int(stamp)]


def test_realigning_undoes_drift():
    rng = np.random.default_rng(1)
    n = 6
    R = solve.exp(np.column_stack([np.zeros(n), np.linspace(-0.1, 0.15, n), np.linspace(0, 0.3, n)]))
    t = np.column_stack([np.linspace(-0.2, 0.2, n), np.zeros(n), np.linspace(0, 0.5, n)])  # nearing the wall by a quarter
    X = np.column_stack([rng.uniform(-0.7, 0.7, 150), rng.uniform(-0.4, 0.4, 150), np.full(150, 2.0)])
    cam, frame, lm = (a.ravel() for a in np.meshgrid([0, 1], np.arange(n), np.arange(150), indexing="ij"))
    P = solve.Problem(size=(SIZE, SIZE), lenses=L, ext=(np.eye(3), np.array([-0.1, 0, 0])), R=R, t=t, X=X, cam=cam, frame=frame,
                      lm=lm, uv=np.zeros((len(cam), 2)))
    true = solve._visual(P, X[lm], cam, frame)[0]
    inside = (true > 15).all(1) & (true < np.array(SIZE) - 16).all(1)
    for k in ("cam", "frame", "lm"):
        setattr(P, k, getattr(P, k)[inside])
    true = true[inside]
    # Drift: more, the further from the middle keyframe; the middle one defines the point
    P.uv = true + 0.3 * np.abs(P.frame - 3)[:, None] * np.array([1.0, -0.6]) * (P.cam == 0)[:, None]
    uv, ok = realign._match(Pictures(P), np.arange(n), P, np.ones(len(P.cam), bool))
    before, after = (np.linalg.norm(q - true, axis=1) for q in (P.uv, uv))
    # The reference sighting is the middle of those the point has, so a point that enters late keeps
    # its reference's own offset: judge those seen throughout
    whole = np.bincount(P.lm[P.cam == 0], minlength=150)[P.lm] == n
    whole &= (P.cam == 0) & (P.frame != 3)
    m = ok & whole
    assert ok[whole].mean() > 0.9
    assert np.median(before[whole]) > 0.3
    assert np.median(after[m]) < 0.05 and np.percentile(after[m], 95) < 0.12
