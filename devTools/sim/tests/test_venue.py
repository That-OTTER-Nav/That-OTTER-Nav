import numpy as np
import pytest

from frcsim import venue

L, W = 16.54, 8.07


def _build(kind, seed=1, density=0.6, cad=True):
    lights = [{"kind": "area", "position": [x, y, 11.0], "aim": [x, y, 0.0]} for x in (4, 8, 12) for y in (2, 6)]
    return venue.build(kind, L, W, density, lights, np.random.default_rng(seed), cad)


@pytest.mark.parametrize("kind", venue.KINDS)
def test_venue_stays_off_the_field(kind):
    v = _build(kind)
    x0, y0, x1, y1 = v["carpet"]
    assert x0 < 0 and y0 < 0 and x1 > L and y1 > W
    for o in v["objects"]:
        T = np.array(o["T"]).reshape(4, 4)
        c, h = T[:3, 3], np.array(o["size"]) / 2
        if o["name"] == "venue_floor" or c[2] - h[2] > 4.0:  # the floor below, ceilings/fixtures above
            continue
        # A footprint (yaw-agnostic bound) entirely clear of the field rectangle.
        r = np.hypot(h[0], h[1]) if abs(T[0, 1]) > 1e-6 else None
        hx, hy = (r, r) if r else (h[0], h[1])
        inside = c[0] + hx > 0.05 and c[0] - hx < L - 0.05 and c[1] + hy > 0.05 and c[1] - hy < W - 0.05
        assert not inside, (kind, o["name"], c, o["size"])


@pytest.mark.parametrize("kind", venue.KINDS)
def test_venue_is_deterministic_and_populated(kind):
    a, b = _build(kind, seed=7), _build(kind, seed=7)
    assert a == b
    assert a["people"] > 20  # drivers, staff and referees at least
    assert _build(kind, seed=8)["objects"] != a["objects"]
    assert _build(kind, density=0.0)["people"] < a["people"]


def test_people_face_the_field():
    v = _build("gym")
    for o in v["objects"]:
        if not o["name"].endswith("_torso") or not o["name"].startswith(("bls", "bln")):
            continue
        T = np.array(o["T"]).reshape(4, 4)
        fwd = T[:2, 0]
        to_field = np.array([L / 2, W / 2]) - T[:2, 3]
        assert fwd @ to_field > 0, o["name"]


def test_unknown_kind():
    with pytest.raises(ValueError):
        _build("stadium")
