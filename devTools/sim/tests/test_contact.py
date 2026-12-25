"""Robot-to-robot contact: the blow, the defenders' paths, and what the robot feels."""

import numpy as np
import pytest

from frcsim import contact, terrain
from frcsim.disturbances import Impact
from frcsim.motion import ScriptedPath

X, SIZE = np.array([1.0, 0.0]), (0.84, 0.84, 0.8)


def _blow(offset=0.0, lap=0.0, face=X, v=(3.0, 0.0), va=3.0):
    return contact.blow(np.zeros(2), np.array(v), 0.0, 0.0, face, offset, va, SIZE, lap)


def test_head_on_stops_the_robot_without_turning_it():
    b = _blow()
    assert b["dv"] == pytest.approx([-3.6, 0.0]) and abs(b["spin"]) < 1e-9  # equal masses, restitution 0.2
    assert 3.0 + b["dv"][0] == pytest.approx(-(-3.0 + 3.6))  # and momentum is kept: they part alike
    assert b["v_after"][0] == pytest.approx(0.6)


def test_corner_blow_turns_the_robot_away_from_it_and_pushes_less():
    # Hit on its left side, near the front: the front goes right, so it turns clockwise.
    left = np.array([0.0, 1.0])
    front = _blow(offset=-0.35, lap=-0.2, face=left)
    rear = _blow(offset=0.35, lap=0.2, face=left)
    assert front["spin"] < -1.0 and rear["spin"] > 1.0
    assert np.linalg.norm(front["dv"]) < np.linalg.norm(_blow(face=left)["dv"])


def test_robots_that_part_do_not_collide():
    assert _blow(v=(-4.0, 0.0), va=2.0) is None


def test_head_on_lifts_the_far_wheels_only():
    h = Impact(t=0.5, dv_mps=3.0, direction_deg=180.0, tip_mps=1.2)  # hit in front, pushed back
    ride = terrain.Ride(0.0, 1.5, lambda t: (np.zeros((len(t), 2)), np.zeros(len(t))), lambda x, y: np.zeros_like(x), [h])
    t = np.arange(0, 1.4, 0.002)
    st = ride.eval(t)
    pitch = np.degrees(st.deul[:, 1])
    rear = st.dpos[:, 2] + terrain.WHEEL_XY[0] * np.sin(st.deul[:, 1])
    front = st.dpos[:, 2] - terrain.WHEEL_XY[0] * np.sin(st.deul[:, 1])
    assert 5 < pitch.max() < 12 and rear.max() == pytest.approx(1.2**2 / 2 / 9.81, abs=0.01) and np.abs(front).max() < 2e-3
    assert abs(pitch[-1]) < 0.1  # back on the floor


def test_knot_path_goes_through_its_knots():
    k = [[0, 0, 0, 0, 0, 0, 0, 0], [1, 1, 0.5, 0.3, 2, 0, -0.5, 0], [2, 0.8, 1, 0.3, 0, 0, 0, 0]]
    p = contact.KnotPath(k)
    s = p.eval([0, 1 - 1e-6, 1, 2, 9])
    np.testing.assert_allclose(s.xy, [[0, 0], [1, 0.5], [1, 0.5], [0.8, 1], [0.8, 1]], atol=1e-5)
    np.testing.assert_allclose(s.vxy[1:3, 0], [2, -0.5], atol=1e-4)
    t = np.linspace(0.05, 0.95, 50)
    np.testing.assert_allclose((p.eval(t + 1e-5).xy - p.eval(t - 1e-5).xy) / 2e-5, p.eval(t).vxy, atol=1e-6)


def test_separation_of_boxes():
    z = np.zeros(1)
    gap = lambda x, yaw=0.0: contact.separation(np.zeros((1, 2)), z, (1, 1), np.array([[x, 0.0]]), z + yaw, (1, 1))[0]
    assert gap(1.5) == pytest.approx(0.5) and gap(0.8) == pytest.approx(-0.2)
    assert gap(1.5, np.pi / 4) == pytest.approx(1.0 - np.sqrt(0.5))


def test_defenders_touch_the_robot_in_their_blows_and_nowhere_else():
    path = ScriptedPath([{"waypoints": [[2, 2], [6, 2.5], [8, 5], [5, 6], [2.5, 5]]}], "swerve", "tangent", 2.5, 5, 4, start_time_s=1.0)
    for seed in range(8):
        got = contact.plan(path.eval, 1.0, path.end_time, np.random.default_rng(seed), [SIZE] * 2, lambda xy: True)
        if got and len(got[2]) >= 2 and all(got[1]):
            break
    impacts, knots, log = got
    t = np.arange(1.0, path.end_time, 0.01)
    ps = path.eval(t)
    xy, yaw = ps.xy.copy(), ps.yaw.copy()
    for i in impacts:
        st = Impact(**i).eval(t)
        xy, yaw = xy + st.dpos[:, :2], yaw + st.deul[:, 2]
    gaps = []
    for k in knots:
        d = contact.KnotPath(k).eval(t)
        gaps.append(contact.separation(xy, yaw, contact.EGO_SIZE, d.xy, d.yaw, SIZE))
    gap = np.min(gaps, axis=0)
    assert gap.min() > -contact.SQUASH_M - 0.02
    for c in log:  # someone is there when it is hit
        assert abs(gap[np.abs(t - c["t"]).argmin()]) < 0.08
