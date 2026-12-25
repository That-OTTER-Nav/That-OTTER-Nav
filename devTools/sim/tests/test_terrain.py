import numpy as np
import pytest

from frcsim import disturbances as dist
from frcsim import scenario as sc
from frcsim import terrain
from frcsim.motion import TeleopTrace

L = 16.541


def _ride(speed, x0=2.0, y=2.5, year=2026, hits=(), T=4.0):
    def xy_yaw(t):
        return np.column_stack([x0 + speed * t, np.full(len(t), y)]), np.zeros(len(t))

    return terrain.Ride(0.0, T, xy_yaw, lambda a, b: terrain.ground_height(year, L, a, b), hits)


def test_ground_matches_the_field_cad():
    h = lambda year, x, y: float(terrain.ground_height(year, L, np.array([x]), np.array([y]))[0])
    assert h(2026, 4.625, 2.5) == h(2026, L - 4.625, 5.5) == pytest.approx(0.165)
    assert h(2026, 4.625, 4.0) == h(2026, 3.9, 2.5) == h(2024, 4.625, 2.5) == 0  # hub, carpet, flat field
    assert h(2023, 3.86, 0.8) == pytest.approx(0.022)


@pytest.mark.parametrize("year,x,y", [(2022, 8.2, 4.1), (2023, 4.7, 3.9), (2024, 5.6, 5.4), (2024, 0.8, 5.5), (2025, 8.77, 7.26),
                                      (2026, 4.6, 4.0), (2026, 4.6, 1.4), (2026, 1.07, 4.18), (2026, 15.47, 4.75)])
def test_paths_through_structure_are_refused(year, x, y):
    line = lambda dx: np.column_stack([np.full(100, x + dx), np.linspace(y - 0.2, y + 0.2, 100)])
    assert terrain.solid_clearance(year, L, 8.07, line(0)) < 0.05
    assert terrain.solid_clearance(year, L, 8.07, np.array([[2.4, 0.9]])) > terrain.SOLID_CLEAR_M


def test_distance_to_a_polygon():
    sq = np.array(terrain._box(0, 1, 0, 1), float)
    np.testing.assert_allclose(terrain._distance(sq, np.array([[0.5, 0.5], [2, 0.5], [2, 2]])), [0, 1, np.sqrt(2)])


def test_a_slow_robot_follows_the_bump():
    r = _ride(0.5, x0=3.5)
    t = np.arange(0, 4, 0.001)
    st = r.eval(t)
    assert np.degrees(st.deul[:, 1].min()) == pytest.approx(-15, abs=2.5)  # nose up on the way up
    assert np.degrees(st.deul[:, 1].max()) == pytest.approx(15, abs=2.5)
    assert 0.08 < st.dpos[:, 2].max() < 0.165 and abs(st.deul[:, 0]).max() < 1e-6
    assert abs(st.dpos[-1, 2]) < 1e-3 and r.problem is None


def test_a_fast_robot_is_jolted_harder_and_lands_again():
    t = np.arange(0, 4, 0.0005)
    slow, fast = (np.abs(_ride(v, x0=x).eval(t).dacc[:, 2]).max() for v, x in ((0.5, 3.5), (3.0, 2.0)))
    st = _ride(3.0).eval(t)
    assert fast > 2 * slow and fast < 16 * dist.G
    assert st.dpos[:, 2].max() < 0.25 and np.abs(st.dpos[(t > 1.6) & (t < 2.8), 2]).max() < 2e-3


def test_the_side_of_a_bump_is_a_wall():
    def xy_yaw(t):
        return np.column_stack([np.full(len(t), 4.625), 0.8 + 0.5 * t]), np.zeros(len(t))

    assert terrain.Ride(0, 4, xy_yaw, lambda a, b: terrain.ground_height(2026, L, a, b)).problem


def test_a_hit_lifts_the_side_it_comes_from_and_leaves_no_tilt():
    hit = dist.Impact(t=1.0, dv_mps=2.0, direction_deg=90, return_s=1.2, hop_mps=0.6)  # pushed left
    st = _ride(0.5, year=2024, hits=[hit]).eval(np.arange(0, 4, 0.001))
    assert np.degrees(st.deul[:, 0].min()) < -0.5 and st.deul[:, 0].max() < np.radians(0.3)
    assert np.abs(np.c_[st.dpos[-1:], st.deul[-1:]]).max() < 1e-4


@pytest.mark.parametrize("return_s", [0.0, 1.2])
def test_impact_derivatives_and_return(return_s):
    d = dist.Impact(t=1.0, dv_mps=2.0, peak_g=15, return_s=return_s, kick_dps=[0, 0, 60])
    t = np.arange(0.9, 15, 1e-4)
    st = d.eval(t)
    np.testing.assert_allclose(np.gradient(st.dpos[:, 0], t)[5:-5], st.dvel[5:-5, 0], atol=0.02)
    assert np.sum(st.dacc[:, 0]) * 1e-4 == pytest.approx(st.dvel[-1, 0], abs=1e-3)
    end = st.dpos[-1, 0], st.deul[-1, 2]
    assert np.allclose(end, 0, atol=1e-3) if return_s else min(end) > 0.2


def test_an_eased_trace_starts_and_stops_smoothly_on_the_same_path():
    t = np.arange(0, 6.01, 0.02)
    tr = TeleopTrace(np.column_stack([t, 2 * t, np.sin(t), 0.2 * t]), smooth_s=0.1, start_time_s=1.0, ease_s=1.0)
    u = np.arange(0.5, tr.end_time + 0.5, 1e-3)
    s = tr.eval(u)
    assert tr.end_time == pytest.approx(8.0, abs=0.02)
    assert np.abs(np.diff(s.vxy, axis=0)).max() < 0.02  # no jump
    np.testing.assert_allclose(np.gradient(s.xy[:, 0], u)[2:-2], s.vxy[2:-2, 0], atol=5e-3)
    np.testing.assert_allclose(np.gradient(s.vxy[:, 0], u)[2:-2], s.axy[2:-2, 0], atol=0.05)
    inside = (s.xy[:, 0] > 0.5) & (s.xy[:, 0] < 11)
    np.testing.assert_allclose(s.xy[inside, 1], np.sin(s.xy[inside, 0] / 2), atol=0.01)


def test_flat_scenarios_have_no_ride():
    sim = sc.build(sc.load({"motion": {}, "robot": {"motion": {"segments": [{"waypoints": [[2, 2], [4, 2]]}]}}}))
    assert sim.ground is None and not any(isinstance(d, terrain.Ride) for d in sim.trajectory.disturbances)
