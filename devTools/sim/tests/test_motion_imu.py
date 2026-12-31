import numpy as np
import pytest

from frcsim import disturbances as dist
from frcsim import geometry as geo
from frcsim import imu, scenario
from frcsim.motion import Heading, ScriptedPath, TeleopTrace
from frcsim.trajectory import GRAVITY_W, Trajectory

WAYPOINTS = [[2, 2], [5, 3], [8, 2], [11, 4], [12, 6]]


def _fd(f, t, h=1e-5):
    return (f(t + h) - f(t - h)) / (2 * h)


@pytest.mark.parametrize("drivetrain", ["swerve", "tank"])
def test_path_derivatives_are_consistent(drivetrain):
    heading = {"keyframes": [[0, 0], [3, 90], [6, -45]]} if drivetrain == "swerve" else "tangent"
    p = ScriptedPath([{"waypoints": WAYPOINTS}], drivetrain, heading, 2.5, 3.0, 3.0)
    t = np.linspace(0.05, p.end_time - 0.05, 300)
    s = p.eval(t)
    assert np.allclose(_fd(lambda x: p.eval(x).xy, t), s.vxy, atol=1e-4)
    assert np.allclose(_fd(lambda x: p.eval(x).yaw, t), s.dyaw, atol=1e-4)
    # Accelerations are piecewise: compare away from profile breakpoints (median error).
    assert np.median(np.abs(_fd(lambda x: p.eval(x).vxy, t, 1e-6) - s.axy)) < 1e-3
    assert np.median(np.abs(_fd(lambda x: p.eval(x).dyaw, t, 1e-6) - s.ddyaw)) < 1e-3


def test_path_respects_limits_and_stops():
    p = ScriptedPath([{"waypoints": WAYPOINTS}], "swerve", "tangent", 2.0, 3.0, 2.5)
    t = np.linspace(0, p.end_time, 4000)
    s = p.eval(t)
    speed = np.linalg.norm(s.vxy, axis=1)
    assert speed.max() <= 2.0 + 1e-4
    assert speed[0] == pytest.approx(0, abs=1e-9) and speed[-1] == pytest.approx(0, abs=1e-6)
    lat = np.abs(s.dyaw * speed)
    assert lat.max() < 2.5 * 1.05
    assert np.allclose(s.xy[0], WAYPOINTS[0]) and np.allclose(s.xy[-1], WAYPOINTS[-1], atol=1e-6)


def test_heading_is_continuous_across_a_loop():
    loop = [[2, 2], [6, 2], [6, 6], [2, 6], [2, 2.5], [5, 2.5], [5, 5]]
    p = ScriptedPath([{"waypoints": loop}], "tank", "tangent", 2.0, 3.0, 3.0)
    yaw = p.eval(np.linspace(0, p.end_time, 5000)).yaw
    assert np.max(np.abs(np.diff(yaw))) < 0.05
    assert yaw[-1] - yaw[0] > np.pi  # wound past +pi without wrapping


def test_tank_turns_the_rest_while_it_stands_between_segments():
    # The second segment starts 8 deg off the direction in which the first one ends.
    end = np.radians(188.0)
    parts = [{"waypoints": [[8, 4], [4, 4]]},
             {"waypoints": [[4, 4], [4 - 3 * np.cos(end), 4 - 3 * np.sin(end)]], "reverse": True}]
    p = ScriptedPath(parts, "tank", "tangent", 2.0, 3.0, 3.0, pause_s=0.3)
    t = np.arange(0, p.end_time, 1e-3)
    s = p.eval(t)
    assert abs(s.yaw[-1] - s.yaw[0]) == pytest.approx(np.radians(8), abs=1e-6)
    turned = np.concatenate([[0], np.cumsum(0.5 * (s.dyaw[1:] + s.dyaw[:-1]) * 1e-3)])
    assert np.allclose(s.yaw - s.yaw[0], turned, atol=1e-5)  # a gyro sees all of it
    turning = np.abs(s.dyaw) > 1e-6
    assert np.all((t[turning] > p.starts[1] - 0.3) & (t[turning] < p.starts[1]))
    assert np.allclose(s.vxy[turning], 0)
    with pytest.raises(ValueError, match="pause"):
        ScriptedPath(parts, "tank", "tangent", 2.0, 3.0, 3.0, pause_s=0.0)


def test_tank_rejects_non_tangent_heading():
    p = ScriptedPath([{"waypoints": WAYPOINTS}], "tank", {"fixed_deg": 0}, 2.0, 3.0, 3.0)
    with pytest.raises(ValueError):
        p.eval([1.0])


def test_teleop_trace_fits_samples():
    t = np.linspace(0, 6, 300)
    a = np.column_stack([t, 3 + np.sin(t), 4 + 0.5 * np.cos(2 * t), 0.3 * t])
    tr = TeleopTrace(a, smooth_s=0.0)
    s = tr.eval(t[10:-10])
    assert np.allclose(s.xy[:, 0], 3 + np.sin(t[10:-10]), atol=1e-3)
    assert np.allclose(s.vxy[:, 0], np.cos(t[10:-10]), atol=1e-2)


def test_impact_shape():
    imp = dist.Impact(t=1.0, dv_mps=0.5, direction_deg=90, peak_g=8.0, recover_s=0.25)
    t = np.linspace(0.9, 2.0, 20000)
    st = imp.eval(t)
    assert np.max(np.abs(st.dacc[:, 1])) == pytest.approx(8.0 * 9.80665, rel=0.1)
    assert np.allclose(st.dacc[:, 0], 0, atol=1e-9)
    assert np.allclose(_fd(lambda x: imp.eval(x).dpos, t[100:-100], 1e-7), st.dvel[100:-100], atol=1e-5)


def _strapdown(stream, st0, g=GRAVITY_W):
    """Integrate an ideal IMU (gyro + accel in S) from the true initial state."""
    R = st0.R[0].copy()
    v = st0.v[0].copy()
    p = st0.p[0].copy()
    t = stream.t_true
    for k in range(len(t) - 1):
        dt = t[k + 1] - t[k]
        w = 0.5 * (stream.gyro[k] + stream.gyro[k + 1])
        a0 = R @ stream.accel[k] + g
        th = w * dt
        ang = np.linalg.norm(th)
        K = geo.skew(th / ang) if ang > 0 else np.zeros((3, 3))
        dR = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
        R = R @ dR
        a1 = R @ stream.accel[k + 1] + g
        p = p + v * dt + (a0 / 3 + a1 / 6) * dt * dt
        v = v + 0.5 * (a0 + a1) * dt
    return p, v, R


def test_ideal_imu_integrates_back_to_ground_truth():
    """The synthesized IMU is consistent with the ground truth, lever arm and disturbances
    included: strapdown integration of an ideal IMU recovers the final pose."""
    cfg = scenario.load({
        "name": "imu_consistency",
        "seed": 3,
        "field": {"year": 2024},
        "timing": {"lead_s": 0.2, "hold_s": 0.2},
        "robot": {
            "drivetrain": "swerve",
            "motion": {"segments": [{"waypoints": WAYPOINTS[:3]}], "heading": {"keyframes": [[1, 0], [3, 120]]}},
            "imu": {"preset": "ideal", "offset_m": [0.2, -0.1, 0.3], "yaw_deg": 30, "overrides": {"rate_hz": 2000}},
        },
        "disturbances": {
            "vibration": {"scale": 0.0},
            "impacts": [{"t": 2.0, "dv_mps": 0.4, "direction_deg": 45, "peak_g": 4, "kick_dps": [5, -5, 40]}],
        },
    })
    sim = scenario.build(cfg)
    stream = imu.synthesize(sim.trajectory, sim.imu_params, sim.t0, sim.t1, sim.rng("imu"))
    st = sim.trajectory.body(stream.t_true)
    p, v, R = _strapdown(stream, st)
    assert np.linalg.norm(p - st.p[-1]) < 0.01
    assert np.linalg.norm(v - st.v[-1]) < 0.005
    assert np.degrees(np.arccos(np.clip((np.trace(R.T @ st.R[-1]) - 1) / 2, -1, 1))) < 0.05


def test_imu_at_rest_reads_gravity_up():
    cfg = scenario.load({"robot": {"motion": {"segments": [{"waypoints": [[2, 2], [4, 2]]}]}, "imu": {"preset": "ideal"}},
                         "disturbances": {"vibration": {"scale": 0}}})
    sim = scenario.build(cfg)
    s = imu.synthesize(sim.trajectory, sim.imu_params, sim.t0, sim.t0 + 0.3, sim.rng("imu"))
    assert np.allclose(s.accel, [0, 0, 9.80665], atol=1e-9)
    assert np.allclose(s.gyro, 0, atol=1e-12)


def test_noise_and_saturation():
    cfg = scenario.load({
        "robot": {"motion": {"segments": [{"waypoints": [[2, 2], [4, 2]]}]}, "imu": {"preset": "pigeon2"}},
        "disturbances": {"vibration": {"scale": 0}, "impacts": [{"t": 2.0, "dv_mps": 1.0, "peak_g": 15}]},
    })
    sim = scenario.build(cfg)
    s = imu.synthesize(sim.trajectory, {**sim.imu_params, "transport": {"drop_rate": 0}}, sim.t0, sim.t1, sim.rng("imu"))
    assert np.abs(s.accel).max() <= 2 * 9.80665 + 1e-9  # Pigeon 2 accel range clips the impact
    rest = s.t_true < 1.4
    assert 0.5 * 1.7e-4 * np.sqrt(100) < np.std(s.gyro[rest, 0]) < 2 * 1.7e-4 * np.sqrt(100) + 2e-3


def test_heading_only_device():
    cfg = scenario.load({"robot": {"motion": {"segments": [{"waypoints": [[2, 2], [4, 3]]}]}, "imu": {"preset": "adxrs450"}}})
    sim = scenario.build(cfg)
    s = imu.synthesize(sim.trajectory, sim.imu_params, sim.t0, sim.t1, sim.rng("imu"))
    assert s.gyro is None and s.heading is not None


def test_vibration_scales_with_speed():
    cfg = scenario.load({"seed": 5, "robot": {"motion": {"segments": [{"waypoints": [[2, 2], [8, 2]]}]}, "imu": {"preset": "ideal"}}})
    sim = scenario.build(cfg)
    s = imu.synthesize(sim.trajectory, sim.imu_params, sim.t0, sim.t1, sim.rng("imu"))
    speed = sim.trajectory.speed(s.t_true)
    az = s.accel[:, 2] - 9.80665
    pl = sim.trajectory.planar
    rest = (s.t_true < pl.start_time - 0.05) | (s.t_true > pl.end_time + 0.05)
    assert np.std(az[rest]) < 1e-6
    # Raw (unfiltered) vertical vibration: the log-fitted 4-22 Hz band (9.8 m/s^2 RMS at 3 m/s)
    # plus the tones and the 60-250 Hz band.
    assert 0.3 < np.std(az[speed > 1.5]) < 15.0


def test_heading_keyframes_take_the_shortest_turn():
    h = Heading.parse({"keyframes": [[0, 170], [1, -170], [2, 30]]}, "swerve")
    t = np.linspace(0, 2, 2001)
    yaw, dyaw, _ = h.eval(t, None, None, None)
    assert np.degrees(yaw[1000] - yaw[0]) == pytest.approx(20)  # 170 -> 190, not -170
    assert np.degrees(yaw[-1] - yaw[1000]) == pytest.approx(-160)  # 190 -> 30, the short way
    assert np.max(np.abs(np.diff(yaw))) < 0.01  # continuous internally


def test_exported_yaw_columns_are_wrapped(tmp_path):
    from conftest import close_range_scenario
    from frcsim import pipeline

    cfg = close_range_scenario(robot={"imu": {"preset": "pigeon2"},
                                      "motion": {"heading": {"keyframes": [[1.2, 170], [2.0, 200]]}}},
                               render={"backend": "none"})
    pipeline.generate(cfg, tmp_path / "ds", log=lambda *_: None)
    for f, col in (("imu0/heading.csv", 1), ("odometry0/data.csv", 3)):
        a = np.loadtxt(tmp_path / "ds/mav0" / f, delimiter=",", comments="#")
        assert np.all(a[:, col] >= -np.pi - 1e-8) and np.all(a[:, col] <= np.pi)  # 9-decimal CSV
        assert a[:, col].max() > 2.9 and a[:, col].min() < -2.9  # crossed +-180 and wrapped
