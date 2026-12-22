"""FRC log tools on synthetic WPILib data logs with known content."""

import gzip
import struct

import numpy as np
import pytest

pytest.importorskip("wpiutil")

from vioconv import frclogs, imuchar, motionstats  # noqa: E402
from vioconv.wpilog import WpiLog  # noqa: E402


class LogWriter:
    """Minimal WPILOG v1.0 writer (the format robotpy reads; robotpy exposes no file writer)."""

    def __init__(self):
        self.buf = bytearray(b"WPILOG" + struct.pack("<HI", 0x0100, 0))
        self.ids = {}

    def _rec(self, entry, ts_us, payload):
        self.buf += bytes([0x7F]) + struct.pack("<IIQ", entry, len(payload), ts_us) + payload

    def start(self, name, typ):
        eid = len(self.ids) + 1
        self.ids[name] = eid
        n, t = name.encode(), typ.encode()
        self._rec(0, 0, b"\x00" + struct.pack("<II", eid, len(n)) + n + struct.pack("<I", len(t)) + t + struct.pack("<I", 0))

    def double(self, name, t, v):
        self._rec(self.ids[name], int(t * 1e6), struct.pack("<d", v))

    def boolean(self, name, t, v):
        self._rec(self.ids[name], int(t * 1e6), bytes([1 if v else 0]))

    def doubles(self, name, t, vals):
        self._rec(self.ids[name], int(t * 1e6), struct.pack(f"<{len(vals)}d", *vals))

    def save(self, path, gz=False):
        data = bytes(self.buf)
        path.write_bytes(gzip.compress(data) if gz else data)
        return path


def akit_log(tmp_path, *, arw=1e-4, drift_dps=0.01, lsb_deg=0.0, still_s=120.0, drive_s=30.0, seed=1, gz=False):
    """AdvantageKit-style log: disabled and still for still_s (yaw = drift + angle random walk),
    then enabled teleop driving a circle for drive_s; 250 Hz odometry yaw in 50 Hz cycles."""
    rng = np.random.default_rng(seed)
    w = LogWriter()
    for n, typ in [("/DriverStation/Enabled", "boolean"), ("/DriverStation/Autonomous", "boolean"),
                   ("/Drive/Gyro/OdometryYawPositions", "struct:Rotation2d[]"),
                   ("/Drive/Gyro/OdometryYawTimestamps", "double[]"),
                   ("/RealOutputs/Odometry/Robot", "struct:Pose2d")]:
        w.start(n, typ)
    w.boolean("/DriverStation/Enabled", 0.0, False)
    w.boolean("/DriverStation/Autonomous", 0.0, False)
    dt = 0.004
    t = np.arange(0, still_s + drive_s, dt)
    rate = np.where(t < still_s, np.radians(drift_dps), 1.0)  # circle at 1 rad/s while driving
    yaw = np.cumsum(rate * dt) + np.cumsum(rng.normal(0, arw / np.sqrt(dt), len(t))) * dt
    if lsb_deg:
        q = np.radians(lsb_deg)
        yaw = np.round(yaw / q) * q
    enabled = False
    last = None
    for c in range(0, len(t), 5):  # 50 Hz loop cycles of five odometry samples
        tc = t[c + 4] if c + 4 < len(t) else t[-1]
        if not enabled and tc >= still_s:
            w.boolean("/DriverStation/Enabled", tc, True)
            enabled = True
        ys = yaw[c:c + 5]
        if last is None or not np.array_equal(ys, last):  # AdvantageKit drops repeated values
            w.doubles("/Drive/Gyro/OdometryYawPositions", tc, ys)
            last = ys.copy()
        w.doubles("/Drive/Gyro/OdometryYawTimestamps", tc, t[c:c + 5])
        r = 2.0
        th = yaw[c + 4] if c + 4 < len(t) else yaw[-1]
        if tc >= still_s:
            ang = (tc - still_s) * 1.0
            w.doubles("/RealOutputs/Odometry/Robot", tc, [8 + r * np.sin(ang), 4 - r * np.cos(ang), th])
        else:
            w.doubles("/RealOutputs/Odometry/Robot", tc, [8.0, 2.0, th])
    w.boolean("/DriverStation/Enabled", still_s + drive_s, False)
    return w.save(tmp_path / ("akit.wpilog.gz" if gz else "akit.wpilog"), gz)


def test_reader_decodes_structs_and_gzip(tmp_path):
    for gz in (False, True):
        log = WpiLog(akit_log(tmp_path, still_s=10, drive_s=5, gz=gz))
        s = log.read(["/RealOutputs/Odometry/Robot", "/DriverStation/Enabled"])
        pose = s["/RealOutputs/Odometry/Robot"]
        assert pose.v.shape[1] == 3 and pose.fields == ["x", "y", "rad"]
        assert np.allclose(pose.v[0, :2], [8.0, 2.0])
        assert list(s["/DriverStation/Enabled"].v[:2]) == [0.0, 1.0]


def test_channels_pairs_deduplicated_yaw_queue(tmp_path):
    p = akit_log(tmp_path, arw=0.0, drift_dps=0.0, still_s=20, drive_s=10)
    ch = frclogs.channels(p)
    assert ch.yaw.key == "/Drive/Gyro/OdometryYawPositions"
    assert np.median(np.diff(ch.yaw.t)) == pytest.approx(0.004, rel=1e-3)
    # Still: yaw stays 0 although most cycles were dropped as repeats; driving: 1 rad/s.
    assert np.all(ch.yaw.v[ch.yaw.t < 19] == 0)
    drive = (ch.yaw.t > 21) & (ch.yaw.t < 29)
    assert np.polyfit(ch.yaw.t[drive], ch.yaw.v[drive], 1)[0] == pytest.approx(1.0, rel=1e-3)


def test_imu_characterization_recovers_noise_and_drift(tmp_path):
    arw, drift = 1e-4, 0.01
    r = imuchar.analyze_log(akit_log(tmp_path, arw=arw, drift_dps=drift, still_s=300, drive_s=20, seed=3))
    assert len(r.stills) == 1
    assert r.stills[0].drift_dps == pytest.approx(drift, abs=0.002)
    tau = np.array([10 ** k for k, _, _ in r.avar])
    av = np.array([a / n for _, a, n in r.avar])
    fit = imuchar.fit_allan(tau, av)
    assert fit["arw_rad_s_rthz"] == pytest.approx(arw, rel=0.25)


def test_imu_characterization_sees_quantization_and_update_rate(tmp_path):
    r = imuchar.analyze_log(akit_log(tmp_path, arw=2e-4, drift_dps=0.02, lsb_deg=0.01, still_s=60, drive_s=20))
    assert r.stills[0].step_deg == pytest.approx(0.01, rel=0.05)
    assert r.update_hz == pytest.approx(250, rel=0.05)


def test_dejump_removes_pose_corrections():
    t = np.arange(0, 10, 0.02)
    pose = np.stack([t * 1.0, np.zeros_like(t), np.zeros_like(t)], 1)
    pose[t >= 5, 0] += 0.5  # a vision correction: 0.5 m in one 20 ms step (25 m/s)
    p, n = motionstats.dejump(t, pose)
    assert n == 1
    assert np.allclose(np.diff(p[:, 0]), 0.02, atol=1e-9)


def test_export_trace_is_smooth_and_field_anchored(tmp_path):
    p = akit_log(tmp_path, arw=0.0, drift_dps=0.0, still_s=5, drive_s=20)
    out = tmp_path / "trace.csv"
    info = motionstats.export_trace(p, 6, 24, out, "test trace")
    a = np.loadtxt(out, delimiter=",", comments="#")
    assert info["rows"] == len(a) and a[0, 0] == 0
    r = np.hypot(a[:, 1] - 8, a[:, 2] - 4)
    assert np.allclose(r, 2.0, atol=0.02)  # the logged circle, in field coordinates
    assert "test trace" in out.read_text().splitlines()[0]


def test_collections_split_by_license():
    for c in frclogs.COLLECTIONS.values():
        assert (c.use == "example") == (c.license != "none"), c.name
        assert c.path.parent.name == ("licensed" if c.use == "example" else "local")


def test_mount_rotation_levels_a_tilted_accelerometer():
    from scipy.spatial.transform import Rotation

    g = np.array([0.0, 0.0, frclogs.G])
    tilt = Rotation.from_euler("xy", [3.0, -2.0], degrees=True).as_matrix()  # sensor-from-level
    rng = np.random.default_rng(0)
    vib_level = rng.normal(0, 1, (500, 3))
    raw = (g + vib_level) @ tilt.T
    R, info = imuchar.mount_rotation(raw.mean(0))
    assert info["gravity_removed"] is False and info["tilt_deg"] == pytest.approx(3.6, abs=0.2)
    lev = imuchar.level(raw, R)
    assert np.allclose(lev.mean(0), [0, 0, frclogs.G], atol=0.15)
    # Gravity-free readings (world linear acceleration) are left alone.
    R0, info0 = imuchar.mount_rotation(vib_level.mean(0))
    assert info0["gravity_removed"] and np.allclose(R0, np.eye(3))


def test_mount_rotation_two_axis_log_assumes_upright():
    tilt = np.radians(1.2)
    raw = np.array([[frclogs.G * np.sin(tilt), 0.0, np.nan]] * 10)
    R, info = imuchar.mount_rotation(raw.mean(0))
    assert info["assumed_z"] and info["tilt_deg"] == pytest.approx(1.2, abs=0.01)
    lev = imuchar.level(raw, R, z_fill=frclogs.G * np.cos(tilt))
    assert np.allclose(lev[:, :2], 0, atol=1e-9) and np.isnan(lev[:, 2]).all()
