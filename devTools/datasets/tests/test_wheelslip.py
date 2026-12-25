import numpy as np

from vioconv import wheelslip


def _run(scale, heading=0.7):
    t = np.arange(0, 60, 0.1)
    xy = np.column_stack([2 * t, np.sin(t)])
    yaw = 0.3 * np.sin(0.2 * t)
    c, s = np.cos(-heading), np.sin(-heading)
    odom = np.column_stack([scale * xy @ np.array([[c, s], [-s, c]]), yaw - heading])
    return t, xy, yaw, odom


def test_perfect_wheels_in_their_own_frame_have_no_drift():
    t, xy, yaw, odom = _run(1.0)
    d = wheelslip.drift(t, xy, yaw, t, odom)
    assert max(d[w][:, 1].max() for w in d) < 1e-9


def test_a_scale_error_is_that_share_of_the_distance():
    t, xy, yaw, odom = _run(1.1)
    x = wheelslip.summarize([wheelslip.drift(t, xy, yaw, t, odom)])[10.0]
    assert abs(x["median_m"] - 2.0) < 0.05  # 10 % of 20 m


def test_windows_across_a_pose_reset_are_left_out():
    t, xy, yaw, odom = _run(1.0)
    odom[300:, 0] += 5
    d = wheelslip.drift(t, xy, yaw, t, odom)
    assert max(d[w][:, 1].max() for w in d) < 1e-9
