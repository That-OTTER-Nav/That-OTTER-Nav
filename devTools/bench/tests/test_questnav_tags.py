"""Our side of the comparison with QuestNav's tag code: placing, observations and our rules."""

import numpy as np
import pytest
from pvbench import questnav_tags as Q
from pvbench import simlib


def motion(n=600, dt=1 / 60):
    """Driving a curve at 1.5 m/s."""
    t = np.arange(n) * dt
    X = np.tile(np.eye(4), (n, 1, 1))
    for i, s in enumerate(t):
        X[i, :3, :3] = simlib._turn(0.3 * s)
    v = np.column_stack([1.5 * np.cos(0.3 * t), 1.5 * np.sin(0.3 * t), 0 * t])
    X[:, :3, 3] = np.cumsum(v, axis=0) * dt
    return t, X


def test_placed_starts_where_told_and_keeps_the_motion():
    t, X = motion()
    told = np.eye(4)
    told[:3, :3], told[:3, 3] = simlib._turn(1.0), (3.0, 2.0, 0.1)
    Y = Q.placed(t, X, told)
    assert np.allclose(Y[0], told)
    assert np.allclose(np.linalg.inv(Y[0]) @ Y[-1], np.linalg.inv(X[0]) @ X[-1])


def test_input_puts_a_frames_tags_after_its_pose(tmp_path):
    t, X = motion(4)
    obs = [(t[2] + 3e-7, X[2], 3, 1.0, 2.0), (t[3], X[3], 3, 1.0, 9.0)]
    Q.write_input(tmp_path / "in", t, X, obs, Q.DEFAULT)
    kinds = [ln.split()[0] for ln in (tmp_path / "in").read_text().splitlines()]
    assert kinds == ["C", "R", "V", "O", "V", "O", "V", "T", "O", "V", "O"]  # the far one is left out
    tag = next(ln for ln in (tmp_path / "in").read_text().splitlines() if ln[0] == "T").split()
    assert float(tag[1]) == pytest.approx(t[2], abs=1e-9)
    assert float(tag[9]) == pytest.approx(0.05 * 2.0**2 / 3)


@pytest.mark.parametrize("tags", (1, 2))
def test_our_rules_correct_a_wrong_start(tags):
    """Tags seen on the way put right 0.3 m and 3 degrees, one tag at a time too."""
    from frcsim.validate import CameraModel  # noqa: F401  only to skip where the simulator isn't installed

    class M:
        K = np.array([[600.0, 0, 640], [0, 600.0, 400], [0, 0, 1]])
        distortion = np.zeros(4)

    t, X = motion()
    T_BC = np.eye(4)
    T_BS = np.eye(4)
    T_BS[:3, :3] = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])  # looks forward
    world, found = {}, []
    s = 0.0826
    for i in range(0, 600, 3):
        W, dets = X[i] @ T_BS, []
        for k in range(tags):
            j = len(world)
            # 2.5 m ahead, turned 35 degrees so that one tag's pose isn't ambiguous
            a = np.radians(35)
            c = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]]) @ np.array(
                [[np.cos(a), 0, -np.sin(a)], [0, 1, 0], [np.sin(a), 0, np.cos(a)]]) + [0.6 * k - 0.3, 0, 2.5]
            world[j] = c @ W[:3, :3].T + W[:3, 3]
            dets.append((j, c[:, :2] / c[:, 2:] * 600 + [640, 400]))
        found.append((t[i], dets))
    told = X[0].copy()
    told[:3, :3], told[:3, 3] = simlib._turn(np.radians(3.0)) @ told[:3, :3], told[:3, 3] + [0.15, 0.1, 0]
    Y = Q.our_rules(t, Q.placed(t, X, told), {0: found}, world, 2 * s, [(M, T_BS)], T_BC, (0,), Q.RULES[0], {})
    assert np.linalg.norm(Y[-1, :3, 3] - X[-1, :3, 3]) < 0.02
    assert np.degrees(np.arccos(np.clip((np.trace(Y[-1, :3, :3].T @ X[-1, :3, :3]) - 1) / 2, -1, 1))) < 0.2
