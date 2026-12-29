import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from pvbench import duke


def walk(seconds=20.0):
    t = np.arange(0, seconds, 0.01)
    p = np.column_stack([np.sin(t), 0.5 * np.sin(1.7 * t), 0.2 * np.cos(0.9 * t)])
    turn = Rotation.from_rotvec(np.column_stack([0.5 * np.sin(1.3 * t), 0.4 * np.sin(0.8 * t), np.sin(0.6 * t)]))
    return t, p, turn


def test_scoring_undoes_lever_arm_time_offset_and_frame():
    t, p, turn = walk()
    lever, late, frame = np.array([-0.05, 0.15, 0.1]), 0.04, Rotation.from_rotvec([0.1, 0.2, 1.0])
    marker = t, p + turn.apply(lever), turn.as_quat()
    est = t + late, frame.apply(p) + [3, 2, 1], (frame * turn).as_quat()
    pair = duke.Pair(est, marker, (0, 20))
    found = duke.lever_arm([pair])
    assert found == pytest.approx(lever, abs=0.002)
    assert pair.offset(found) == pytest.approx(late, abs=0.001)
    assert pair.rmse(late, lever) < 1e-3


def test_a_scale_error_is_only_forgiven_when_asked():
    t, p, turn = walk()
    pair = duke.Pair((t, 1.05 * p, turn.as_quat()), (t, p, turn.as_quat()), (0, 20))
    assert pair.rmse(0, np.zeros(3)) > 0.02
    assert pair.rmse(0, np.zeros(3), scale=True) < 1e-6


def test_stamps_keep_every_nanosecond():
    assert duke.ns("1.749918165810331345e+09") == 1749918165810331345
