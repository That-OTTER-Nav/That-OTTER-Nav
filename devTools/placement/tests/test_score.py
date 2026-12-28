import numpy as np

from frcsim.camera import CameraModel
from frcsim.validate import read_sensor_yaml
from placement import score


def rig(baseline, f=900.0):
    m = CameraModel(1280, 800, f, f, 640, 400, np.array([0.1, 0.2, 0, 0, 0.01, 0.4, 0.05, 0.001]))
    right = np.eye(4)
    right[1, 3] = -baseline
    return [(m, np.eye(4)), (m, right)]


def test_every_setup_gets_the_same_errors():
    a, b = score.wrong(rig(0.06), "d", 1), score.wrong(rig(0.40, 500), "d", 1)
    for i in (0, 1):
        assert np.isclose(a[i][0].fx / 900, b[i][0].fx / 500)
        assert np.isclose(a[i][0].cx, b[i][0].cx)
    assert np.allclose(a[1][1][:3, :3], b[1][1][:3, :3])
    assert np.allclose(a[1][1][1, 3] + 0.06, b[1][1][1, 3] + 0.40)
    assert not np.isclose(score.wrong(rig(0.06), "d", 2)[0][0].fx, a[0][0].fx)


def test_the_calibration_survives_the_file(tmp_path):
    (tmp_path / "s.yaml").write_text(score.sensor_yaml(*rig(0.2)[1]))
    m, T = read_sensor_yaml(tmp_path / "s.yaml")
    assert np.allclose(m.distortion, rig(0.2)[0][0].distortion)
    assert np.allclose(T, rig(0.2)[1][1])
