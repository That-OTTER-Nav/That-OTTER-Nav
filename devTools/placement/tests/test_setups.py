import numpy as np
import pytest

from placement import drives, setups


def test_each_setup_differs_from_the_control_in_one_thing():
    for name, s in setups.SETUPS.items():
        n = sum(getattr(s, f) != getattr(setups.CONTROL, f) for f in s.__dataclass_fields__)
        assert n == (name != "control"), name


def test_each_pair_has_its_baseline_and_the_same_left_camera():
    renders, pairs = setups.plan()
    assert set(pairs) == set(setups.SETUPS)
    for name, ((rl, cl), (rr, cr)) in pairs.items():
        s = setups.SETUPS[name]
        left, right = renders[rl].y_m[cl], renders[rr].y_m[cr]
        assert left == pytest.approx(0.10)
        assert left - right == pytest.approx(s.baseline_m)
        for r in (rl, rr):
            assert (renders[r].setup.lens, renders[r].setup.height_m, renders[r].setup.tilt_up_deg) == (s.lens, s.height_m, s.tilt_up_deg)


@pytest.mark.skipif(not drives.LIBRARY.exists(), reason="needs the library")
def test_the_scenario_puts_the_cameras_there():
    from frcsim import scenario as sc

    renders, _ = setups.plan()
    r = renders["rights_0.3_0.4"]
    sim = sc.build(sc.load(drives.scenario(drives.DRIVES[0], r, 10)))
    for i in (0, 1):
        assert sim.rig.T_chassis_cam(i)[:3, 3] == pytest.approx([0.30, r.y_m[i], 0.50])
    # The same drive as the library's
    g = np.loadtxt(drives.LIBRARY / drives.DRIVES[0] / "mav0/state_groundtruth_estimate0/data.csv", delimiter=",")
    assert np.abs(sim.trajectory.body(g[:400, 0] * 1e-9).p - g[:400, 1:4]).max() < 1e-3
