"""pvbench.tagtrust finds the factor that makes tags worse than they claim, and only that one."""

import csv

import numpy as np

from pvbench import tagtrust


def _trace(path, n, seed):
    rng = np.random.default_rng(seed)
    rows = []
    for _ in range(n):
        r = {f: rng.uniform(1, 5) for f in tagtrust.FACTORS}
        r |= {"tag_pos_sigma_m": 0.05 * r["distance_m"], "nees": 5.0}
        # grows with distance as claimed, and with speed on top
        r["tag_pos_err_m"] = r["tag_pos_sigma_m"] * r["speed"] * rng.uniform(0.8, 1.2)
        rows.append(r)
    rows.append({**rows[0], "nees": -1.0, "tag_pos_err_m": -1.0})  # position only: no pose error
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)


def test_finds_the_unmodelled_factor(tmp_path, capsys):
    _trace(tmp_path / "a.csv", 400, 1)
    r = tagtrust.analyse(tagtrust.load(tmp_path / "a.csv"))
    assert r["poses"] == 400
    assert r["speed"] > 0.8
    assert all(abs(r[f]) < 0.2 for f in tagtrust.FACTORS if f != "speed")
    assert tagtrust.main([str(tmp_path / "a.csv")]) == 0
    assert "1 of 1" in capsys.readouterr().out


def test_too_few_poses(tmp_path):
    _trace(tmp_path / "a.csv", 5, 2)
    assert tagtrust.load(tmp_path / "a.csv") is None
    assert tagtrust.main([str(tmp_path / "a.csv")]) == 1
