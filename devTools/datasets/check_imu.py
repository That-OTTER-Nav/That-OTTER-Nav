"""Check a EuRoC sequence's IMU against its independent motion capture.

    python devTools/datasets/check_imu.py F:/vio-data/euroc/V1_02_medium [more sequences...]

EuRoC's state_groundtruth_estimate0 is a batch fit of the tracker and the IMU together, so it
cannot vouch for the IMU on its own. This compares the IMU with the raw tracker instead:

- stream: rate, gaps, timestamps out of order, readings near the sensor's range limit
- gyro against the angular rate from Vicon orientations (vicon0; Vicon rooms only), and the
  time offset that best lines them up
- accelerometer against the specific force from tracker positions (vicon0, or leica0 in the
  Machine Hall, which tracks position only and borrows its orientation from the ground truth)
- the ground truth against the raw tracker

Both IMU checks subtract one constant bias per axis, fitted over the sequence, and filter the IMU
the same way differentiation filters the tracker. Prints a table; --json writes the numbers.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

G_W = np.array([0.0, 0.0, -9.81])
# ADIS16448 ranges: +-1000 deg/s, +-18 g
GYRO_RANGE = np.radians(1000.0)
ACCEL_RANGE = 18 * 9.81


def load_csv(path: Path) -> np.ndarray:
    return np.loadtxt(path, delimiter=",", comments="#")


def t_bs(sensor_yaml: Path) -> np.ndarray:
    """The 4x4 T_BS of an ASL sensor.yaml."""
    text = sensor_yaml.read_text(encoding="utf-8")
    i = text.index("T_BS")
    block = text[text.index("data:", i) :]
    numbers = block[block.index("[") + 1 : block.index("]")]
    return np.array([float(x) for x in numbers.replace("\n", " ").split(",")]).reshape(
        4, 4
    )


def quat_to_rot(q: np.ndarray) -> np.ndarray:
    """(N, 4) w, x, y, z -> (N, 3, 3)"""
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    w, x, y, z = q.T
    return np.stack(
        [
            np.stack(
                [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1
            ),
            np.stack(
                [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1
            ),
            np.stack(
                [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1
            ),
        ],
        -2,
    )


def log_so3(R: np.ndarray) -> np.ndarray:
    """(N, 3, 3) -> (N, 3) rotation vectors"""
    c = np.clip((np.trace(R, axis1=1, axis2=2) - 1) / 2, -1, 1)
    th = np.arccos(c)
    v = np.stack(
        [R[:, 2, 1] - R[:, 1, 2], R[:, 0, 2] - R[:, 2, 0], R[:, 1, 0] - R[:, 0, 1]], -1
    )
    s = np.where(th < 1e-9, 1.0, th / (2 * np.sin(np.maximum(th, 1e-9))))
    return v * np.where(th < 1e-9, 0.5, s)[:, None]


def window_mean(
    t: np.ndarray, x: np.ndarray, lo: np.ndarray, hi: np.ndarray
) -> np.ndarray:
    """Mean of samples x(t) over each [lo, hi) window, from cumulative sums."""
    c = np.vstack([np.zeros((1, x.shape[1])), np.cumsum(x, 0)])
    a, b = np.searchsorted(t, lo), np.searchsorted(t, hi)
    n = np.maximum(b - a, 1)
    return (c[b] - c[a]) / n[:, None]


def fit_stats(measured: np.ndarray, reference: np.ndarray) -> dict:
    """Constant bias per axis, then residual RMS and the fraction of variance explained."""
    ok = np.all(np.isfinite(measured), 1) & np.all(np.isfinite(reference), 1)
    m, r = measured[ok], reference[ok]
    bias = np.median(m - r, 0)
    res = m - bias - r
    return {
        "bias": bias.round(4).tolist(),
        "residual_rms": float(np.sqrt(np.mean(res**2))),
        "signal_rms": float(np.sqrt(np.mean((r - r.mean(0)) ** 2))),
        "r2": float(1 - np.sum(res**2) / np.sum((r - r.mean(0)) ** 2)),
        "samples": int(ok.sum()),
    }


def check(seq: Path) -> dict:
    mav = seq / "mav0"
    imu = load_csv(mav / "imu0" / "data.csv")
    gt = load_csv(mav / "state_groundtruth_estimate0" / "data.csv")
    t_imu = imu[:, 0] * 1e-9
    gyro, accel = imu[:, 1:4], imu[:, 4:7]
    out: dict = {"sequence": seq.name}

    dt = np.diff(t_imu)
    med = float(np.median(dt))
    out["stream"] = {
        "rate_hz": round(1 / med, 2),
        "gaps": int(np.sum(dt > 1.5 * med)),
        "longest_gap_ms": round(float(dt.max()) * 1e3, 1),
        "out_of_order": int(np.sum(dt <= 0)),
        "gyro_near_range": int(np.sum(np.abs(gyro) > 0.95 * GYRO_RANGE)),
        "accel_near_range": int(np.sum(np.abs(accel) > 0.95 * ACCEL_RANGE)),
        "max_gyro_rad_s": round(float(np.abs(gyro).max()), 2),
        "max_accel_m_s2": round(float(np.abs(accel).max()), 2),
    }

    # Tracker poses of the body (= IMU) frame: T_WB = T_WS * T_BS^-1
    if (mav / "vicon0").is_dir():
        tracker = "vicon0"
        v = load_csv(mav / "vicon0" / "data.csv")
        T = t_bs(mav / "vicon0" / "sensor.yaml")
        R_bs, p_bs = T[:3, :3], T[:3, 3]
        t_tr = v[:, 0] * 1e-9
        R_ws = quat_to_rot(v[:, 4:8])
        R_wb = R_ws @ R_bs.T
        p_wb = v[:, 1:4] - np.einsum("nij,j->ni", R_wb, p_bs)
        has_rotation = True
    else:
        tracker = "leica0"
        v = load_csv(mav / "leica0" / "data.csv")
        p_bs = t_bs(mav / "leica0" / "sensor.yaml")[:3, 3]
        t_tr = v[:, 0] * 1e-9
        # Position only: the prism's offset is turned with the ground truth's orientation
        idx = np.searchsorted(gt[:, 0] * 1e-9, t_tr).clip(0, len(gt) - 1)
        R_wb = quat_to_rot(gt[idx, 4:8])
        p_wb = v[:, 1:4] - np.einsum("nij,j->ni", R_wb, p_bs)
        has_rotation = False
    out["tracker"] = tracker
    order = np.argsort(t_tr)
    t_tr, R_wb, p_wb = t_tr[order], R_wb[order], p_wb[order]
    keep = np.concatenate([[True], np.diff(t_tr) > 1e-6])
    t_tr, R_wb, p_wb = t_tr[keep], R_wb[keep], p_wb[keep]

    # The tracker runs on its own clock: find its offset from the ground truth (which EuRoC
    # aligned to the IMU) by matching positions, and move it onto the IMU's clock
    t_gt = gt[:, 0] * 1e-9

    def position_rms(off: float) -> float:
        t = t_tr + off
        sel = (t > t_gt[0]) & (t < t_gt[-1])
        p = np.stack([np.interp(t[sel], t_gt, gt[:, 1 + i]) for i in range(3)], -1)
        d = p - p_wb[sel]
        d -= np.median(d, 0)
        return float(np.sqrt(np.mean(np.sum(d**2, 1))))

    coarse = min(np.arange(-0.5, 0.501, 0.01), key=position_rms)
    offset = min(np.arange(coarse - 0.01, coarse + 0.0101, 0.001), key=position_rms)
    out["tracker_clock_offset_ms"] = round(float(offset) * 1e3)
    t_tr = t_tr + offset
    if tracker == "leica0":  # its borrowed orientations must follow the shift
        idx = np.searchsorted(t_gt, t_tr).clip(0, len(gt) - 1)
        R_wb = quat_to_rot(gt[idx, 4:8])
        p_wb = load_csv(mav / "leica0" / "data.csv")[order][keep][:, 1:4] - np.einsum(
            "nij,j->ni", R_wb, p_bs
        )
    # Only where the tracker had the robot: skip spans with dropouts
    tr_dt = float(np.median(np.diff(t_tr)))
    dropout = 3 * tr_dt
    cum_bad = np.concatenate([[0], np.cumsum(np.diff(t_tr) > dropout)])

    if has_rotation:
        # Angular rate in the body frame from orientations K samples apart (100 ms: tracker noise
        # differentiated over one 10 ms step swamps the signal), against the mean gyro reading
        # over the same interval; scan the time offset
        K = max(1, round(0.1 / tr_dt))
        Ra, Rb = R_wb[:-K], R_wb[K:]
        lo, hi = t_tr[:-K], t_tr[K:]
        w_tr = log_so3(np.einsum("nji,njk->nik", Ra, Rb)) / (hi - lo)[:, None]
        good_step = (
            (cum_bad[K:] == cum_bad[:-K])
            & (lo > t_imu[0] + 0.05)
            & (hi < t_imu[-1] - 0.05)
        )
        best = None
        for off_ms in range(-20, 21, 1):  # what is left after the clock offset
            off = off_ms * 1e-3
            s = fit_stats(
                window_mean(t_imu + off, gyro, lo, hi)[good_step], w_tr[good_step]
            )
            if best is None or s["residual_rms"] < best[1]["residual_rms"]:
                best = (off_ms, s)
        out["gyro"] = {**best[1], "best_offset_ms": best[0]}

    # Specific force from positions: second difference over +-h (200 ms, for the same reason),
    # against the IMU filtered by the same (triangular) kernel
    h = 0.2
    tc = t_tr[(t_tr > t_tr[0] + h) & (t_tr < t_tr[-1] - h)]
    p_at = np.stack(
        [np.interp(tc + d, t_tr, p_wb[:, i]) for d in (-h, 0, h) for i in range(3)], -1
    ).reshape(len(tc), 3, 3)
    a_w = (p_at[:, 0] - 2 * p_at[:, 1] + p_at[:, 2]) / h**2
    near = np.searchsorted(t_tr, tc).clip(1, len(t_tr) - 1)
    a_i = np.searchsorted(t_tr, tc - h).clip(0, len(t_tr) - 1)
    b_i = np.searchsorted(t_tr, tc + h).clip(0, len(t_tr) - 1)
    # ... where both the tracker and the IMU cover the window (the tracker often starts earlier)
    span_ok = (
        (cum_bad[a_i] == cum_bad[b_i]) & (tc - h > t_imu[0]) & (tc + h < t_imu[-1])
    )
    R_c = R_wb[near]
    f_b = np.einsum("nji,nj->ni", R_c, a_w - G_W)
    # Triangular kernel = mean of two box means over [t-h, t] and [t, t+h] windows, convolved
    tri = np.zeros_like(f_b)
    for k in range(20):
        a0 = tc - h + k * h / 20
        tri += window_mean(t_imu, accel, a0, a0 + h)
    tri /= 20
    out["accel"] = fit_stats(tri[span_ok], f_b[span_ok])

    # Ground truth against the raw tracker, after the clock offset (positions; rotations where
    # the tracker has them)
    inside = (t_tr > t_gt[0]) & (t_tr < t_gt[-1])
    p_gt = np.stack([np.interp(t_tr[inside], t_gt, gt[:, 1 + i]) for i in range(3)], -1)
    dp = p_gt - p_wb[inside]
    dp -= np.median(dp, 0)  # the batch fit may sit a constant offset from the marker
    gt_check = {"position_rms_m": float(np.sqrt(np.mean(np.sum(dp**2, 1))))}
    if has_rotation:
        idx = np.searchsorted(t_gt, t_tr[inside]).clip(0, len(gt) - 1)
        dR = np.einsum("nji,njk->nik", quat_to_rot(gt[idx, 4:8]), R_wb[inside])
        gt_check["rotation_rms_deg"] = float(
            np.degrees(np.sqrt(np.mean(np.sum(log_so3(dR) ** 2, 1))))
        )
    out["ground_truth_vs_tracker"] = gt_check
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("sequences", nargs="+", type=Path)
    ap.add_argument("--json", type=Path, help="write the results here")
    args = ap.parse_args(argv)
    results = [check(s) for s in args.sequences]
    print(
        "| Sequence | Tracker | IMU gaps | Near range | Gyro residual (signal) rad/s | Gyro R² | Offset ms "
        "| Accel residual (signal) m/s² | Accel R² | GT-tracker pos mm | GT-tracker rot deg | Tracker clock ms |"
    )
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in results:
        s, g, a, c = (
            r["stream"],
            r.get("gyro"),
            r["accel"],
            r["ground_truth_vs_tracker"],
        )
        gyro_cells = (
            f"{g['residual_rms']:.3f} ({g['signal_rms']:.2f}) | {g['r2']:.4f} | {g['best_offset_ms']}"
            if g
            else "– | – | –"
        )
        rot = c.get("rotation_rms_deg")
        print(
            f"| {r['sequence']} | {r['tracker']} | {s['gaps']} | {s['gyro_near_range'] + s['accel_near_range']} "
            f"| {gyro_cells} | {a['residual_rms']:.3f} ({a['signal_rms']:.2f}) | {a['r2']:.4f} "
            f"| {c['position_rms_m'] * 1e3:.1f} | {'–' if rot is None else f'{rot:.2f}'} "
            f"| {r['tracker_clock_offset_ms']} |"
        )
    if args.json:
        args.json.write_text(json.dumps(results, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
