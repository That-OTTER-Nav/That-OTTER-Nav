# devTools/bench (development only)

Evaluation harness (plan Phase 4, step 5): ATE, RPE, drift per metre, tag-reacquisition time, CPU
and latency, per run as JSON plus an HTML summary. Later the modeled QuestNav comparison (Phase 7).
See [PLAN.md](../../PLAN.md).

```
cd devTools\bench
uv pip install --python ..\sim\.venv -e .          # uses the simulator's venv (frcsim is needed)
..\sim\.venv\Scripts\python -m pvbench modes
..\sim\.venv\Scripts\python -m pvbench run --mode wheel_odometry odometry_heading `
    --dataset "D:/frc-sim-library/v1/*/v0*" --imu recorded pigeon2 navx_mxp --name baselines
..\sim\.venv\Scripts\python -m pvbench report results\baselines
..\sim\.venv\Scripts\python -m pytest
```

One command runs any mode over any dataset x IMU preset (the Phase 4 exit criterion). Results go
to `results/<name>/<dataset>/<mode>[__imu_<preset>]/` (`metrics.json`, `estimate.csv`, logs) and
`results/<name>/index.html`; `results/` is git-ignored.

Accuracy and cost of vio-core's options, with board picks: [ABLATION.md](ABLATION.md)
(`ablation.py`, `ablation_cost.py`).
Results against published VIO systems, and PhotonVision's tag detector against NAPA:
[BENCHMARKS.md](BENCHMARKS.md).

## Modes

A mode turns a dataset into `estimate.csv` (body pose in the dataset's world frame, the WPILib
field for FRC data, same columns as the ground truth) and optionally `timing.csv` (per-frame
latency). External modes are commands in [modes.yaml](modes.yaml), with `{dataset}` and `{out}`
substituted; vio-core's replay runner goes there once it builds. Built-in baselines:

| Mode | What it is |
|---|---|
| `wheel_odometry` | `odometry0` as recorded: wheel encoders with the drive's heading |
| `odometry_heading` | `odometry0` velocities integrated with the IMU's fused heading, as most FRC robots run |

## IMU presets

`--imu PRESET` evaluates a hard-linked copy of the dataset whose `imu0` is synthesized from ground
truth through an frcsim device model (`frcsim/gtimu.py`; plan Phase 4, step 3). Splines through the
ground truth are differentiated for angular rate and specific force; simulated ground truth is
interpolated exactly, real (motion-capture) ground truth is smoothed with a 20 Hz cutoff.
Ground truth at rate r can't carry motion above r/2: on simulated 200 Hz ground truth the specific
force is within ~1 m/s^2 (median) of the simulator's own, as good as finite differences at that
rate. `recorded` keeps the dataset's own IMU.

## Metrics

| Metric | Definition |
|---|---|
| ATE field | position / yaw error RMSE with no alignment (field frame; what a robot acts on) |
| ATE yaw-aligned, SE3 | after the best rotation about z plus translation (what VIO can't observe), or full rigid alignment |
| RPE | relative error over pairs 1 m of travel apart (also as % of distance) and 1 s apart |
| Drift | end-point error after aligning the first pose, per metre travelled |
| Tag reacquisition | from each moment tags come back into view (after >= 0.5 s without any, or the start) until the field error is under 0.15 m and 3 deg for 0.2 s; unresolved when that doesn't happen before the next gap. "In view" is geometric (corners inside the image, facing the camera, smallest edge >= 36 px for 36h11), independent of any estimator; occlusion isn't modelled |
| CPU, realtime | CPU seconds per second of data (cores busy) and data duration / wall time; external modes are sampled with psutil every 50 ms, with peak memory |
| Latency | p50 / p95 / max of `timing.csv` |
