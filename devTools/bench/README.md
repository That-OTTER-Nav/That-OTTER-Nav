# devTools/bench (development only)

Evaluation harness (plan Phase 4, step 5): ATE, RPE, drift per meter, tag-reacquisition time, CPU
and latency, per run as JSON plus an HTML summary.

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
Where VIO spends its time, and what to speed up: [SPEED.md](SPEED.md).

A real Quest 3 against our VIO, on others' recordings: [QUESTNAV.md](QUESTNAV.md).

Skid compensation for swerve odometry, with tags and VIO in WPILib's pose estimator: [SKID.md](SKID.md).
Two coprocessors with VIO, facing opposite ways: [TWOVIO.md](TWOVIO.md).
The IMU over CAN or NetworkTables: [IMULINK.md](IMULINK.md).

## Modes

A mode turns a dataset into `estimate.csv` (body pose in the dataset's world frame, the WPILib
field for FRC data, same columns as the ground truth) and optionally `timing.csv` (per-frame
latency). External modes are commands in [modes.yaml](modes.yaml), with `{dataset}` and `{out}`
substituted; vio-core's `vioReplay` is there as `vio_a`, `vio_b` and their `_tags` versions. Built-in baselines:

| Mode | What it is |
|---|---|
| `wheel_odometry` | `odometry0` as recorded: wheel encoders with the drive's heading |
| `odometry_heading` | `odometry0` velocities integrated with the IMU's fused heading, as most FRC robots run |
| `tag_imu` | Gyro + tags, accelerometer between fixes: PhotonVision's detector and multi-tag PnP in an IMU filter. No wheels; needs `field.json` |
| `tag_imu_gyro` | The same, with the gyro fallback: frames whose tags measure yaw worse than 1° take it from the gyro |

## Gyro + tags, with and without VIO

The comparison that matters for a robot is gyro + tags against gyro + tags + VIO. Wheels are an
optional extra: they slide in turns and lose traction, so few teams trust them for long.
Why the gyro is only a fallback for yaw: [BENCHMARKS.md](BENCHMARKS.md#gyro-yaw-and-apriltags).

| | No VIO | With VIO |
|---|---|---|
| No wheels | `tag_imu_gyro` (any dataset); `gyro_tags`, `imu_tags` (simulation library) | `vioReplay --tags`; `vio_tags` |
| Wheels | `wheels_tags`, `wheels_tags_yaw` (simulation library) | not built: vio-core's replay takes no wheel data |

### Re-running the tag baselines on another computer

1. Check out this branch and install the environment (above). Build `vioReplay`:
   `gradlew vio-core:installVioReplayWindowsx86-64Executable -PnoGtsam` (or your platform's task).
2. Run both modes on every converted dataset with a `field.json`: the four PennCOSYVIO sequences
   (real tags) and the EuRoC sequences with tags drawn in.

   ```
   python -m pvbench run --mode tag_imu tag_imu_gyro --dataset "DATA/penncosyvio_*" "DATA/euroc_*_tags" --name tag_gyro
   ```

   Detection takes most of the time and is cached in `results/tag_gyro/<dataset>/_tags/`.
   `tags.json` next to each estimate counts the frames that took their yaw from the gyro.
3. Run VIO on the same datasets: `vioReplay DATASET --mode vio --imu-noise-scale 10 --tags`.
   It starts without ground truth: unplaced until its first tag, and scored from there. The two
   modes above still set the gyro's zero at the true start heading, which favors them slightly.
4. Compare the SE(3)-aligned ATE (`metrics.json`: `ate`, `se3_aligned`), as BENCHMARKS.md does, and
   the field error, which is what a robot acts on. Add the rows to `benchmarks/odometry.csv`.

VIO-only, VO-only, published and tag-detection rows don't use this code and needn't be re-run.
Check: `euroc_V1_01_easy_tags` gives a field error of 0.122 m (`tag_imu`) and 0.136 m
(`tag_imu_gyro`). The fallback doesn't help there; the error comes from gaps without tags.

### On the simulation library

```
python -m pvbench.simlib run D:/frc-sim-library/v3 --out results/simlib --replay PATH/TO/vioReplay --jobs 8
python -m pvbench.simlib score D:/frc-sim-library/v3 --out results/simlib
python -m pvbench.yawtrust D:/frc-sim-library/v3 --out results/simlib
python -m pvbench.tagtrust --help
```

The library isn't in the repository: copy it, or render it again with `devTools/sim`. `--steps`
picks parts: `tags` (detections, simulated IMUs, tag baselines), `yaw` (`gyro_tags` and
`wheels_tags_yaw`, after `tags`), `ours` (VIO and VO, plus `vio_tags_drop`, which drops ambiguous
tags). `tagtrust` reads the tag traces that `ours` saves and shows which factors (distance, speed,
turning, vibration...) make tags worse than their stated uncertainty. `VIO_PRESETS` must point at
`vio-core/imu-presets.json`. Every simulation gets ten device models driven by its own motion,
vibration and hits (`frcsim/imudevices.py`). Runs whose path jumps are scored up to the jump.

All results here except those measured with commit [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31) in
[BENCHMARKS.md](BENCHMARKS.md#simulated-frc-matches) include 27 simulations with a fault that is now
repaired: at a stop, their true heading jumped (22 of them by 1.5 to 10 deg) and no gyro saw it. Of the 94
drives that chose no setting, 15 are among those 22; VIO's median error without tags was 5.2 cm on
the others against 6.1 cm on all. Tag detections stored for these 27 before 2026-12-30 are out of date.

### On recordings no setting was chosen on

[vector.py](pvbench/vector.py) converts five of [VECtor's](https://star-datasets.github.io/vector/download/)
recordings, runs our VIO on them and scores it; its first lines list the files and commands. **Do not choose
settings on them**: they are our only test that nothing was fitted to.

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
| Drift | end-point error after aligning the first pose, per meter travelled |
| Tag reacquisition | from each moment tags come back into view (after >= 0.5 s without any, or the start) until the field error is under 0.15 m and 3 deg for 0.2 s; unresolved when that doesn't happen before the next gap. "In view" is geometric (corners inside the image, facing the camera, smallest edge >= 36 px for 36h11), independent of any estimator; occlusion isn't modelled |
| CPU, realtime | CPU seconds per second of data (cores busy) and data duration / wall time; external modes are sampled with psutil every 50 ms, with peak memory |
| Latency | p50 / p95 / max of `timing.csv` |
