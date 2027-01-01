# FRC VIO sim

Built by **FRC Team 4967, [That ONE Team](https://www.thatoneteam.org/)**.

{{SIMS}} simulated FIRST Robotics Competition (FRC) runs for developing and testing visual-inertial odometry (VIO),
stereo odometry, SLAM and AprilTag localization: {{FRAMES}} stereo frame pairs, {{MINUTES}} minutes, {{GB}} GB.
Each run has synchronized stereo video, IMU, wheel odometry and exact ground truth, on the 2022–2026 fields, with
other robots, collisions, vibration, motion blur and imperfect cameras.

**{{FOUR}} of the simulations have four videos:** two stereo pairs on the same robot, one facing forward and one backward,
with the same IMU, wheel odometry and ground truth. See [Four videos of one simulation](#four-videos-of-one-simulation).

**You don't need {{GB}} GB of disk.** Every simulation stands alone: pick one by name and stream it, or
download only that one.

## Quick start

### 1. Pick a simulation

```python
from datasets import load_dataset

index = load_dataset("jnemecek/FRC-VIO-sim", split="train")     # one row per simulation, a few KB
for s in index:
    if s["field_year"] == 2025 and s["has_raw_imu"]:
        print(s["sim"], s["duration_s"], "s", s["size_mb"], "MB")
```

Names are `<scenario>-<variation>`, for example `teleop_2025_welded_reef-v03`.

### 2a. Stream it with images (nothing is saved to disk)

```
pip install huggingface_hub av numpy pyarrow
hf download jnemecek/FRC-VIO-sim frc_vio_sim.py --repo-type dataset --local-dir .
```

```python
import frc_vio_sim as fvs

for f in fvs.stream("teleop_2025_welded_reef-v03"):
    left, right = f["cam0"], f["cam1"]        # uint8 numpy: HxW mono, HxWx3 RGB color, None if dropped
    f["timestamp_ns"], f["gt_position"], f["gt_quaternion_wxyz"]
    f["imu_t_ns"], f["imu_gyro"], f["imu_accel"]   # samples since the previous frame
```

Simulations with four videos also yield `f["cam2"]` and `f["cam3"]`, the rear pair. To leave those out, pass
`cameras=("cam0", "cam1")`.

`stream(sim, start=300, stop=400)` reads only that part of the videos: every frame is a keyframe, so seeking
is exact and cheap. `images=False` skips the video. Lossless video is large (typically 0.3–2 MB per frame
and camera), so streaming usually runs slower than real time; download a simulation you will replay often.

### 2b. Stream the sensor data and poses with `datasets`

Each simulation is also a configuration, with one row per camera timestamp:

```python
rows = load_dataset("jnemecek/FRC-VIO-sim", "teleop_2025_welded_reef-v03", split="train", streaming=True)
```

These rows have the poses, IMU and odometry, and the index of each camera's video frame, but not the pixels.

### 2c. Download one simulation in EuRoC layout

```
python frc_vio_sim.py list
python frc_vio_sim.py download spike_2024-v00 --unpack
```

This fetches only `sims/spike_2024/v00`. `--unpack` also writes the PNG frames that EuRoC tools read (needs about
the video's size again). Without the script:

```
hf download jnemecek/FRC-VIO-sim --repo-type dataset --include "sims/spike_2024/v00/*" --local-dir FRC-VIO-sim
```

`fvs.stream(sim, root="FRC-VIO-sim")` reads the downloaded copy instead of the Hub.

## The simulations

{{TABLE}}

A scenario fixes the field, drivetrain and kind of path. Its variations differ in motion, IMU, cameras,
camera mount, lighting, venue and the other robots, so **take those from the index columns, not from the
scenario's description**. `hard_match` runs have defenders driving into the robot every 2–5 s, on purpose much
more often than in real matches.

## IMU readings

{{IMU_SIMS}} simulations have two sets of readings (`imus` in the index is the number of devices, 0 without):

- **`imus/<device>/`: use these.** Each drive as eleven IMUs for FRC would have measured it, plus `ideal`, without errors. The
  accelerometer of a swerve drive shakes as hard as in the logs of two real teams: about the same at any speed.
- **`mav0/imu0/`** and the `imu_` and `heading_` columns of `frames.parquet`: the one IMU drawn for the simulation (`imu` in the
  index), as first published. Its accelerometer shakes harder the faster a swerve drive goes, which real ones do not. The IMU biases in
  the ground truth file belong to this set.

Both have the same motion, clock and body frame, so the images, calibration and ground truth fit either one.

| Device | Gyro and accelerometer | Fused yaw |
|---|---|---|
| `adis16448`, `adis16470`, `canandgyro`, `navx-mxp`, `navx2-mxp`, `navx3`, `pigeon1`, `pigeon2`, `pigeon3`, `systemcore` | yes | yes |
| `adxrs450` | no | yes |
| `ideal` | yes | yes |

To read one, for example in `teleop_2025_welded_reef-v03`:

```python
import pandas as pd

imu = pd.read_csv("hf://datasets/jnemecek/FRC-VIO-sim/sims/teleop_2025_welded_reef/v03/imus/pigeon2/data.csv")
```

## Four videos of one simulation

These {{FOUR}} simulations carry a second stereo pair, {{REAR_FRAMES}} more frame pairs in all:
{{FOUR_LIST}}. In the index they have `videos` = 4:

```python
four = [s for s in index if s["videos"] == 4]
```

| Video | Camera | Frames per second |
|---|---|---|
| `mav0/cam0/data.mp4` | front pair, left | 60 |
| `mav0/cam1/data.mp4` | front pair, right | 60 |
| `mav0/cam2/data.mp4` | rear pair, left (seen in the direction it looks) | 20 |
| `mav0/cam3/data.mp4` | rear pair, right | 20 |

- **It is one drive.** All four cameras sit on the same robot at the same time, on one clock. There is one IMU, one
  wheel odometry and one ground truth for all of them.
- **Position:** the rear pair is the front pair turned by 180° about the robot's center. `T_BS` in each camera's
  `sensor.yaml` gives its place on the same body frame (the IMU).
- **Same kinds of cameras:** `cam2` has the resolution, lens and color of `cam0`, and `cam3` those of `cam1`.
- **Same moments:** the rear pair takes an image together with every third one of the front pair. In `frames.parquet`,
  the `cam2_` and `cam3_` columns are null in the rows between.
- **No dropped frames** in the rear pair, also where a front camera drops some.

Use them for VIO with four cameras, or for two separate estimators on one robot, such as two coprocessors that look in
opposite directions. Tools that read EuRoC data use `cam0` and `cam1` and ignore the others.

## Files

```
sims.parquet                 the index (the default configuration)
frc_vio_sim.py               reader: list, stream, download, unpack
sims/<scenario>/<variation>/
  frames.parquet             one row per camera timestamp (below)
  mav0/                      EuRoC MAV / ASL layout
    cam0/, cam1/             left and right camera of the front pair
    cam2/, cam3/             left and right camera of the rear pair, only in simulations with four videos
      data.mp4               lossless, all-keyframe H.264; the k-th frame is the k-th row of data.csv
      data.csv               timestamp [ns], frame name
      sensor.yaml            intrinsics, distortion, T_BS (camera to body), resolution, rate
    imu0/data.csv            gyro [rad/s] and accelerometer [m/s^2]; absent if has_raw_imu is false
    imu0/heading.csv         the IMU's own fused yaw [rad] and yaw rate [rad/s]
    imu0/sensor.yaml         noise densities, random walks, rate
    odometry0/data.csv       wheel odometry: x, y, yaw, vx, vy, omega (robot frame velocities)
    state_groundtruth_estimate0/data.csv   200 Hz pose, velocity and IMU biases
  imus/<device>/             the same three files as imu0, for each of 12 IMUs; heading.csv has the yaw only
  field.json                 AprilTag layout (WPILib AprilTagFieldLayout); absent without tags
  photonvision.json          cameras, lenses, tag size and family, seed
  sim/                       resolved scenario, what was drawn for this variation, camera poses, render manifest
    rear/                    the same for the rear pair, whose images were rendered separately; there, and in its
                             photonvision.json, cam0 and cam1 mean cam2 and cam3
```

### Columns of `frames.parquet`

| Column | Meaning |
|---|---|
| `timestamp_ns` | middle of the exposure |
| `cam0_frame`, `cam1_frame` | frame index in that camera's `data.mp4`; null where the camera dropped the frame |
| `gt_position`, `gt_quaternion_wxyz`, `gt_velocity` | body (IMU) pose and velocity in the field frame, interpolated from the 200 Hz ground truth |
| `cam0_position`, `cam0_quaternion_wxyz` (and `cam1_`) | exact camera pose, optical frame (z forward, x right, y down) |
| `cam2_…`, `cam3_…` | the same for the rear pair, only in simulations with four videos; null in rows without a rear image |
| `imu_t_ns`, `imu_gyro`, `imu_accel` | raw IMU samples after the previous row, up to this one |
| `heading_t_ns`, `heading_yaw`, `heading_yaw_rate` | fused heading samples, likewise |
| `odom_t_ns`, `odom_pose_xyyaw`, `odom_velocity` | wheel odometry samples, likewise |

The CSV files are the reference; the few samples after the last frame are only there.

## Conventions

- **Time:** integer nanoseconds on one clock for all sensors.
- **World frame:** the WPILib field frame (origin at the blue alliance wall corner, x toward red, z up), in meters.
- **Ground truth** is the pose of the body, which is the IMU. `T_BS` maps a sensor's frame to the body.
- **Calibration:** OpenCV pinhole, with the first pixel's center at (0, 0). `radial-tangential` may add
  `distortion_k3` and `distortion_rational` [k4, k5, k6]. The AprilTag library puts pixel centers at +0.5:
  subtract 0.5 from its corners before using these intrinsics.
- **The two cameras may differ** in resolution, lens and color (`matched_cameras` is false), as on robots that
  carry whatever cameras they have. Use each camera's own `sensor.yaml`.
- **Heading-only IMUs:** where `has_raw_imu` is false the simulated device (ADXRS450) has no 6-axis output.

## How it was made

Rendered with NVIDIA Isaac Sim (one negative-control scenario, with a rolling shutter, uses Blender) from FIRST's
field CAD. The trace scenarios' paths, and the driving of the other robots, replay motion from real match logs. IMU noise,
vibration, collisions and wheel slip were partly measured from such logs and partly assumed;
`sim/variation.json` marks each value as measured or assumed. The generator is part of photonvision-vio.

## Limits

- This is simulation. Check results on real recordings before trusting them on a robot.
- Venues, spectators, lighting levels and the mix of cameras are assumed, not measured.
- The other robots are there mainly to block and obscure AprilTags. Not all of their paths could actually be driven
  on the field, so don't use them as examples of real robot motion or strategy.
- Some AprilTags behind clear panels are missing from the images in {{ISSUES}} (`known_issue` in the index), so
  tag detection scores low there.
- Team numbers on the other robots' bumpers are random and don't refer to real teams.

## Changes

- **2027-01-01:** {{IMU_SIMS}} simulations got `imus/`, the readings of 12 IMUs each, with the accelerometer's shaking corrected for
  swerve drives ([details](#imu-readings)). Everything they had before is unchanged. The index has the new column `imus`.
- **2026-12-31:** {{FOUR}} simulations got a second stereo pair facing backwards (`cam2` and `cam3`), so they now have four
  videos each. Everything they had before is unchanged, except for new columns in their `frames.parquet`. The index has the
  new columns `videos`, `rear_paired_frames` and `rear_fps`; `size_mb` includes the new videos.
- **2026-12-30:** in 27 simulations (all of `auto_2022_rapidreact_tank` and `auto_2023_chargedup_tank`, and
  `teleop_2023_hard_cable_tank-v00` to `-v02`) the robot's heading jumped by up to 10° in one step at a stop, which the
  gyro did not show. The robot now turns that angle in place during the 0.3 to 0.4 s stop, and the IMU, odometry, ground
  truth and images agree. Only the images from the stop to 12 frames after it are new; all others are the same
  pixels. If you downloaded one of these before, download it again.

## Credits

- **Simulations:** FRC Team 4967, [That ONE Team](https://www.thatoneteam.org/).
- **Sponsor logos** on the robots are Team 4967's supporters from 2026. Thank you! The logos belong to their
  owners, and their appearance on a robot design doesn't mean its designer is connected to them.
- **Everybot** CAD (2022–2026): [FRC Team 118, the Robonauts](https://www.118everybot.org/).
- **KitBot** CAD (2024–2026): [FIRST](https://www.firstinspires.org/).
- **WCP Competitive Concept** CAD (2022–2025): [West Coast Products](https://wcproducts.com/).
- **Dozer**, FIRST's mascot robot: [model on Printables](https://www.printables.com/model/722092-dozer-first-robotics).
- **Field CAD:** FIRST. **AprilTag layouts:** [WPILib](https://github.com/wpilibsuite/allwpilib).
- **Match motion** came from logs shared by [FRC 1257](https://github.com/FRC1257/2024-Logs),
  [FRC 2204](https://github.com/frc2204/frc-2204-matches), [FRC 1741](https://github.com/RAR1741/RA24_LogFileArchive)
  and [FRC 3467](https://github.com/WHS-FRC-3467/logs-2026). The logs are not included here; the licenses
  of those that have one are in `licenses/`.

FIRST, the robot designers and the teams above did not make or endorse this dataset.

## License

GPL-3.0. The robot and field designs, logos and names shown in the images remain their owners'.

```bibtex
@misc{frc_vio_sim,
  title  = {FRC VIO sim: simulated FRC runs for visual-inertial odometry},
  author = "{FRC Team 4967, That ONE Team}",
  year   = {2026},
  url    = {https://huggingface.co/datasets/jnemecek/FRC-VIO-sim}
}
```
