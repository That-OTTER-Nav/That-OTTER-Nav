# devTools/datasets (development only)

Download, conversion and augmentation tooling for benchmark datasets.

- Datasets: EuRoC MAV, KITTI, TUM-VI (rooms), PennCOSYVIO converted and benchmarked. A-SVIO is a localization method, not a public dataset; AirMuseum needs an IEEE DataPort login (free account), so it is not fetched
- Common format: images + CSV IMU + CSV ground truth + calibration YAML, in the EuRoC/ASL layout: see [FORMAT.md](FORMAT.md)
- Augmentation: synthetic FRC IMU streams from ground truth, AprilTag insertion from ground truth
- [imu_models.py](imu_models.py): the FRC/FTC IMU presets of [vio-core/imu-presets.json](../../vio-core/imu-presets.json) and a simulator that draws the same stream as vio-core's C++ one for a given seed. Tests: `python -m pytest devTools/datasets`

Large datasets live outside the repo, in the folder `$VIO_DATA` names (here `F:\vio-data`). [fetch_datasets.py](fetch_datasets.py) downloads EuRoC (only each sequence's ASL zip, out of ETH's per-environment archives, CRC-checked), KITTI odometry, TUM-VI and PennCOSYVIO there, converting the last two into the EuRoC layout: `python devTools/datasets/fetch_datasets.py --root F:/vio-data euroc kitti tumvi penncosyvio`. [check_imu.py](check_imu.py) checks a EuRoC sequence's IMU against the raw Vicon/Leica tracker (rates, gaps, gyro and accelerometer fits, tracker clock offset). [run_sweep.py](run_sweep.py) runs `vioReplay` over every downloaded sequence (EuRoC, TUM-VI and PennCOSYVIO in modes a and b, with and without bundle adjustment; KITTI 00-10 with and without) and writes `results.md` and `results.json`. The `vioconv` converters below keep their data in `devTools/datasets/data/`, which is git-ignored.

## Converters (`vioconv`)

```powershell
pip install -e devTools/datasets                    # or into devTools/sim/.venv
python -m vioconv list                              # sources, sizes, licenses
python -m vioconv fetch euroc_vicon_room1           # 6.0 GB bundle -> data/euroc/<source>/raw, bundle deleted
python -m vioconv euroc all                         # -> data/converted/euroc_<seq>
```

- **EuRoC MAV.** ETH now serves EuRoC from its Research Collection, one zip per environment
  (Vicon Room 1: 6.0 GB, Machine Hall: 12.7 GB), license *In Copyright – Non-Commercial Use
  Permitted*. Each bundle holds every sequence as a ROS bag and as an ASL zip; `unpack` keeps
  only the ASL data. EuRoC is already the layout of [FORMAT.md](FORMAT.md), so `convert` checks
  the sequence (every listed image present, rates, ground-truth coverage), hard-links the files
  (no second copy) and adds `photonvision.json`: source, license, baseline, camera metadata
  (MT9V034, mono, linear: `gamma: 1.0`) and the checks' results.
- **Converted so far:** V1_01_easy (2912 stereo pairs, 146 s), V1_02_medium (1710, 85 s),
  V1_03_difficult (2149, 107 s): cameras 20 Hz, IMU 200 Hz, Vicon ground truth 200 Hz covering
  97–99% of frames.
- **TUM-VI** (CC BY 4.0, [vioconv/tumvi.py](vioconv/tumvi.py)). The six room sequences of the
  512x512 EuRoC export (1.4–1.8 GB each, md5-checked): the only ones with motion capture over the
  whole run. They come in the ASL layout without sensor.yaml files; conversion writes them from
  TUM's Kalibr camchain (equidistant fisheye, T_cam_imu inverted to T_BS) and imu_config.yaml, and
  copies mocap0 (already the IMU's pose) to state_groundtruth_estimate0. 111–144 s each, OptiTrack
  ~110 Hz covering 99–100% of frames. Images are 16-bit PNGs; the replay reads them as 8-bit.
- **PennCOSYVIO** ([vioconv/penncosyvio.py](vioconv/penncosyvio.py); no license stated, cite
  Pfrommer et al., ICRA 2017). The VI-sensor tar (10.5 GB, frames + imu.txt + ROS bags, from Penn),
  the Kalibr stereo calibration (project site) and the ground truth (GitHub); Penn lists no
  checksums, so the fetcher checks SHA-256 values of the first copies. Four sequences (as, af, bs,
  bf; 96–167 s), ground truth from AprilTags seen by a GoPro rig (~10 cm, 30 Hz). Conversion moves
  the ground truth from the rig body to the IMU with the site's extrinsics, and reorders imu.txt
  (accel first) into ASL order. Checked: the ground truth's rotation rate against the gyro gives
  zero lag, a 0.98 scale and IMU axes within ~1 deg of the extrinsics, and the VO's rotation rate
  matches the gyro at zero lag (correlation ≥ 0.99), so the nominal frame times (exactly 50 ms
  apart) are right. Against 30 Hz ground truth the replay's 5 ms matching scores about a third of
  the frames, spread over the whole run.
  The VI-sensor cameras also see the site's 36h11 tags: at least one in ~35% of frames, up to 5.
  With the tag map (not in the archives fetched), these could test tag fusion on real images.
- **Tags in EuRoC.** `frcsim augment tags data/converted/euroc_V1_01_easy DST --layout auto
  --occlusion` places AprilTags on the room's real flat surfaces from stereo and inserts them with
  ground-truth poses (see `devTools/sim/README.md`, *Tags in real datasets*). On V1_01_easy
  (12 min): 8 tags on the room's walls, mats and boxes, drawn into 5631 of 5824 images; the stock
  detector finds them at 0.15 px mean corner error against the ground truth, missing 2–3 of 76
  decodable views.
- **How well tags stick to the real scene.** A tag is drawn from the ground-truth pose, so any
  ground-truth error makes it slide against the real surface. Measured by tracking real features
  around each tag and comparing with the motion the ground truth predicts for the tag's plane:
  0.25 px median over 50 ms, 1.2 px over 250 ms, 3.8 px over 1 s (about 1–2 cm at room
  distances). The same measurement on simulated data with exact poses gives 0.05–0.15 px. Shifting
  the ground-truth clock makes it worse in both directions (minimum at 0 ms), so this is EuRoC's
  pose error, not a time offset: no visible jitter, but tags and the real features disagree by up
  to ~1–2 cm over a second.
- **Limits.** A surface only a few cm in front of a tag (a board leaning on the mats it is
  mounted on) doesn't hide it: the occlusion margin (5 cm + 3%) is set so stereo noise doesn't hide
  visible tags.

## FRC robot logs (`.wpilog`)

Public match logs give real FRC motion, IMU and odometry for learning parameters (IMU noise,
vibration, wheel slip, teleop motion statistics) and for replaying traces in the simulator.

**License rule.** Only logs with an explicit license are ever committed to this repository, as
examples. Unlicensed logs are used locally only, to learn parameters, and never redistributed.

**Storage.** The collections are cloned outside the repository, under `$FRC_LOG_ROOT` (default
`D:/frc-log-collection`), in `licensed/` and `local/` by that rule; results go to `<root>/results/`.
The registry is `vioconv/frclogs.py`:

    git clone --depth 1 https://github.com/<owner>/<repo> D:/frc-log-collection/licensed/<owner>_<repo>
    python -m vioconv frclogs            # collections, license, device, logs on disk
    python -m vioconv imu all            # IMU characterization -> results/imu_<name>.json

`vioconv/wpilog.py` reads `.wpilog` and `.wpilog.gz` (AdvantageKit and NetworkTables captures,
WPILib structs decoded); `frclogs.channels()` gives each log's enabled/auto state, yaw (the 250 Hz
odometry queue when logged), pitch, roll, accelerometer and pose in SI units.

### IMU characterization (Phase 4 step 3)

`vioconv/imuchar.py` finds stretches where the robot sits still (disabled, yaw and accelerometer
quiet, 20 s or more) and fits heading drift, quantization, the yaw-rate Allan deviation (angle
random walk N, rate random walk K) and accelerometer noise; it also measures how often the device
delivers a fresh value and the in-band vibration while driving. Results (2026-12-22):

| Device (team, season) | Logs | Still | Yaw step | Fresh rate | Drift while still, RMS | ARW N (rad/s/√Hz) |
|---|---|---|---|---|---|---|
| navX-MXP (1257 2024) | 155 | 4.1 h | 0.01° | 61 Hz | 0.0027°/s | 9.9e-5 |
| navX-MXP (1741 2024, 2023) | 147 | 10.9 h | 0.01° | (50 Hz log) | 0.0014, 0.0009°/s | 5.8e-5, 4.9e-5 |
| navX-MXP, inferred (StuyPulse 2024) | 16 | 0.8 h | 0.01° | (50 Hz log) | 0.0010°/s | 5.0e-5 |
| ADIS16470 (2204 2024) | 19 | 0.55 h | 5.7e-5° | (50 Hz log) | 0.023°/s, mean +0.021 | 7.5e-5 |
| Pigeon 2 (3467 2026) | 56 | 4.3 h | 0.00275° | 200 Hz | 0.0013°/s | 4.5e-5 |
| Pigeon 2 (2151 2026) | 7 | 0.4 h | 0.00275° | 200 Hz | 0.014°/s | 8.8e-5 |

- Devices were identified from each team's robot code (navX for StuyPulse is inferred from the
  0.01° yaw step and drift behavior). The navX and Pigeon 2 re-zero their bias when still, so
  their still drift and long-τ terms are lower bounds; the ADIS16470 (WPILib's integrated yaw)
  does not, and drifts with a consistent sign after its 4 s startup calibration.
- Accelerometers are leveled first: the mean reading while still gives the mount rotation
  (gravity should read +9.81 m/s² on level z), and readings are rotated as if mounted level.
  3467's Pigeon 2 mounts tilt 1.1° (median, up to 3.0°; only X/Y logged, so z is taken as the
  rest of g). StuyPulse's three axes average ~0.01 m/s² at rest: gravity is already removed
  (navX world-frame linear acceleration, leveled by the navX), so those are used as logged.
- Pigeon 2 (3467) velocity random walk 1.25e-3 m/s²/√Hz (still std 0.010–0.012 m/s² at 50 Hz). While driving, the 2–25 Hz band carries ~3.1 m/s² RMS per horizontal axis (3467
  and StuyPulse) and ~6.4 m/s² vertical (StuyPulse only), spread evenly over 4–22 Hz.
- The shaking does not grow with speed. Above 4 Hz, over half a second, per horizontal axis, median in m/s² (3467, 40 logs,
  Pigeon 2 / StuyPulse, 15 logs, navX): 1.0 / 0.6 at rest, 2.0 / 1.9 at 0.1 to 1 m/s, 2.2 / 2.2 at 1 to 2, 2.1 / 2.1 at 2 to 3,
  2.0 / 2.1 at 3 to 4. The renders' motion has it grow with speed (1.0 at 0.1 to 1 m/s, 5.4 at 3 to 4, as a Pigeon 2 reads it), so
  `frcsim/imudevices.py` gives the accelerometer of a swerve drive the measured level instead: 1.0 at rest, then 1.6, 1.9, 2.1 and 2.9.
  Above 3 m/s it is still too high. No log of a tank drive has an accelerometer, so those are unchanged.
- What the simulator took from this: `pigeon2`, `navx_mxp` and `adis16470` in
  `devTools/sim/frcsim/imu_presets.yaml` (each lists its sources), heading quantization
  (`heading_lsb_deg`), and the swerve 4–22 Hz vibration band in `frcsim/disturbances.py`.
- Logs record what reaches the roboRIO (mostly fused yaw at 50–250 Hz, after the device's own
  filtering), so short-τ values describe the device as FRC robots use it.

### Gyro yaw error in matches

`python -m vioconv gyroyaw` (`vioconv/gyroyaw.py`, writes `results/gyro_yaw.json`) compares gyro
yaw with AprilTag yaw through whole matches: 53 of 3467's (Pigeon 2, 2026) and 13 of 2204's
(ADIS16470, 2024). It uses frames where the robot barely turns, takes medians over 5 s, and fits
drift and scale together, because a scale error looks like drift when a robot turns mostly one way.

| | Drift while playing, median / p90 | Scale error, median / p90 | Start to end of match, median / max |
|---|---|---|---|
| Pigeon 2, 34 matches | 0.009 / 0.023 deg/s | 0.15 / 0.26 % | 1.4 / 7.3 deg |
| Pigeon 2, 19 matches with the scale off | 0.006 / 0.019 deg/s | 1.02 / 1.13 % | 7.7 / 29 deg |
| ADIS16470, 13 matches | 0.080 / 0.115 deg/s | 0.18 / 0.59 % (6) | 9.2 / 14.8 deg |

- The 19 matches are nearly all from one event (April 4-5); by the next one the error was gone.
  Turning a robot ten times and reading the gyro shows a scale error directly.
- Hits leave no measurable yaw step: 0.97 deg RMS across 152 of them, 0.96 deg at quiet moments.
  The logged acceleration never exceeds 2.8 g, so harder hits may not show at full strength.
- navX: no usable tag poses in its logs, so not measured while playing.
- Drift while playing is well above drift while still (previous table), which the devices zero.

### Wheel odometry drift in matches

`python -m vioconv wheelslip` (`vioconv/wheelslip.py`, writes `results/wheel_slip.json`) compares
the displacement the wheels report over 5, 10 and 20 s with the AprilTags' displacement, after
turning the odometry into the field frame. Two swerve teams have usable logs.

| 10 s windows, robot moving | Distance, median | Error, median / p90 | Share of distance, median |
|---|---|---|---|
| 2204, 2024, flat field, 17 matches | 7.2 m | 0.39 / 2.08 m | 5.6 % |
| 3467, 2026, field with bumps, 53 matches | 16.0 m | 1.52 / 3.93 m | 9.8 % |

- Windows with the robot nearly still differ by about 1 cm, so tag noise isn't the cause. Tags on a
  moving robot are 10-30 cm off, mostly from time stamps, which matters for the 5 s figures.
- Two robots, one per field: robot and field can't be told apart. No tank robot was measured.
- `frcsim/odometry.py` `SLIP` holds a slip model fitted to these figures; the simulation benchmark
  uses it. The simulator's own default drifts 2.3 %, two to four times too little.

### Driving statistics and traces

`vioconv/motionstats.py` measures speed, profile acceleration (0.5 s window, because logged
timestamps jitter by milliseconds) and yaw rate from the pose while enabled. Teleop while moving,
2024 swerve:

| Team | Teleop | Stopped | Speed p50/p90/p99 (m/s) | Accel p90 (m/s²) | Yaw rate p90/p99 (rad/s) |
|---|---|---|---|---|---|
| 1257 | 2.8 h | 57% | 0.96 / 3.00 / (6.3, pose jumps) | 7.1 | 1.36 / 4.26 |
| 2204 | 0.7 h | 43% | 1.46 / 3.37 / 3.97 | 7.9 | 1.53 / 4.27 |
| 1741 | 2.1 h | 46% | 1.38 / 3.53 / 4.27 | 8.2 | 1.47 / 4.39 |

The scripted-motion defaults in `frcsim/scenario.py` (3.4 m/s, 7.5 m/s²) come from these.
`export_trace` cuts a match window into the simulator's trace CSV, with vision corrections spread
over 0.7 s so the trace is smooth and stays in field coordinates. Committed traces (both MIT, with
the license files in `devTools/sim/scenarios/traces/licenses/`): 2204 2024 CADA qualification 59
teleop, and 1741 2024 Columbus qualification 57 autonomous. Replay real traces with `smooth_s: 0.5`:
finer smoothing turns logging jitter into acceleration several times what real IMUs measure.

Found by GitHub repository, code and file-tree searches (2026-12-22). Logs and sizes count
`.wpilog`/`.wpilog.gz` files; signals were checked in the first 2.5 MB of one log per repository,
and names can change between logs within a season.

| Repository | Season(s) | Logs | Size | License | Use | Signals (sampled log) |
|---|---|---|---|---|---|---|
| [FRC1257/2024-Logs](https://github.com/FRC1257/2024-Logs) | 2024 | 158 | 1.7 GB | Unlicense | example-eligible | AdvantageKit: pose, 3-axis gyro with yaw rate, high-rate swerve odometry, vision poses |
| [frc2204/frc-2204-matches](https://github.com/frc2204/frc-2204-matches) | 2024 | 19 | 0.4 GB | MIT | example-eligible | AdvantageKit: as 1257, plus AprilTag poses with tag IDs |
| [RAR1741/RA24_LogFileArchive](https://github.com/RAR1741/RA24_LogFileArchive) | 2024 | 113 | 1.1 GB | MIT | example-eligible | AdvantageKit: swerve pose, gyro yaw/pitch, per-module drive/turn position, Limelight poses |
| [RAR1741/RA23_LogFileArchive](https://github.com/RAR1741/RA23_LogFileArchive) | 2023 | 140 | 0.8 GB | BSD-3-Clause | example-eligible | NT capture: pose (double[]), gyro angle, module target velocities only |
| [Greater-Rochester-Robotics/RobotLogs](https://github.com/Greater-Rochester-Robotics/RobotLogs) | to 2026 | 185 | 8.1 GB | none | local learning only | CTRE swerve telemetry: pose, odometry pose, Canandgyro IMU struct, PhotonVision |
| [StuyPulse/2023-robot-logs](https://github.com/StuyPulse/2023-robot-logs) | 2023 | 68 | 1.7 GB | none | local learning only | Odometry and estimator poses, gyro angle/pitch/roll, accelerations (G) |
| [StuyPulse/2024-robot-logs](https://github.com/StuyPulse/2024-robot-logs) | 2024 | 16 | 0.6 GB | none | local learning only | Odometry pose, gyro angle/pitch/roll, accelerations (G), module states, camera poses |
| [SalemRobotics/logs-2026](https://github.com/SalemRobotics/logs-2026) | 2026 | 67 | 0.7 GB | none | local learning only | Pose, heading, module states and positions, 3-camera AprilTag estimates |
| [WHS-FRC-3467/logs-2026](https://github.com/WHS-FRC-3467/logs-2026) | 2026 | 58 | 1.1 GB (gz) | none | local learning only | AdvantageKit: full IMU incl. accelerations, high-rate module odometry, vision |
| [benjamin91390275-byte/FRC2026Logs](https://github.com/benjamin91390275-byte/FRC2026Logs) | 2026 | 51 | 0.1 GB | none | local learning only | AdvantageKit: holonomic pose; few drivetrain signals |
| [TheTriSonics/Rebuilt2026-wpilogs](https://github.com/TheTriSonics/Rebuilt2026-wpilogs) | 2026 | 29 | 0.7 GB | none | local learning only | Fused pose, heading, module states, PhotonVision raw results and intrinsics |
| [MARSProgramming/RobotLogs2025](https://github.com/MARSProgramming/RobotLogs2025) | 2025 | 15 | 0.7 GB | none | local learning only | Swerve pose and states, PhotonVision results with tag corners and intrinsics; no gyro |
| [Team-2151-Progrraming-Room/Logs-2026-2027-Robot](https://github.com/Team-2151-Progrraming-Room/Logs-2026-2027-Robot) | 2026 | 7 | 0.2 GB | none | local learning only | AdvantageKit: odometry pose, yaw and yaw rate, high-rate module odometry with timestamps |
| [RAR1741/RA25_LogFileArchive](https://github.com/RAR1741/RA25_LogFileArchive) | 2025 | 1748 | Git LFS | none | local learning only | Not sampled: stored in Git LFS (pointer files in the tree) |

Also seen with fewer or LFS-only logs: yooperdude/2026-MICMP-Logs and FRCTeam3255/2025_Robot_Logs
(Git LFS), and robot-code repositories with a handful of logs. GitHub's code search indexes `.wpilog`
files in only three repositories, so most of these were found through repository search and
checked by listing their file trees.

### Trace pool for the simulator library

`python -m vioconv tracepool --out D:/frc-sim-library/traces --lengths 7 9 11 15 17 32` reads every
log of the explicitly licensed collections, records each enabled period's speed, acceleration and
yaw-rate 95th percentiles (what scripted paths in the simulator's library variations draw their
limits from), and cuts up to three on-field windows per period and length (pose a half frame
inside the field, at most 0.3 vision jumps per second). Windows where the robot barely moves are
kept and their distance recorded: the simulator's ego robot uses driving windows only (at least
0.5 m/s on average), the other robots all of them, since many robots sit still in auto. Each
window is exported like the scenario traces, with its source log and license in the header and
the license files in `licenses/`. Index: `index.json`. From 268 licensed logs: 340 enabled
periods, 724 windows (33-100 per auto length, 62-99 per teleop length).

`--season 2026` instead cuts 19 s windows of match play on the 2026 field from the WHS-FRC-3467 logs
into `index_2026.json`: over a bump one to four times, not through a trench, and with at most 12 % of
the driving retraced. Those logs carry no license, so the traces are for local use only.
