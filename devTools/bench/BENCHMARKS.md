# Benchmarks: vio-core against published VIO results (2026-12-25)

With its default settings, our stereo VIO averages **0.055 m** ATE on EuRoC's eight Machine Hall
and Vicon Room 1 sequences; ORB-SLAM3 stereo-inertial averages 0.039 m and BASALT
0.058 m. On TUM-VI's rooms most of our gain comes from recognising places seen
before: 0.020 m with it and 0.058 m without, against 0.063 m for OKVIS and 0.010 m for
ORB-SLAM3.

ATE is the RMS position error in metres after an SE(3) alignment (rotation and translation, no
scale); lower is better. Our numbers are one run each, on a desktop. Published numbers are as the
cited papers report them. The data, with the source of every figure, is in
[odometry.csv](benchmarks/odometry.csv) and [tags.csv](benchmarks/tags.csv). Accuracy and cost of
each option: [ABLATION.md](ABLATION.md). Running the tag baselines on another computer:
[README.md](README.md#re-running-the-tag-baselines-on-another-computer).

Our rows start without any ground truth and use only readings that have already arrived, as on a
robot. "Ours, previous settings" is the exception: `--baseline`, started at the ground-truth pose and
velocity, measured before the filter fixes of 2026-12-25. What changed in the filter and why:
[vio-methods.pdf](../../vio-core/docs/vio-methods.pdf).

## EuRoC MAV

A drone in a machine hall (MH) and two Vicon rooms (V1, V2). Over all 11 sequences we average
0.103 m against 0.035 m for ORB-SLAM3; most of that gap is V2_03, a dark and violent flight whose
result is erratic (0.83 m and 0.49 m from two nearly identical builds). A
dash is a sequence the system failed or didn't report.

| System | Loop closure | Mean, MH + V1 | Mean, all 11 | MH_01 | MH_02 | MH_03 | MH_04 | MH_05 | V1_01 | V1_02 | V1_03 | V2_01 | V2_02 | V2_03 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Ours (VIO) | place recognition | 0.055 | 0.103 | 0.064 | 0.095 | 0.043 | 0.046 | 0.079 | 0.042 | 0.029 | 0.045 | 0.127 | 0.074 | 0.491 |
| Ours (VIO), no place recognition | no | 0.061 | 0.110 | 0.060 | 0.036 | 0.066 | 0.072 | 0.115 | 0.047 | 0.046 | 0.047 | 0.048 | 0.082 | 0.588 |
| Ours, previous settings (VIO) | no | 0.081 | 0.685 | 0.088 | 0.044 | 0.077 | 0.104 | 0.136 | 0.048 | 0.042 | 0.111 | 2.026 | 0.526 | 4.332 |
| Ours (VO) | place recognition | 0.116 | 0.725 | 0.049 | 0.076 | 0.048 | 0.198 | 0.131 | 0.053 | 0.116 | 0.255 | 0.139 | 0.147 | 6.758 |
| ORB-SLAM3 (stereo-inertial) | yes | 0.039 | 0.035 | 0.036 | 0.033 | 0.035 | 0.051 | 0.082 | 0.038 | 0.014 | 0.024 | 0.032 | 0.014 | 0.024 |
| ORB-SLAM3 (stereo) | yes | 0.041 | 0.084 | 0.029 | 0.019 | 0.024 | 0.085 | 0.052 | 0.035 | 0.025 | 0.061 | 0.041 | 0.028 | 0.521 |
| BASALT (stereo-inertial) | no | 0.058 | – | 0.080 | 0.060 | 0.050 | 0.100 | 0.080 | 0.040 | 0.020 | 0.030 | 0.030 | 0.020 | – |
| SVO (stereo) | no | 0.103 | 0.159 | 0.040 | 0.070 | 0.270 | 0.170 | 0.120 | 0.040 | 0.040 | 0.070 | 0.050 | 0.090 | 0.790 |
| VINS-Mono (mono-inertial) | yes | 0.103 | 0.110 | 0.084 | 0.105 | 0.074 | 0.122 | 0.147 | 0.047 | 0.066 | 0.180 | 0.056 | 0.090 | 0.244 |
| Kimera (stereo-inertial) | unknown | 0.119 | 0.119 | 0.080 | 0.090 | 0.110 | 0.150 | 0.240 | 0.050 | 0.110 | 0.120 | 0.070 | 0.100 | 0.190 |
| VINS-Fusion (stereo-inertial) | unknown | 0.158 | 0.138 | 0.166 | 0.152 | 0.125 | 0.280 | 0.284 | 0.076 | 0.069 | 0.114 | 0.066 | 0.091 | 0.096 |
| OKVIS (mono-inertial) | no | 0.245 | 0.231 | 0.160 | 0.220 | 0.240 | 0.340 | 0.470 | 0.090 | 0.200 | 0.240 | 0.130 | 0.160 | 0.290 |
| ROVIO (mono-inertial) | no | 0.258 | 0.224 | 0.210 | 0.250 | 0.250 | 0.490 | 0.520 | 0.100 | 0.100 | 0.140 | 0.120 | 0.140 | 0.140 |
| MSCKF (mono-inertial) | no | 0.395 | 0.414 | 0.420 | 0.450 | 0.230 | 0.370 | 0.480 | 0.340 | 0.200 | 0.670 | 0.100 | 0.160 | 1.130 |

## TUM-VI rooms

A hand-held fisheye stereo rig. Each sequence keeps returning to the same small room, which is where
place recognition helps most.

| System | Loop closure | Mean | room1 | room2 | room3 | room4 | room5 | room6 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Ours (VIO) | place recognition | 0.020 | 0.015 | 0.014 | 0.012 | 0.043 | 0.025 | 0.012 |
| Ours (VIO), no place recognition | no | 0.058 | 0.066 | 0.073 | 0.053 | 0.026 | 0.062 | 0.068 |
| Ours, previous settings (VIO) | no | 0.175 | 0.245 | 0.145 | 0.116 | 0.143 | 0.274 | 0.131 |
| Ours (VO) | place recognition | 0.703 | 1.241 | 0.150 | 0.349 | 0.270 | 2.179 | 0.029 |
| ORB-SLAM3 (stereo-inertial) | yes | 0.010 | 0.010 | 0.010 | 0.010 | 0.010 | 0.010 | 0.010 |
| ORB-SLAM3 (mono-inertial) | yes | 0.018 | 0.010 | 0.020 | 0.040 | 0.010 | 0.020 | 0.010 |
| OKVIS (mono-inertial) | no | 0.063 | 0.060 | 0.110 | 0.070 | 0.030 | 0.070 | 0.040 |
| BASALT (stereo-inertial) | no | 0.082 | 0.090 | 0.070 | 0.130 | 0.050 | 0.130 | 0.020 |
| VINS-Mono (mono-inertial) | yes | 0.095 | 0.070 | 0.070 | 0.110 | 0.040 | 0.200 | 0.080 |
| ROVIO (mono-inertial) | no | 0.150 | 0.160 | 0.330 | 0.150 | 0.090 | 0.120 | 0.050 |

## PennCOSYVIO

A hand-held rig walking about 150 m from outdoors into a glass-walled building. We found no published
per-sequence results for its stereo sensor. The only outside number is Google Tango's VIO on `af`, a
different device with a rolling-shutter camera. Ground truth is accurate to about 10 cm. The walks
rarely return to a place, so place recognition makes little difference, and VO alone drifts by metres.

Without tags, VIO on `bs` got worse with the filter fixes (0.76 to 1.92 m). The earlier run levelled
itself with accelerometer readings from after its start, which a robot can't have.

| System | Mean | as | af | bs | bf |
|---|---:|---:|---:|---:|---:|
| Ours (VIO) + AprilTag map | 0.139 | 0.110 | 0.133 | 0.107 | 0.206 |
| Ours (VO) + AprilTag map | 0.297 | 0.145 | 0.213 | 0.167 | 0.664 |
| Ours, previous settings (VIO) | 0.641 | 0.695 | 0.563 | 0.768 | 0.538 |
| Ours (VIO) | 0.950 | 0.666 | 0.548 | 1.922 | 0.665 |
| Ours (VIO), no place recognition | 0.966 | 0.634 | 0.575 | 2.028 | 0.628 |
| Ours (VO) | 3.769 | 1.961 | 4.169 | 3.312 | 5.633 |
| Google Tango (proprietary VIO) | – | – | 2.497 | – | – |

The AprilTag rows use the site's surveyed tag map, so they are localization rather than odometry.
They start without a field position and are scored from the first tag, 0.6 to 5 s in. An earlier
version of this table (0.250 m with VIO, 0.361 m with VO) started at the ground-truth pose.

These rows include the place-recognition fix described under
[Simulated FRC matches](#simulated-frc-matches). That fault never occurred here: every run gets its
first fix at the same moment with and without the fix. The figures still moved (VIO mean 0.148 to
0.139 m, VO 0.277 to 0.297 m) because the map now starts at the first fix, which slightly changes the
learned stereo alignment. Starting it 1, 3 or 6 frames later still moves `bf` between 0.205 and
0.212 m with VIO and between 0.589 and 0.664 m with VO, so small differences here mean little.

With VIO, a lone tag whose pose is ambiguous corrects only the position, with the rotation from the
gyro. Dropping those tags instead (`--tag-gyro-yaw 0`) averages 0.243 m. Each tag is also allowed to
be 1 cm and 1° out of place; assuming a perfect map (`--tag-sigma 0,0`) averages 0.269 m. Both
defaults were chosen on data that includes these sequences, so the gains still need confirming on
other footage.

## AprilTag detection: PhotonVision and NAPA

Every image of all four PennCOSYVIO sequences and three EuRoC sequences (MH_04, V1_01, V1_03), both
cameras. No detector reported an ID that isn't on the map.

**PennCOSYVIO, real tags.** PhotonVision's default finds 60.4 % of the confirmed tag views, NAPA
75.1 %, or 89.6 % with its fine search, in a small fraction of the time.

| Detector | Tag views found | Recall | Edge error (mm) | ms per image |
|---|---:|---:|---:|---:|
| PhotonVision default | 9,760 | 60.4 % | 6.8 | 10.69 |
| PhotonVision, no margin filter | 11,020 | 68.2 % | 6.8 | 10.69 |
| PhotonVision, decimate 2 | 6,149 | 37.9 % | 6.4 | 3.01 |
| NAPA default | 12,130 | 75.1 % | 4.9 | 0.20 |
| NAPA fine search | 14,448 | 89.6 % | 5.3 | 0.26 |
| NAPA edge fit | 12,130 | 75.1 % | 4.6 | 0.21 |

**EuRoC, tags drawn in.** NAPA finds fewer tags than PhotonVision but places their corners more
accurately.

| Detector | Tag views found | Corner error (px) | Edge error (mm) |
|---|---:|---:|---:|
| PhotonVision default | 19,011 | 0.127 | 4.1 |
| PhotonVision, no margin filter | 19,014 | 0.127 | 4.1 |
| PhotonVision, decimate 2 | 13,593 | 0.121 | 3.9 |
| NAPA default | 17,038 | 0.086 | 1.9 |
| NAPA fine search | 17,694 | 0.087 | 2.0 |
| NAPA edge fit | 17,038 | 0.090 | 2.1 |

- A tag view is one tag in one image. It is confirmed when any detector found it within 40 px of
  where the tag map puts it, so recall is relative: tags that every detector missed aren't counted.
- Errors are the mean over sequences of each sequence's median. Edge error triangulates a tag's
  corners from both cameras and compares its sides with the real size, on tags that PhotonVision's
  default also found, within 4 m.
- Times are medians on one desktop thread with nothing else running: compare detectors with them,
  not boards.
- "No margin filter" drops PhotonVision's decision-margin cutoff of 35.

## Gyro yaw and AprilTags

Teams trust their gyro to hold yaw through a match. Should a tag pose take its yaw from the gyro?
**Yes for a wheel-odometry estimator, if the tags may correct the gyro.** With the wheel slip seen in
real matches, that cuts its error by about a quarter. (Not tested for VIO, whose default takes the
gyro's yaw only for lone ambiguous tags.)

**How wrong gyros get in real matches**, against AprilTags in 66 logged matches
(`python -m vioconv gyroyaw`, [method](../datasets/README.md#gyro-yaw-error-in-matches)):

| Yaw error | Matches | Median | 90th percentile |
|---|---:|---:|---:|
| Pigeon 2, drift while playing (deg/s) | 34 | 0.009 | 0.023 |
| Pigeon 2, scale error (% of the angle turned) | 31 | 0.15 | 0.26 |
| Pigeon 2 with its scale off, one event (%) | 19 | 1.02 | 1.13 |
| ADIS16470, drift while playing (deg/s) | 13 | 0.080 | 0.115 |
| Start heading against the tags (deg) | 8 | about 1 | about 2.5 |

**What each rule does to wheels + gyro + tags** (`python -m pvbench.yawtrust`), 118 simulations:
median (90th percentile) horizontal RMS error in cm. Data: `benchmarks/simulation_yaw_rules.csv`.

| Gyro | PnP yaw always | Gyro yaw always | Gyro yaw, corrected by tags | Gyro yaw as fallback |
|---|---:|---:|---:|---:|
| Perfect | 22.3 (80.6) | 15.0 (60.8) | 15.0 (60.8) | 16.2 (63.0) |
| Pigeon 2, typical | 22.5 (79.1) | 17.7 (58.4) | 16.0 (62.0) | 16.6 (65.8) |
| Pigeon 2, 90th percentile | 22.8 (76.1) | 27.8 (61.9) | 15.8 (63.5) | 16.7 (66.3) |
| Pigeon 2 with its scale off | 22.7 (78.7) | 21.0 (62.9) | 17.1 (59.1) | 18.3 (66.6) |
| ADIS16470, typical | 22.5 (78.3) | 21.5 (60.7) | 16.0 (62.2) | 16.8 (66.8) |

- **Corrected by tags:** the yaw offset moves only when a second of accurate tag views agrees that
  it is off by more than 1 deg (`tagfusion.YawTrust`), so one bad frame can't turn the robot.
- **Fallback:** frames whose tags pin yaw to better than 1 deg keep their own pose. The others, far
  tags and lone tags with two possible poses, take the corrected gyro yaw and give only a position.
  This rule was chosen after seeing results on the first round of simulations.
- An earlier version of this table, with too little wheel slip, favored the tags' own yaw. The answer
  depends on how much the wheels slip.
- The start heading matters most and is the least certain figure: few clean samples, and it
  includes camera mounting error. The table uses 1 deg, and 2.5 deg for the 90th percentile.

## Simulated FRC matches

130 rendered autonomous and teleop runs (`devTools/sim`, library v3), each with one FRC IMU simulated
from its motion, vibration and collisions. Ten are hard matches: opponents ram the robot 3 to 8 times,
spinning it or lifting its wheels, and the 2026 ones also drive over the bumps. 18 runs drew a
gyro-only IMU (ADXRS450), which leaves 112 for VIO; 101 of those also have a tag map. Data:
`benchmarks/simulation.csv`, and `benchmarks/simulation_devices.csv` for every IMU model on every run.

Our rows were measured again on 2026-12-30, after 27 drives were repaired and with a new error between the
two cameras (see "Sensor errors" below), so they do not compare with earlier figures. In
`simulation.csv` the column `round` tells the two apart.

**Gyro + tags, with and without VIO**, 101 runs. Horizontal RMS error in the field frame, from the
moment VIO gets its first tag fix (0.2 s in the median, 11.5 s at most). VIO starts without knowing
where it is; the other rows start at the true position with a 1.5 deg (1 sigma) heading error.

| System | Median (m) | 90th percentile (m) | Runs over 1 m | First row better in | Median, 10 hard runs (m) |
|---|---:|---:|---:|---:|---:|
| Gyro + tags + VIO, default settings | 0.023 | 0.070 | 0 | | 0.044 |
| Gyro + tags + VIO, both corrections off | 0.033 | 0.098 | 0 | 87 | 0.100 |
| Gyro + tags + VIO, both corrections off, ambiguous lone tags dropped | 0.035 | 0.097 | 0 | 86 | 0.097 |
| Gyro + tags, accelerometer between fixes | 0.063 | 0.767 | 9 | 89 | 0.163 |
| Gyro + tags + wheels, gyro yaw as fallback | 0.155 | 0.646 | 4 | 95 | 0.228 |
| Gyro + tags + wheels | 0.211 | 0.886 | 8 | 97 | 0.343 |
| Gyro + tags, position held between fixes | 0.296 | 1.130 | 14 | 100 | 0.360 |
| Wheels + gyro, no tags | 0.782 | 2.047 | 40 | 97 | 1.705 |

"Default settings" is our VIO as it runs on a robot, with its two corrections on: Refine Stereo
Calibration (`--vo disparity_autocal=1`), which learns the error left between the cameras while driving,
and Accelerometer Noise (`--fusion accel_inflation=10`), which trusts the accelerometer less. `vioReplay`
leaves both off unless named, so that earlier results can be repeated. They were
chosen on 18 of these drives. On the others the results are close: 0.023 m and 0.073 m with tags (83
runs), 0.043 m and 0.126 m without (94 runs). Every row here has full-size images and all results on
time; how a slower device does is in [ABLATION.md](ABLATION.md).

The first round, of 2026-12-25, exposed a fault in the replay of da5dbc2b: with no tag in the first 5 s, recognizing a
familiar view marked the filter as placed on the field, up to 16 m from its true position. As shipped,
that lost 3 runs and gave a 90th percentile of 0.175 m, with the same median. Only a tag now places the
filter (`ReplayTest.OnlyATagPlacesTheRobotOnTheField`). The run then still over 1 m, `auto_trace_2024/v00` (0.35 m now),
first sees tags 11 s in, from about 10 m away. A robot's code would know where it starts. Told its pose
before the first frame (`vioReplay --placed-start M,YAW_DEG`), VIO + tags got on that run in the first round:

| Error of the told pose | Error on the field, RMSE (m) |
|---|---:|
| not told | 2.571 |
| none | 0.053 |
| 5 cm, +1.5° / -1.5° | 0.078 / 0.064 |
| 20 cm, 3° (more than the 5 cm and 2° it claims) | 0.203 |

**VIO without tags**, 112 runs. ATE after SE(3) alignment. A run is lost when the error passes 1 m or
less than half of it is tracked, and counts as worst in the median and percentile:

| System | Median (m) | 90th percentile (m) | Runs lost | Lost, 10 hard runs |
|---|---:|---:|---:|---:|
| Ours (VIO), default settings | 0.037 | 0.126 | 1 | 0 |
| Ours (VIO), both corrections and place recognition off | 0.075 | 0.258 | 1 | 0 |
| Ours (VIO), both corrections off | 0.076 | 0.264 | 1 | 0 |
| Ours (VO) | 0.099 | 0.649 | 9 | 2 |

"Ours (VO)" ran without Refine Stereo Calibration, so compare it with the rows with both corrections off.

**The other systems** have run only on the first round of 2026-12-25, which had larger errors between
the cameras and the 27 faulty drives. Compare them with our row of that round only:

| System, first round | Median (m) | 90th percentile (m) | Runs lost | Lost, 10 hard runs |
|---|---:|---:|---:|---:|
| ORB-SLAM3 (stereo-inertial) | 0.067 | lost | 31 | 4 |
| BASALT (stereo-inertial) | 0.083 | 0.237 | 0 | 0 |
| Ours (VIO), both corrections off | 0.089 | 0.275 | 1 | 0 |
| OpenVINS, starting on its own | 0.094 | lost | 25 | 5 |
| OpenVINS, started at the true state | 0.170 | lost | 35 | 7 |

- **Sensor errors: partly assumed.** Every system gets a camera calibration that is off by 0.03 deg
  between the cameras, 0.05 % in focal length and 0.3 px in the image center (1 sigma). That size is
  assumed, and it decides whether VO or VIO comes out ahead: with a perfect calibration VO won. On top
  of that the two cameras together are off sideways, which makes distances too long or too short, by
  0.5 px, give or take 0.25 (`PAIR_ERROR_PX` in `pvbench/simlib.py`). In the first round that was
  often near 0 and in one drive in ten more than 1.1 px (up to 2.3). Wheel slip is fitted to match logs
  of two swerve robots and applied to tank drives as well.
- **Hard runs: contact is modeled, not measured.** When and how fast opponents hit, the robot's center
  of mass height (0.35 m) and how fast a spin dies out are assumptions.
- **Runs used.** Match windows from logs that start or stop the robot in an instant are scored without
  those half seconds.
- **Other systems.** One run each of ORB-SLAM3 4452a3c, BASALT 0f3b2b5 and OpenVINS 6948812 on the
  same rectified images and IMU data, with their EuRoC settings and the same 10 times IMU noise as
  ours, not tuned for FRC. ORB-SLAM3 ran at 30 fps and is scored on its final, refined trajectory;
  it loses 9 of 10 runs of the 2022 autonomous and 10 of 11 of the 2026 tower. OpenVINS starting on
  its own is scored from when it starts, so its row covers less of each run.

## VECtor: a cart and a scooter, never tuned on

Every other recording here was looked at while our VIO was developed. Five recordings of
[VECtor](https://star-datasets.github.io/vector/) were not: a cart (dolly) or a scooter carries two cameras, 17 cm
apart, through long corridors with nearly blank walls and strong glare, at 1 to 5 m/s. Measured on 2026-12-30 with the settings as they
were. ATE in meters after SE(3) alignment, without tags; one run each:

| System | corridors-dolly, 80 m | school-dolly, 120 m | units-dolly, 238 m | school-scooter, 111 m | units-scooter, 239 m | Median |
|---|---:|---:|---:|---:|---:|---:|
| Ours (VIO), default settings | 0.17 | 0.35 | 0.42 | 0.32 | 0.35 | **0.35** |
| The same, with Tight Camera and IMU Fusion | 0.20 | 0.33 | 0.46 | 0.28 | 0.40 | 0.33 |
| The same, full-size images | 0.19 | 0.41 | 0.47 | 0.40 | 0.85 | 0.41 |
| The same, no place recognition | 0.17 | 0.33 | 0.80 | 0.32 | 0.39 | 0.33 |
| Ours (VIO), only Refine Stereo Calibration | 0.14 | 0.78 | 0.61 | 0.33 | 0.34 | 0.34 |
| Ours (VIO), only Accelerometer Noise | 0.36 | 1.43 | 2.22 | 1.23 | 4.96 | 1.43 |
| Ours (VIO), both corrections off | 0.30 | 1.70 | 2.42 | 1.14 | 4.74 | 1.70 |
| Ours (VO) | 0.70 | 1.70 | 2.22 | 1.84 | 4.97 | 1.84 |
| BASALT, half-size images | 0.67 | 0.74 | 1.14 | 0.68 | 0.45 | 0.68 |
| BASALT, full-size images | 0.86 | 0.94 | 1.45 | 1.17 | 0.65 | 0.94 |

- **Refine Stereo Calibration makes the difference.** The published stereo calibration seems to be slightly off: VIO
  learned a similar correction in all five, and BASALT, which cannot learn one, also misjudged distances, by up to 8%.
- **Tight fusion, place recognition and image size:** with one run each, no clear difference on most drives. Place recognition halved the
  error of units-dolly.
- **The truth is not perfect.** It is the lidar's pose, matched to a scan of the building. In corridors-dolly and
  school-scooter its clock is 0.11 and 0.14 s off; the gyro shows by how much, and that is corrected. In the
  other three it jumps in places; those poses are left out, for every system. A few centimeters cannot be judged here.
- **BASALT** 0f3b2b5 has its EuRoC settings, the same calibration and 10 times the IMU noise, as ours.
- **Not covered:** impacts, a robot's vibration, AprilTags.

### Against the figures in VECtor's paper

**The ATE above cannot be compared with the paper's.** Both are RMS position errors, but we align the whole path, as
the EuRoC papers do, and the [paper](https://arxiv.org/html/2207.01404v1) aligns only the first N poses, without
saying how many. A small heading error at the start then grows with distance. Of these five recordings it reports
only units-dolly. ATE in meters, ours with the first 5 to 30 s aligned:

| System on units-dolly | Sensors | Start aligned | Whole path aligned |
|---|---|---:|---:|
| Ours (VIO), default settings | 2 cameras, IMU | 1.08 to 1.52 | 0.42 |
| BASALT, half-size images (our run) | 2 cameras, IMU | 1.95 to 2.39 | 1.14 |
| VINS-Fusion (paper) | 2 cameras, IMU | 2.37 | |
| ORB-SLAM3 (paper) | 2 cameras | 2.86 | |
| VINS-Mono (paper) | 1 camera, IMU | 8.93 | |
| LIO-SAM (paper) | lidar, IMU | 0.40 | |

Aligned this way, a result depends heavily on the start. On school-dolly, where the cart hardly moves at first, ours
is 1.8 to 6.1 m and BASALT's 1.2 to 4.1 m. A robot that starts with a wrong heading has such errors until it sees a tag.

The relative pose error (RPE) is the error of the motion over a short step. On units-dolly it is 0.06 m over 0.1 s
and 0.12 m over 1 s for ours, 0.04 and 0.08 m for BASALT; the paper's camera systems have 0.08 to 0.27 m, over a
step it does not state. BASALT is also a little better on units-scooter; on the other three the two are about equal.
Over 0.1 s much of this is the lidar truth's own jitter.

Data: [vector.csv](benchmarks/vector.csv). To repeat it: [vector.py](pvbench/vector.py).

## What the calibrations are worth

The 11 EuRoC flights again, with VIO told different things about the same rig (`python -m pvbench.rigcal`,
2026-12-31). ATE after SE(3) alignment, one run each. Data: `benchmarks/calibration.csv`.

| What VIO is told | VIO, median (m) | Calibrated is better in | Cameras only, median (m) |
|---|---:|---:|---:|
| Both calibrated | 0.077 | | 0.110 |
| No IMU calibration: taken as square, really 1.7 deg off | 0.130 | 11 of 11 | |
| No stereo calibration, right camera 0.82 deg off sideways, one way | 0.668 | 11 of 11 | 1.031 |
| The same, the other way | 0.511 | 11 of 11 | 0.645 |
| No stereo calibration: taken as parallel, really 0.82 deg off, nearly all up and down | 0.065 | 3 of 11 | 0.080 |

- **Sideways is what counts.** It changes every distance. Up and down, VIO corrects by itself while it
  runs, so there the calibration gained nothing on this rig. Nobody knows beforehand which way a camera is
  turned.
- **The rig is real, the sideways angle is not.** The 1.7 deg and the 0.82 deg are how far this rig is from
  square and parallel. For the sideways rows the same 0.82 deg was added to the calibration, as if the camera
  sat that way.
- **"Calibrated"** is the data set's own stereo calibration, not one made with our page. For the IMU it is
  the data set's angles made 0.2 deg wrong, because our IMU calibration came within 0.14 to 0.23 deg of them
  on three of these flights, and within 0.1 ms of the time offset. The distance from the IMU to the camera
  was given to the centimeter in every row.

## What is and isn't like-for-like

- **Alignment: like-for-like.** SE(3) without scale, as ORB-SLAM3 uses for everything except pure
  monocular, which is left out here.
- **Loop closure: partly.** ORB-SLAM3 and VINS-Mono close loops and reuse their maps. Our default
  recognises places seen in the same run and corrects the pose, but doesn't re-optimise the past
  trajectory. Compare "no place recognition" with OKVIS, ROVIO, MSCKF and BASALT.
- **Sensors: they favour us.** The OKVIS, ROVIO, MSCKF and VINS-Mono figures are monocular-inertial;
  we use stereo, which gives scale directly.
- **Runs: they favour the others.** ORB-SLAM3 reports the median of 10 runs on EuRoC and 3 on TUM-VI.
- **Trajectory scored.** BASALT's EuRoC figures cover keyframes only; ours and ORB-SLAM3's cover
  every frame. On EuRoC we score against `state_groundtruth_estimate0`, which we take to be the
  "processed GT" ORB-SLAM3 refers to.
- **Tuning: it favours us a little.** The defaults were chosen on MH_02, V1_03, V2_01, room1 and as,
  and one setting came from looking at MH_01. The same settings run on every sequence, with IMU noise
  at 10 times the datasheet values as margin for robot vibration. The handling of ambiguous tags was
  chosen on the four PennCOSYVIO sequences it is reported on, and the tag placement error on two of
  them.
- **Speed: not compared.** No time here is from an Orange Pi 5.
- **PennCOSYVIO metric.** The dataset's tool weights each pose's error by the time step before it,
  which at a constant frame rate equals our per-pose RMS. The Tango figure is that tool's example
  output, with scale not applied.

## Reproducing

```
vioReplay DATASET --mode vio --imu-noise-scale 10                  # Ours (VIO)
vioReplay DATASET --mode vio --imu-noise-scale 10 --no-map-reuse   # no place recognition
vioReplay DATASET --mode vo                                        # Ours (VO)
vioReplay DATASET --mode vio --imu-noise-scale 10 --tags           # VIO + AprilTag map
python -m pvbench tags DATASET... --out DIR                        # tag detection
python -m pvbench run --mode tag_imu tag_imu_gyro --dataset DATASET...  # gyro + tags, no VIO
```

## Sources

- Campos et al., "ORB-SLAM3", IEEE T-RO 2021 ([arXiv 2007.11898](https://arxiv.org/abs/2007.11898)),
  Tables II and III; it takes the OKVIS, ROVIO and MSCKF figures on EuRoC from Delmerico &
  Scaramuzza 2018, and the non-ORB-SLAM3 figures on TUM-VI from the TUM-VI authors.
- Pfrommer et al., "PennCOSYVIO", ICRA 2017, and its
  [benchmarking page](https://daniilidis-group.github.io/penncosyvio/benchmarking).
- [NAPA](https://github.com/zwatx/NAPA) (napa-vision 1.1.0) by Zachary Wilson.
- Gao et al., "VECtor", IEEE RA-L 2022 ([arXiv 2207.01404](https://arxiv.org/abs/2207.01404)), Table VI.
