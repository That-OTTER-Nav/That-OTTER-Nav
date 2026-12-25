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
| Ours (VIO) + AprilTag map | 0.148 | 0.113 | 0.138 | 0.103 | 0.238 |
| Ours (VO) + AprilTag map | 0.277 | 0.150 | 0.204 | 0.178 | 0.575 |
| Ours, previous settings (VIO) | 0.641 | 0.695 | 0.563 | 0.768 | 0.538 |
| Ours (VIO) | 0.950 | 0.666 | 0.548 | 1.922 | 0.665 |
| Ours (VIO), no place recognition | 0.966 | 0.634 | 0.575 | 2.028 | 0.628 |
| Ours (VO) | 3.769 | 1.961 | 4.169 | 3.312 | 5.633 |
| Google Tango (proprietary VIO) | – | – | 2.497 | – | – |

The AprilTag rows use the site's surveyed tag map, so they are localization rather than odometry.
They start without a field position and are scored from the first tag, 0.6 to 5 s in. An earlier
version of this table (0.250 m with VIO, 0.361 m with VO) started at the ground-truth pose.

With VIO, a lone tag whose pose is ambiguous corrects only the position, with the rotation from the
gyro. Dropping those tags instead (`--tag-gyro-yaw 0`) averages 0.255 m. Each tag is also allowed to
be 1 cm and 1° out of place; assuming a perfect map (`--tag-sigma 0,0`) averages 0.276 m. Both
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
**Not by default.** Trusted on every frame, a gyro with real-match errors makes the position worse.
Used only where the tags measure yaw poorly, it helps a perfect gyro and does little for a real one.

**How wrong gyros get in real matches**, against AprilTags in 66 logged matches
(`python -m vioconv gyroyaw`, [method](../datasets/README.md#gyro-yaw-error-in-matches)):

| Yaw error | Matches | Median | 90th percentile |
|---|---:|---:|---:|
| Pigeon 2, drift while playing (deg/s) | 34 | 0.009 | 0.023 |
| Pigeon 2, scale error (% of the angle turned) | 31 | 0.15 | 0.26 |
| Pigeon 2 with its scale off, one event (%) | 19 | 1.02 | 1.13 |
| ADIS16470, drift while playing (deg/s) | 13 | 0.080 | 0.115 |
| Start heading against the tags (deg) | 8 | about 1 | about 2.5 |

**What each rule does to wheels + gyro + tags** (`python -m pvbench.yawtrust`), 108 simulations:
median (90th percentile) horizontal RMS error in cm. Data: `benchmarks/simulation_yaw_rules.csv`.

| Gyro | PnP yaw always | Gyro yaw always | Gyro yaw, corrected by tags | Gyro yaw as fallback |
|---|---:|---:|---:|---:|
| As simulated (perfect start heading) | 6.1 (15.1) | 4.9 (16.6) | 5.0 (15.6) | 4.9 (13.0) |
| Pigeon 2, typical | 6.2 (15.1) | 10.0 (20.2) | 7.8 (15.8) | 6.5 (14.5) |
| Pigeon 2, 90th percentile | 6.5 (15.3) | 20.5 (33.9) | 9.1 (19.0) | 6.5 (17.6) |
| Pigeon 2 with its scale off | 6.2 (16.0) | 10.6 (23.5) | 8.1 (17.8) | 7.0 (15.9) |
| ADIS16470, typical | 6.0 (15.1) | 12.1 (26.0) | 8.1 (16.3) | 7.1 (14.4) |

- **Corrected by tags:** the yaw offset moves only when a second of accurate tag views agrees that
  it is off by more than 1 deg (`tagfusion.YawTrust`), so one bad frame can't turn the robot.
- **Fallback:** frames whose tags pin yaw to better than 1 deg keep their own pose. The others, far
  tags and lone tags with two possible poses, take the corrected gyro yaw and give only a position.
  This rule was chosen after seeing results on these simulations. With real gyro errors it is level
  with, or up to 1.1 cm worse than, the tags' own yaw in the median.
- Close tags measure yaw better than a gyro whose start heading is 1 deg off.
- The start heading matters most and is the least certain figure: few clean samples, and it
  includes camera mounting error. The table uses 1 deg, and 2.5 deg for the 90th percentile.

## Simulated FRC matches

**First round, to be replaced.** These figures, and the yaw rule table above, were measured with a
perfect camera calibration and start heading and with too little wheel slip. `pvbench.simlib` now adds
all three errors, and 88 runs are being rendered again or added.

120 rendered autonomous and teleop runs (`devTools/sim`, library v3), each with one FRC IMU simulated
from its motion, vibration and collisions. 12 drew a gyro-only IMU (ADXRS450), which leaves 108 for
VIO; 97 of those also have a tag map. Data: `benchmarks/simulation.csv`, and
`benchmarks/simulation_devices.csv` for every IMU model on every run.

**Gyro + tags, with and without VIO**, 97 runs. Horizontal RMS error in the field frame, all from the
true start pose:

| System | Median (m) | 90th percentile (m) | VIO better in |
|---|---:|---:|---:|
| Gyro + tags + VIO | 0.037 | 0.122 | |
| Gyro + tags, accelerometer between fixes | 0.045 | 0.657 | 69 of 97 |
| Gyro + tags, position held between fixes | 0.284 | 1.220 | 90 of 97 |
| Gyro + tags + wheels | 0.060 | 0.148 | 68 of 97 |
| Gyro + tags + wheels, gyro yaw as fallback | 0.044 | 0.124 | 63 of 97 |

Earlier interim figures for these baselines were too high: 13 runs had reused tag detections from a
different part of the clip and so got no tags. VIO's own figures were not affected.

**VIO without tags**, 108 runs. ATE after SE(3) alignment. A run is lost when the error passes 1 m or
less than half of it is tracked, and counts as worst in the median and percentile:

| System | Median (m) | 90th percentile (m) | Runs lost |
|---|---:|---:|---:|
| Ours (VO) | 0.014 | 0.784 | 7 |
| ORB-SLAM3 (stereo-inertial) | 0.018 | lost | 14 |
| BASALT (stereo-inertial) | 0.031 | 0.170 | 0 |
| Ours (VIO) | 0.036 | 0.156 | 0 |
| Ours (VIO), no place recognition | 0.046 | 0.149 | 0 |
| OpenVINS, started at the true state | 0.049 | lost | 22 |
| OpenVINS, starting on its own | 0.088 | lost | 46 |

- **Runs used.** The 2022, 2023 and 2025 autonomous clips are scored only up to a jump in the
  simulated path. Most 2024 match-trace clips start or end with an unrealistic change of speed.
- **Sensors: they flatter gyros and wheels.** Every gyro starts with a perfect heading, and the
  simulated Pigeon 2 and ADIS16470 drift less while driving than the logs show (about half and a
  third). Wheel slip is an assumption, not measured from logs.
- **Other systems.** One run each of ORB-SLAM3 4452a3c, BASALT 0f3b2b5 and OpenVINS 6948812 on the
  same rectified images and IMU data, with their EuRoC settings and the same 10 times IMU noise as
  ours, not tuned for FRC. ORB-SLAM3 ran at 30 fps and is scored on its final, refined trajectory;
  it loses all 12 tower runs, reporting too little acceleration to start its IMU. OpenVINS ran at
  about 21 fps.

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
- **Speed: not compared.** Nothing has been timed on the Orange Pi 5 yet.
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
