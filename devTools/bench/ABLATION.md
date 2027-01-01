# Ablation study: accuracy against cost

**Which build:** the study of 2026-12-23 and the tables of 2026-12-29 and 30 come from builds whose commits were not recorded. They were not
measured again, so compare figures within a table and not with other pages. Two parts were, and say so: tight fusion, and image width with
IMU noise. Current accuracy: [BENCHMARKS.md](BENCHMARKS.md).

Which ideas from ORB-SLAM3 (Campos et al., 2021) and Basalt (Usenko et al., 2020,
[arXiv 1904.06504](https://arxiv.org/abs/1904.06504)) help vio-core, what each costs, and what board
it needs. Only the papers' ideas are used, none of their code. Every option is a `VoConfig` switch
([StereoConfig.h](../../vio-core/src/main/native/include/vio/StereoConfig.h)) or a replay flag.
**The defaults are `balanced`**; `vioReplay --baseline` turns every option off.

## Result

**`balanced`** is the default stack: 31 % of the baseline's error over all 21 sequences (36 % on
the 16 never used for choosing options), at 75-78 % of its time. The Orange Pi 5 is the board for it.

## Method

- **Data:** EuRoC (11), TUM-VI rooms (6), PennCOSYVIO (4). Options were chosen on 5 of them (MH_02,
  V1_03, V2_01, room1, as); the other 16 are held out. One leak: `refresh_depthless` came from
  looking at MH_01, a held-out sequence.
- **Accuracy:** mode b (VIO), IMU noise x10, ATE RMSE after SE(3) alignment. *Ratio* is the
  geometric mean of ATE relative to the baseline, so one diverging sequence can't dominate. Runs
  start at the ground-truth pose and velocity, except `balanced-nogt`. Measured before the filter fixes
  of 2026-12-25 ([vio-methods.pdf](../../vio-core/docs/vio-methods.pdf)), so absolute errors have changed.
- **Noise:** changes of about 0.02 m on one sequence are not meaningful. Neither are ratio
  differences of a few hundredths: the four full stacks tie.
- **Cost:** i9-11900K, pinned cores, nothing else running, SIMD limited to 128 bits like NEON, first
  400 frames of MH_02, V1_02 and room1, including rectification but not reading images from disk.
- **Board times are estimates, not measurements:** 3-4x the desktop time on the four big cores of
  an Orange Pi 5 or Raspberry Pi 5, from Geekbench 6 single-core scores. Replace them with real ones
  when the board arrives.

## One option at a time

Each on top of `stereo_autocal`, apart from the first two rows. Orange Pi figures here are scaled
from one core (0.47 for four cores, as measured on the baseline and stacks, then x3.5).

| Option | Idea from | Ratio, all 21 | Held-out 16 | Better / worse | 1 core, ms | Est. Orange Pi 5, ms | Smallest board for 20 fps | Verdict |
|---|---|---|---|---|---|---|---|---|
| baseline | | 1.00 | 1.00 | | 20.8 | 34 | Orange Pi 5 / Pi 5 | |
| `stereo_autocal`: learn the right camera's pitch and roll | ours | 0.80 | 0.92 | 5 / 6 | 20.1 | 33 | Orange Pi 5 / Pi 5 | **Yes.** Large only where the calibration is off (V2: 2.29 to 0.68 m) |
| `--map-reuse`: recognize places seen before | ORB-SLAM3 | **0.41** | 0.46 | 19 / 0 | 21.0 | 35 | Orange Pi 5 / Pi 5 | **Yes.** Largest gain, almost free. Assumes the scene stays put |
| `clahe`: local contrast | common | 0.64 | 0.75 | 14 / 4 | 30.3 | 50 | N100 / Rubik Pi 3 | Only with KLT tracking; no gain on the patch tracker |
| `grid_detection`: corners spread over a grid | both | 0.71 | 0.86 | 15 / 4 | 25.3 | 42 | Orange Pi 5 / Pi 5 | **Yes** |
| `local_map`: average each track's 3D point | ORB-SLAM3 | 0.73 | 0.82 | 11 / 6 | 20.2 | 33 | Orange Pi 5 / Pi 5 | **Yes** |
| `predict_flow`: start tracking from the IMU | ORB-SLAM3 | 0.78 | 0.91 | 7 / 6 | 19.6 | 32 | Orange Pi 5 / Pi 5 | No: nothing beyond `stereo_autocal` |
| `robust_pose`: robust cost instead of RANSAC | ORB-SLAM3 | 0.91 | 1.04 | 7 / 12 | 18.7 | 31 | Orange Pi 5 / Pi 5 | No: worse |
| `--ba`: sliding-window adjustment of the VO | Stereo_VO | 1.11 | 1.22 | 4 / 15 | 28.4 | 47 | N100 / Rubik Pi 3 | No: worse and slower |

`patch_flow` (Basalt's tracker) takes 13.8 ms against 20.1, about a third less. `stereo_rescue` adds
3 ms to a stack with half the features and 7 ms to the plain tracker.

## Full stacks

All have autocal, grid, refresh, shared pyramids and map reuse. *patch* is Basalt's tracker, *KLT*
OpenCV's with a 15 px window and CLAHE.

| Stack | Ratio, all 21 | Held-out 16 | MH | V1 | V2 | TUM-VI | Penn | 1 core, ms | 4 cores, ms (p95) | Est. Orange Pi 5 / Pi 5, ms | Board |
|---|---|---|---|---|---|---|---|---|---|---|---|
| baseline | 1.00 | 1.00 | 0.090 | 0.067 | 2.294 | 0.175 | 0.641 | 20.8 | 9.8 (15) | 29-39 | |
| `small`: patch, 120-150 features | 0.34 | 0.38 | 0.053 | 0.042 | 0.165 | 0.028 | 0.624 | 12.4 | 6.4 (14) | 19-26 | Raspberry Pi 5 |
| **`balanced`: patch, 150-300** | **0.31** | **0.36** | 0.049 | 0.040 | 0.147 | 0.027 | 0.552 | 16.1 | 7.3 (15) | 22-29 | **Orange Pi 5** |
| `patch-full`: patch, 300-700 | 0.31 | 0.36 | 0.047 | 0.036 | 0.164 | 0.028 | 0.571 | 25.1 | 10.1 (18) | 30-40 | N100 or Rubik Pi 3 |
| `klt-half`: KLT, 150-300 | 0.34 | 0.37 | 0.060 | 0.042 | 0.307 | 0.025 | 0.481 | 19.8 | 8.5 (16)* | 25-34* | Orange Pi 5 |
| `klt-full`: KLT, 300-700 | 0.33 | 0.36 | 0.059 | 0.037 | 0.260 | 0.025 | 0.440 | 29.7* | 13.3 (22)* | 40-53* | x86 mini PC (N100) |

\* timed without `stereo_rescue`, which adds a few ms. Accuracy columns are mean ATE in meters.

`balanced` with parts removed, held-out sequences (`balanced` itself: 0.36):

| Without | Ratio | |
|---|---|---|
| map reuse | **0.69** | the largest single contribution; the result to expect where the scene keeps changing |
| autocal | 0.44 | all of it in V2 |
| grid | 0.40 | PnP failures 5 to 12 % |
| close-object search | 0.39 | V2_03: 0.30 to 0.68 m |
| local map | 0.39 | |
| (adding CLAHE) | 0.37 | no gain |
| ground-truth start (`balanced-nogt`) | 0.36 | 0.35 on all 21; MH_02 0.022 to 0.103 m, `as` 0.46 to 0.80 m |

**VO only (mode a), all 21:** the same stack scores 0.37 (17 better, 4 worse). PennCOSYVIO's long
outdoor walks get worse, 3.2 to 3.8 m.

### Against published results

Mean ATE over the eight MH and V1 sequences:

| | m |
|---|---|
| ORB-SLAM3 stereo-inertial | 0.039 |
| `balanced`, ground-truth start | 0.046 |
| `balanced`, no ground truth | 0.054 |
| Basalt with mapping | 0.058 |
| Basalt VIO | 0.079 |
| vio-core baseline | 0.081 |

Basalt's VIO has no map reuse; `balanced` without it averages 0.061.

## Calibration, accelerometer noise and tight fusion (2026-12-29)

Three options. The first two are on in PhotonVision (Refine Stereo Calibration and Accelerometer Noise on
the VIO page), and off in `vioReplay` unless named, so that earlier results can be repeated. The learner was
improved afterwards: [the current results are below](#the-errors-shape-and-saving-it). Settings were chosen on 18 simulated drives; this is the result on
the 94 others, with the calibration errors of [BENCHMARKS.md](BENCHMARKS.md#simulated-frc-matches).
Error is ATE after SE(3) alignment, ratios are geometric means with a 90% range.

| | Median (m) | 90th percentile | Against today | Error over 1 s |
|---|---:|---:|---:|---:|
| Today | 0.091 | 0.280 | 1 | 1 |
| `--fusion accel_inflation=10` | 0.087 | 0.278 | 0.89 (0.85 to 0.94) | 0.78 |
| `--vo disparity_autocal=1` | 0.078 | 0.203 | 0.79 (0.74 to 0.85) | 0.83 |
| Both | 0.069 | 0.179 | **0.64 (0.59 to 0.69)** | 0.59 |
| Both, and `--tight` | 0.053 | 0.179 | **0.57 (0.50 to 0.64)** | 0.42 |
| BASALT, for comparison | 0.085 | 0.245 | | |
| With AprilTags (83 drives), error on the field: today | 0.049 | 0.186 | 1 | 1 |
| With AprilTags: both | 0.035 | 0.090 | **0.73 (0.66 to 0.79)** | 0.68 |

- **`accel_inflation`** multiplies the accelerometer's noise on top of `--imu-noise-scale`, which
  the gyro shares. 10 to 30 do equally well.
- **`disparity_autocal`** ([DisparityCalibrator.h](../../vio-core/src/main/native/include/vio/frontend/DisparityCalibrator.h))
  learned, in this table, one constant error of all disparities, from a wrong yaw between the cameras or a
  wrong image center. It compares pairs of views 0.4 m apart. On the 18 drives it took the error from 0.60 to
  0.19 px RMS. It needs motion, not tags.
- **`--tight`** ([InertialWindow.h](../../vio-core/src/main/native/include/vio/backend/InertialWindow.h))
  solves the last 16 views, their points and the IMU together. It is 0.89 (0.81 to 0.96) of "both", and 0.81
  (0.73 to 0.89) without place recognition, which it could not use yet, nor tags ([now it can](#tight-fusion-at-a-slower-pace-in-the-background)). It cost about
  4 to 5 ms more per frame on the desktop, on top of 8. The two 2022 and 2023 autonomous sets get worse (1.20, 1.17).

**On real recordings the gain is small or none.** None of these is a robot, and their cameras are well
calibrated:

| Against today | EuRoC (11) | Head-worn, [Duke](QUESTNAV.md) (16) |
|---|---:|---:|
| `accel_inflation=10` | 0.97 (0.84 to 1.10) | 0.90 |
| `disparity_autocal` | 1.03 (1.00 to 1.07) | 1.03 |
| Both | 1.11 (0.98 to 1.25) | 0.92 |
| Both, and `--tight` | 1.26 (0.91 to 1.74) | 0.97 |
| `--tight` alone | 0.97 (0.75 to 1.22) | 0.77 |

So the size of the gain on a robot depends on two things we assume: how far off its calibration is, and
how much it shakes.

### The error's shape, and saving it

The constant found too little: 0.64 px per px of true error in the simulations, and half of 0.8 px added to an
image center of EuRoC's V1_02. The error is not constant. A wrong yaw grows toward the edges, as 1 + x²,
and a wrong ratio of focal lengths tilts it, as x. In the simulations the tilt is as large as the constant part
(0.68 and 0.67 px RMS). `disparity_autocal` now learns both shapes, `disparity_offset` and `disparity_slope`.
Chosen on the 18 drives (0.82 of the constant's error); the 94 others:

| All with `accel_inflation=10` | Median (m) | 90th percentile | Against today | Against the constant |
|---|---:|---:|---:|---:|
| Learned on the drive | 0.052 | 0.153 | **0.52 (0.48 to 0.57)** | 0.81 (0.75 to 0.89) |
| The same, and `--tight` | 0.038 | 0.147 | 0.43 (0.37 to 0.48) | 0.75 (0.69 to 0.81) |
| With AprilTags (83) | 0.032 | 0.089 | **0.70 (0.65 to 0.76)** | 0.97 (0.91 to 1.04) |

It takes no measurable time. The worst drive stays bad (1.9 m, as today).

**Saved between drives.** PhotonVision keeps what was learned as part of the stereo calibration, saves it every
10 s while driving if it changed, and starts from it with a sigma of at least 0.2 px. A new stereo calibration, or
turning the setting off, forgets it. Tested with 8 simulated camera pairs, each with its own error, on 5 different
drives in a row; drives 2 to 5 (32):

| | Median (m) | Against today |
|---|---:|---:|
| Learned from zero on every drive | 0.045 | 0.50 (0.43 to 0.59) |
| From what the last drive saved | 0.037 | **0.44 (0.38 to 0.52)** |

The saved start is 0.88 (0.78 to 1.00) of starting from zero.

**On real recordings:**

- **EuRoC:** 0.98 (0.78 to 1.20) of today from zero, 0.97 (0.77 to 1.20) from the mean of the same group's
  other recordings: no loss, no proven gain. All 11 share one calibration, but the learner finds a slope of 0.91 to
  0.94 px on each of the three V2 recordings and under 0.05 px on the other eight. So something in the rig
  probably moved in between. V2_02 goes from 7.4 to 2.2 cm. V2_01 and V2_03 do not improve: short failures of 1 m
  and 6 m decide their scores.
- **Duke, head-worn (16):** 0.90 from zero, median 7.2 to 4.3 cm, but only 7 of the 16 get better.

### Tight fusion at a slower pace, in the background

The tight solve does not have to run on every frame. On the 18 tuning drives (60 fps, full-size images), against
every frame: every 5th 0.97 (0.87 to 1.10), every 10th 1.29 (1.08 to 1.57). So `--tight` now solves every
80 ms, beside VIO on a thread of its own. The result goes back to the frame it came from: the filter's pose takes over
the window's motion since the last solve, and the filter's later steps run again. Tags and place
recognition correct the filter as before, so all three now work together. Passing on the window's speed,
tilt and biases too did not help, and with tags the tilt did harm.

**A result is refused** when it turns 5 deg/s or moves 0.5 m/s differently from the filter; the window then
begins again. Healthy solves stay within about 1 deg/s. This fixes the failures on two of the Duke recordings (147 and 19 cm,
now 7.4 and 2.0 cm).

**Measured again** with commit [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31), run as the server does (640 wide, tags 80 ms, places 50 ms and this 40 ms late), against the same
without it. With tags it now rests while they are seen:

| | Median before | After | Ratio | Better |
|---|---:|---:|---:|---:|
| 94 held-out drives, no tags | 0.042 m | 0.032 m | **0.83 (0.78 to 0.87)** | 72 |
| 83 held-out drives, with tags | 0.027 m | 0.026 m | 0.99 (0.97 to 1.00) | 34 |

The first time, with an earlier build and tight fusion always working:

| | Median before | After | Ratio | Better |
|---|---:|---:|---:|---:|
| 94 held-out drives, no tags | 0.061 m | 0.048 m | **0.87 (0.83 to 0.92)** | 64 |
| 83 held-out drives, with tags | 0.034 m | 0.038 m | **1.00 (0.96 to 1.04)** | 47 |
| EuRoC (11), on time | 0.064 m | 0.051 m | 0.88 (0.74 to 1.02) | 6 |
| Duke, head-worn (16), on time | 4.1 cm | 3.5 cm | 0.85 | 11 |

**With tags there is no gain**, although the 18 tuning drives had shown 0.86 to 0.92. So it rests while tags are seen,
and works once none of the map's tags has been seen for 0.5 s (`after_tags_s`; 0: always, as in this table). On the 83
drives with tags that is 1.00 (0.98 to 1.01) of the filter alone. On the 18 tuning drives it takes a fifth of the solves, and
waits from 0.3 to 2 s do equally well. Even the 14 drives that solved most, with long stretches without tags, show no
gain (1.02): there the tags before and after decide the error. It is off by default in PhotonVision (Tight Camera and IMU Fusion
on the VIO page). EuRoC and Duke helped to choose the
limits, so they are not independent. V2_03 got worse (0.58 to 0.71 m).

**Time** on four desktop cores, 640 wide: about 4 to 5 ms per solve, on its own thread. A frame's own time does not change
(4.0 and 4.3 ms on two drives, with and without). Not timed on an Orange Pi 5; at 3 to 4 times the
desktop's time it would take about a fifth of one big core.

Other steps at a slower pace, on the 18 tuning drives at full size:

| Step | Pace | Error | Time per frame |
|---|---|---:|---:|
| Left-right matching | every 2nd frame | 0.97 (0.90 to 1.04) | -1.8 of 10.3 ms |
| | every 3rd | 1.00 (0.93 to 1.08) | -2.3 ms |
| Place recognition (now 4 times a second) | once a second | 0.98 (0.91 to 1.05) | under -0.4 ms |
| | every 3 s | 1.12 (1.04 to 1.21) | |
| AprilTags | every 5th frame | 1.15 (1.02 to 1.31) | -14 of 28 ms |
| | every 10th | 1.21 (1.05 to 1.43) | -16 ms |

Matching less often is not built. Tags are worth looking for as often as their thread can.

### TagSLAM's factor graph

[TagSLAM](https://arxiv.org/abs/1910.00679) puts tag corners and the motion from a separate odometry into one graph. It
uses no other features and no IMU. We ran our own version of that graph on our VIO's motion and the
left camera's tags; its settings come from 48 drives, the result from 53 others. Error on the field:

| | Median (cm) | 90th percentile | Against our filter |
|---|---:|---:|---:|
| Our filter, tags inside the VIO | 4.9 | 14.4 | 1 |
| The graph, live | 5.1 | 9.4 | 1.03 |
| The graph, over the whole drive afterwards | 4.0 | 7.9 | 0.78 |

Live it is no better in the typical case (1.22 on the 48), but its bad drives are milder on the 53. Afterwards it is
better, so it suits reviewing a match. It can also correct where the tags are; the simulated tag map has no
errors, so that was not tested.

Data: [motion_levers.csv](benchmarks/motion_levers.csv).

## Image width and IMU noise

The eight MH and V1 flights of EuRoC, commit [`1c9de474`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/1c9de474) (2026-12-31), both corrections off, one run each. For the width, the first 60 s with images enlarged to
1280x816. Mean ATE in meters:

| Width | 1280 | 960 | 800 | 640 | 480 | 320 |
|---|---:|---:|---:|---:|---:|---:|
| Error | 0.039 | 0.034 | 0.033 | 0.034 | 0.038 | 0.090 |

- **From 480 to 1280 pixels wide there is no clear difference.** At 320 one flight fails (MH_04, 0.41 m).
- **IMU noise**, with a simulated Pigeon 2: 10 times the data sheet's value and the value itself have the same median (0.046 m), but 10 is
  steadier. Its mean is 0.048 m against 0.065 m, and its worst flight 0.078 m against 0.152 m.

What the accelerometer's own multiplier does is in [BENCHMARKS.md](BENCHMARKS.md#on-a-robots-default-settings).

## Hardware

- **Orange Pi 5: the recommendation, with `balanced`.** At the time of this study we advised 20 fps: the
  average allowed 30, but frames that detect corners or start a keyframe (p95) would have taken an
  estimated 45-60 ms. VIO is faster now, and [measured on the board, it keeps up with about 60 fps at 1280x800](SPEED.md#on-the-orange-pi-5-2026-12-31). Its four
  small cores are left for AprilTags and the OS, and Phase 3.9 can use its GPU and RGA.
- **Raspberry Pi 5: `small`.** The same big cores, but no spare ones, so AprilTags compete with VIO.
- **N100-class x86 mini PC or Rubik Pi 3: `patch-full` or `klt-full`.** About 1.2-1.5x faster
  per core than the Orange Pi 5 by Geekbench. For this pipeline they buy little accuracy; buy one for
  headroom (AprilTags at high resolution, or a tightly coupled back end), not for these options.
- **Raspberry Pi 4 and older, Limelight:** not recommended. Even `small` is about 50 ms on all four of
  a Pi 4's cores, and a Limelight has one camera where this needs a synchronized pair.

These images are 752x480 or 512x512. An OV9281 at its full 1280x800 has 2.8x the pixels of EuRoC, so
run VIO at 640x400. AprilTag detection is not in any figure here.

## Known weaknesses

- **KITTI (a car, 10 fps):** `balanced` is better on 02, 03, 05, 07 and 08, but 00 goes from 1.77 to
  4.64 % drift and 06 from 1.81 to 8.02 %, from a few lost frames. KITTI is here to check the port against
  Stereo_VO, so its replays keep Stereo_VO's settings. It is a warning for fast motion at low frame rates.
- **V2_03** (dark, violent flight): PnP still fails on 29 % of frames, 0.30 m.
- **A bad start:** on `bf`, one KLT stack without CLAHE lost VO in the first half second, and the
  filter then rejected good motions for the rest of the run (27 m). It needs re-initializing, not
  only recovery.
- **Map reuse on a real field:** robots move and game pieces get picked up; none of these datasets
  has that. It also overlaps with AprilTag corrections, which will bound drift anyway.

## Would the rest of the plan improve performance?

| Step | Accuracy | Why |
|---|---|---|
| 3.6 AprilTag updates | **Likely, largest on a field** | bounds drift, as map reuse does here, without needing a static scene |
| 6.3 calibration flow, 8 online calibration | **Likely** | a 0.21 degree pitch error in one camera caused V2's failures. Extend autocal to yaw and camera-IMU time offset |
| Tightly coupled fusion | Yes without tags, no with them | See [above](#tight-fusion-at-a-slower-pace-in-the-background) |
| Filter re-initialization (not in the plan yet) | Likely, for robustness | the `bf` failure above |
| 2.3 synchronized capture, 3.7 time offset | Prevents losses | the datasets are already synchronized; a robot turning fast is not forgiving |
| 8 live tuning by RL | Doubtful | try simple rules first: `refresh_depthless` is one, and it fixed MH_01 |
| 8 camera configuration sweep | Indirect | guides the mount; does not change the algorithm |
| 2.2, 3.9 NEON, GPU, RGA, pinning | None: speed only | the plan's 60 fps is [reached on the board](SPEED.md#on-the-orange-pi-5-2026-12-31) without the GPU and RGA |
| 5 simulator, 6.1-6.2, 7 QuestNav | None | coverage, integration and comparison |

## Reproduce

```
python devTools/bench/ablation.py --root F:/vio-data --replay <vioReplay> --out <folder> --split held `
    --arms baseline small balanced patch-full klt-half klt-full balanced-reuse
python devTools/bench/ablation_cost.py --root F:/vio-data --replay <vioReplay.exe> --out cost.json `
    --no-avx --cores 4 --arms baseline balanced
```

Outputs of this study: `F:\vio-data\results\ablation-v1` (one at a time), `ablation-v3` (stacks) and
`ablation-v3-cost1.json`, `ablation-v3-cost4.json`.
