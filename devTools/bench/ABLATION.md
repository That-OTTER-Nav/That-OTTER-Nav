# Ablation study: accuracy against cost (2026-12-23)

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
| `--map-reuse`: recognise places seen before | ORB-SLAM3 | **0.41** | 0.46 | 19 / 0 | 21.0 | 35 | Orange Pi 5 / Pi 5 | **Yes.** Largest gain, almost free. Assumes the scene stays put |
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

\* timed without `stereo_rescue`, which adds a few ms. Accuracy columns are mean ATE in metres.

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

## Hardware

- **Orange Pi 5: the recommendation, with `balanced`.** Design for 20 fps. The average allows 30, but
  frames that detect corners or start a keyframe (p95) would take an estimated 45-60 ms. Its four
  small cores are left for AprilTags and the OS, and Phase 3.9 can use its GPU and RGA.
- **Raspberry Pi 5: `small`.** The same big cores, but no spare ones, so AprilTags compete with VIO.
- **N100-class x86 mini PC or Rubik Pi 3: `patch-full` or `klt-full`.** About 1.2-1.5x faster
  per core than the Orange Pi 5 by Geekbench. For this pipeline they buy little accuracy; buy one for
  headroom (AprilTags at high resolution, or a tightly coupled back end), not for these options.
- **Raspberry Pi 4 and older, Limelight:** not recommended. Even `small` is about 50 ms on all four of
  a Pi 4's cores, and a Limelight has one camera where this needs a synchronised pair.

These images are 752x480 or 512x512. An OV9281 at its full 1280x800 has 2.8x the pixels of EuRoC, so
run VIO at 640x400. AprilTag detection is not in any figure here.

## Known weaknesses

- **KITTI (a car, 10 fps):** `balanced` is better on 02, 03, 05, 07 and 08, but 00 goes from 1.77 to
  4.64 % drift and 06 from 1.81 to 8.02 %, from a few lost frames. KITTI is here to check the port against
  Stereo_VO, so its replays keep Stereo_VO's settings. It is a warning for fast motion at low frame rates.
- **V2_03** (dark, violent flight): PnP still fails on 29 % of frames, 0.30 m.
- **A bad start:** on `bf`, one KLT stack without CLAHE lost VO in the first half second, and the
  filter then rejected good motions for the rest of the run (27 m). It needs re-initialising, not
  only recovery.
- **Map reuse on a real field:** robots move and game pieces get picked up; none of these datasets
  has that. It also overlaps with AprilTag corrections, which will bound drift anyway.

## Would the rest of PLAN.md improve performance?

| Step | Accuracy | Why |
|---|---|---|
| 3.6 AprilTag updates | **Likely, largest on a field** | bounds drift, as map reuse does here, without needing a static scene |
| 6.3 calibration flow, 8 online calibration | **Likely** | a 0.21 degree pitch error in one camera caused V2's failures. Extend autocal to yaw and camera-IMU time offset |
| Tightly coupled fusion (not in the plan yet) | Probable, uncertain size | Basalt and ORB-SLAM3 both do it, so features help even when PnP fails. A large change; tightly coupled Basalt VIO does not beat `balanced` here |
| Filter re-initialisation (not in the plan yet) | Likely, for robustness | the `bf` failure above |
| 2.3 synchronised capture, 3.7 time offset | Prevents losses | the datasets are already synchronised; a robot turning fast is not forgiving |
| 8 live tuning by RL | Doubtful | try simple rules first: `refresh_depthless` is one, and it fixed MH_01 |
| 8 camera configuration sweep | Indirect | guides the mount; does not change the algorithm |
| 2.2, 3.9 NEON, GPU, RGA, pinning | None: speed only | needed for the plan's targets of 60 fps and under 20 ms, which today's estimates miss |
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
