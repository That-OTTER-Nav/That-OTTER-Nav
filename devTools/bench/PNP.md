# Bias-eliminated PnP against our pose solvers (2026-12-25)

Measured with the VIO of that day, whose commit was not recorded, and not measured again: compare figures within a table only.

Should vio-core use the pose solver from Zeng et al., *Bias-Eliminated PnP for Stereo Visual Odometry*
([workshop paper](https://visual-slam-lab.github.io/unifying-visual-slam/assets/proceedings/Bias-Elim-Pnp.pdf),
[journal version, arXiv 2504.17410](https://arxiv.org/abs/2504.17410))?

**No.** It is faster (about 3x in isolation, 1.4x on our real frames), but the step it replaces is under
1 % of a frame. It is no more accurate indoors, it sometimes fails badly there, and it cannot use tags
that lie on one wall. It does improve KITTI, but the gain comes from its weighting, not from the bias
correction.

## The method

1. Solve a linear system for the pose (11 unknowns, so at least 6 points, not all on one plane).
2. Subtract the bias that noisy 3D points add to that system. This is the paper's new part.
3. Refine with one step, weighting each point by its 3D uncertainty.

The papers compare whole odometry systems on KITTI. They do not compare PnP solvers, switch the
correction off, or give run times.

We wrote it from the equations. Under the theory's own noise model its error falls from 121 mm (30
points) to 4 mm (30,000), while the uncorrected solution stops at 62 mm, as the theory predicts. Two
differences from the paper: the noise level comes from the PnP system itself, not from the stereo
matches, and outliers are removed by our RANSAC, not the paper's two-stage check. The paper's bundle
adjustment was not tested.

## Speed

One thread, i9-11900K, median microseconds per solve. Not measured on an Orange Pi 5.

| Solver | 8 points | 150 | 300 |
|---|---|---|---|
| SQPnP | 16 | 16 | 17 |
| EPnP | 35 | 52 | 74 |
| **Bias-eliminated + 1 step** | **12** | **64** | **122** |
| The same without the correction | 6 | 57 | 115 |
| SQPnP + LM (ours, tags) | 80 | 170 | 302 |
| Direct solve + LM (ours, motion) | 119 | 213 | 315 |

On real frames RANSAC takes 700-2,000 us (6,000 on KITTI 01), our refinement about 130 and the paper's
method about 90 (measured with other jobs running; our refinement starts from RANSAC's pose, so it is
cheaper than the full solve above). A frame takes about 17,000, so the switch would save about 0.2 %.

## Accuracy: camera motion

**Simulated stereo**, 400 trials, 0.25 and 1 px noise, 30-1,000 points: after the refinement step,
results with and without the correction are nearly the same, and within about 10 % of ours. In one case
(EuRoC-like camera, 1 px, 1,000 points) the correction made rare large errors. Without refinement every
fast solver is worse than ours: position error 1.8-4.7x for SQPnP, 2.5x or more (typically 3x) for the bias-eliminated one.

**Real recordings**, position error relative to ours (geometric mean; below 1 is better). *Same matches*:
every solver gets identical matches, error over 0.5 s, 73,643 frames. *Full run*: the solver replaces
ours in the odometry, error over the whole path. *Noise*: ours with the RANSAC threshold moved by 1 %.

| | Noise | Paper's method | + pixel noise in the weight | + pixel noise, no correction | Our pose + weighting |
|---|---|---|---|---|---|
| Same matches, EuRoC | | 3.19 | 2.44 | 1.02 | 1.01 |
| Same matches, TUM-VI | | 8.60 | 7.10 | 1.02 | 1.01 |
| Same matches, PennCOSYVIO | | 1.15 | 0.98 | 0.98 | 0.98 |
| Same matches, KITTI | | 0.97 | 0.97 | 0.98 | 0.97 |
| Full run, cameras only, 21 indoor/handheld | 0.95-1.05 | 3.91 | 2.34 | 1.21 | 1.05 |
| Full run, with IMU, the same 21 | 0.98-1.02 | 0.98 | 0.97 | 0.95 | 0.99 |
| Full run, cameras only, KITTI 00-10 | 1.01 | **0.85** | 0.90 | 0.90 | 0.90 |

- **The correction fails on some frames.** It was badly wrong (over 5 cm or 3 degrees from our answer,
  or no answer) on 109 of 40,848 EuRoC and TUM-VI frames, typically with about 50 points. Without the
  correction: 2 frames. A few such frames ruin a cameras-only run (V1_01: 0.05 m to 38 m). With the
  IMU, the filter hides them.
- **The paper's weight does not suit our local map.** It ignores pixel noise in the current image. Our
  map averages each point over many views, so old points look perfect and take over. Median error
  on the same matches rises 39 % on EuRoC and 50 % on TUM-VI; adding the pixel noise fixes it.
- **KITTI gains from weighting.** All 11 sequences improve, by 15 % on average (drift 10 % lower). The
  result is the same with the correction off (0.854 and 0.855). KITTI runs use Stereo_VO's old
  settings here, without the local map; our default stack shows no such gain indoors.

## Accuracy: AprilTags

Tag corners are known exactly, so this uses the authors' earlier version for exact points (CPnP, ICRA
2023). A single tag has 4 points and is out of reach.

**Simulated** 2026 field, 1280x800, 0.4 px corner noise, 6,000 views with two or more tags. Position
error, median / 95th percentile, mm:

| View | Share | SQPnP + LM (ours) | CPnP, 1 step | CPnP, 10 steps |
|---|---|---|---|---|
| All tags on one plane | 50 % | 44 / 508 | no answer in 80 %, the rest useless | the same |
| Two tags, two planes | 6 % | 24 / 171 | 32 / 293 | 24 / 155 |
| Three or more, two planes | 44 % | 12 / 79 | 14 / 152 | 12 / 79 |

**Real tags** (PennCOSYVIO, 1,660 views with two or more tags): ours gives a usable pose in 1,658,
CPnP with full refinement in 388. In the two recordings checked, over 80 % of these views are flat. On
EuRoC with drawn-in tags (V1_01, V1_03), both solve nearly every view with the same median error.

## Limits

- Speed was measured on a desktop only.
- The full runs without the IMU are sensitive: compare them with the *Noise* column, and do not read
  anything into differences under about 5 %.
- The test code was a scratch copy of vio-core and is not in this repository.
