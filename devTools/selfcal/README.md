# selfcal: can VIO learn the lens instead of a ChArUco board?

An experiment: can VIO help calibration, compared with ChArUco? Development only: it
isn't part of the Gradle build or of any release.

PhotonVision learns each lens's focal length, center and distortion from pictures of a ChArUco
board. This tries to learn them from a recording of the robot moving, with no board. (The rig
calibration in [vio-jni](../../vio-jni/README.md#rig-calibration) is something else: it takes the
lenses as known and finds where the cameras and the IMU sit.)

## Result: no-go; the ChArUco board stays the way to calibrate a lens

Pixel errors are rms over the whole image, median over lenses; every start knew only the seller's
field of view and was 17 to 40 px off.

| Calibration | Error (px) | Worst (px) |
|---|---:|---:|
| ChArUco board, 25 views, flat or bent 1 mm | 0.05 to 0.11 | 0.22 |
| 20 s of tipping the robot by up to 12 or 30 degrees (4 recordings) | 0.08 | 0.11 |
| 20 s of the same drives kept flat (2 recordings) | 0.16 | 0.23 |
| Match play, 21 library drives of 6 to 34 s | 0.20 | 8.9 |
| The same, only the 18 whose own estimate is under 0.4 px | 0.17 | 0.72 |

What it is worth to vio-core, measured with commit [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31), on another drive with the same lenses (10 drives, median error in m;
the drives behind solves with an estimate over 0.4 px are left out):

| Lens | VO | VIO | VIO + tags |
|---|---:|---:|---:|
| true | 0.016 | 0.019 | 0.018 |
| learned from match play | 0.027 | 0.016 | 0.020 |
| ChArUco | 0.030 | 0.017 | 0.020 |
| seller's field of view | 1.312 | 0.790 | 0.287 |

Drive by drive, with an IMU the learned lens and the ChArUco board are level with the true lens (median ratios 0.99
and 1.01 for VIO, 0.95 and 1.01 with tags). With cameras only they are behind it: 1.15 and 1.20.

**Real images** (EuRoC Vicon room, a drone; its published calibration is the reference). The VIO errors here are from an
earlier build that was not recorded:

- Lenses learned separately on V1_01 and V1_02 agree with each other much better than with the
  published one, which they leave by 0.5 to 0.8 px where features were seen and by many pixels in the
  extreme corners.
- On V1_03, which neither was learned from, the learned lenses leave a median residual of 0.07 px and
  the published one 0.09 px; the gap is widest near the edge of the image.
- The VIO doesn't gain from it. With learned lenses and rotations VO error is 5 to 34% lower than with
  the published calibration, but VIO error is 5 to 34% higher (0.047 to 0.077 m against 0.045 to
  0.058 m).

**What decides it**

- **Tipping helps.** Tilting by about 12 degrees roughly halved the error of the same flat drive;
  30 degrees added little. Two to three flat drives joined do about as well
  (`selfcal.report`).
- **Corner drift was the main error.** Tracks followed from frame to frame creep with the motion and
  bend the lens. Measuring every sighting against one picture of the point (`realign.py`) took six
  library drives from 0.5 to 4.5 px down to 0.1 to 0.35 px (`--realigns 0` shows it).
- **The geometry is enough.** With exact, made-up matches even flat driving gives 0.03 px
  (`selfcal.study`), so what is left comes from measuring the images.
- **Its own estimate is good enough to refuse, not to rank.** All three drives that ended more than
  1 px off said so. Below that the error is typically 1.5 times the estimate and, one time in ten,
  over 3.5 times.

**Decision: no-go.** VIO can learn a lens, but the board is as good or better, its worst case is far
smaller, and it needs no solver of its own. PhotonVision keeps calibrating lenses with the ChArUco
board, and nothing from here goes into the product. The experiment stays as a record.

**Not tested:** real FRC cameras, refining the lens inside the running VIO filter, rolling shutter, and
how long the solve takes on a coprocessor (here 40 to 120 s on a desktop for 20 s of video).

**Limits.** The simulated lenses are perfectly centered on their axis, the pixels are assumed square,
and the scene is lit well. Realignment and the square pixels were added after seeing errors on some
of the library drives; the tilt recordings and EuRoC had no part in that. Three of the 21 drives had
a gyro that only gives heading.


## How it works

When the robot moves, one wall corner crosses different parts of the lens. With wrong distortion
those sightings can't all point at one place in space. The solver changes the lens until they do.

1. **Track** (`recording.py`). Corners spread over the whole left image are followed at 30 Hz, with
   the gyro predicting where they go, and found in the right image at 5 keyframes a second.
2. **Start.** Rough visual-inertial odometry with the lens values known beforehand gives poses and
   points.
3. **Solve** (`solve.py`). Bundle adjustment over the whole recording: both lenses, the right
   camera's pose from the left one, all keyframe poses, all points, and the gyro's bias, scale, mount
   and time offset. Wrong tracks and other robots are rejected by their residuals, loosely at first.
4. **Again** from step 2 with the lenses found, so the answer doesn't depend on the start.
5. **Realign** (`realign.py`). Each point's patch in its middle keyframe is warped to how every other
   image should show it and matched there directly, which removes the drift of step 1. Then one more
   solve.

The lens model is Kannala-Brandt with tangential terms (10 numbers a lens, pixels held square). It fits every simulated
lens to 0.02 px and is converted to OpenCV's 8 coefficients, which PhotonVision uses, at the end.

**Uncertainty.** A tracked corner drifts a little off the spot it started on, so its sightings
err together. The usual covariance takes them as independent and claims two to three times too
little. This one adds up how much each track as a whole pulls on the answer.

**Tags** are left out by default (`--tags` uses them). Blur moves their corners inward by a few
tenths of a pixel, and that bent the lens more than their known shape helped. They would still be
useful for the scale, which a lens calibration doesn't need.

## How it is judged

- **Error**: how many pixels off the learned lens puts what the camera sees, over the whole image
  (`lens.compare`), after the turn of the camera that hides the most of it. Such a turn is a mounting
  error, which the extrinsics absorb.
- **Starts**: `datasheet` knows only the seller's field of view, 5% off, and an ideal lens shape;
  `refine` is an old calibration of a lens that was touched since (1% focal length, 4 px center).
- **Baseline** (`charuco.py`): PhotonVision's 8 x 8 board in 25 rendered views with the same lens,
  blur and noise. As mrcal does, it also finds how the board is bent.
- **In use** (`downstream.py`): vio-core's own VIO on other drives with the same lenses.
- Ground truth is used for scoring only.

## Run it

It uses the simulator's environment (`devTools/sim/.venv`), from this directory:

```powershell
$py = "..\sim\.venv\Scripts\python"
& $py -m pytest                                              # the solver's tests
& $py -m selfcal.study                                       # exact geometry: which motion teaches what (5 min)
& $py -m selfcal.charuco                                     # the baseline
& $py -m selfcal.run D:/frc-sim-library/v3/teleop_trace_2024/v00 --out results/one.jsonl
& $py -m selfcal.diagnose D:/frc-sim-library/v3/teleop_trace_2024/v00   # do the tracks carry a bias?
& $py -m selfcal.report results/flat.jsonl                   # tables, and drives joined
& $py -m selfcal.downstream results/flat.jsonl               # what it is worth to the VIO; --fill reruns crashes
& $py -m selfcal.downstream_report
$euroc = "..\datasets\data\converted"                       # real images
& $py -m selfcal.run $euroc/euroc_V1_01_easy $euroc/euroc_V1_02_medium --seconds 40 --jobs 2 --out results/euroc.jsonl
& $py -m selfcal.heldout $euroc/euroc_V1_03_difficult results/euroc.jsonl
& $py -m selfcal.euroc_vio results/euroc.jsonl $euroc/euroc_V1_01_easy $euroc/euroc_V1_02_medium $euroc/euroc_V1_03_difficult
```

A solve takes 2 to 5 GB of memory, so use few `--jobs`.

`scenarios/` has the hand-tilted recordings; `frcsim generate` renders them.
