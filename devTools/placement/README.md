# placement: where should the stereo cameras sit on the robot?

The experiment for PLAN.md, Phase 8, "Camera configuration effects". Development only: it isn't part
of the Gradle build or of any release.

## Design

**Question.** How do the distance between the two cameras, their height and tilt, the lens, and the
distance to what they see change the error of VO, VIO, and VIO with AprilTags?

**Method.** Six of the library's drives are rendered again with other cameras on the same robot.
Everything else stays as it was: path, venue, lights, other robots, bumps. Each setup differs from
the control in one thing, so a difference comes from that thing.

| | Control | Also tried |
|---|---|---|
| Distance between the cameras | 20 cm | 6, 10, 30, 40 cm |
| Height | 50 cm | 25, 90 cm |
| Tilt | 10° up | 10° down, 30° up |
| Lens (across the image) | 70° | 50°, 100°, 120° |

Both cameras are an OV9281 (1280x800, mono, global shutter) at 30 fps, 30 cm ahead of the robot's
center. Each drive is cut to its first 8 s if it is longer.

- **The drives** (`drives.py`) were chosen before scoring, by season, venue, speed and drivetrain,
  not by how VIO does on them.
- **Calibration.** Every setup gets the same four draws of a careful calibration's error: focal
  length 0.05%, center 0.3 px, 0.03° and 0.2 mm between the cameras (1 sigma, assumed).
- **IMU.** The same simulated navX-MXP and Pigeon 2 readings for every setup of a drive, both at 100 Hz (the Pigeon 2 preset has since gone to 400 Hz).
- **Start.** VIO with tags is told where it starts, 5 cm and 1.5° off, as robot code would.
- **Score.** Position error over the run, as a ratio to the control on the same drive.
- **Decision rule**, fixed beforehand: a guideline needs a ratio whose 90% range leaves out 1, or at
  least five of six drives on the same side. Otherwise the answer is "no clear difference".

## Guidelines

Scored on 2026-12-27: 12 setups on 6 drives, 1440 runs.

1. **Put the cameras about 20 cm apart.** At 10 cm VIO's error was 1.3 times as large, at 6 cm
   1.7 times, and larger on all six drives. 30 and 40 cm brought no clear gain. At 40 cm the drive
   closest to its surroundings (about 1.4 m) got much worse, but that is a single drive.
2. **Use a lens of 70° to 100°.** 50° was worse in every mode. With an IMU, 100° and 120° were no
   clearly better than 70°. **Without an IMU, go wide:** 100° and 120° halved the error.
3. **Mount them level to about 10° up, not 30° up.** At 30° up the cameras saw a tag in 36% of the
   images instead of 68%, and the error with tags doubled. 10° down was no clearly different overall,
   but it lost nearly all tags on one drive.
4. **Height made no clear difference** from 25 to 90 cm. Choose the height with a free view.
5. **Trust a single tag up to about 4 m, several tags further.** Beyond 4 m a pose from one tag can
   be off by more than half a meter (one in ten was). With several tags,
   nine in ten were within about 10 cm up to 9 m.

**Go/no-go:** go for 1 to 3 as advice to teams; they need no change to the code. The control was a
reasonable choice, so it stays the reference. How the distance to the scenery (rather than to tags)
changes the error is still open: six drives are too few to tell it from everything else that differs
between them.

## Results

Error in meters (median over the drives), then the ratio to the control: geometric mean, 90% range,
and the drives on which the setup was better.

| Setup | VO | against the control | VIO | against the control | VIO + tags | against the control |
|---|---:|---:|---:|---:|---:|---:|
| Control | 0.079 | 1 | 0.047 | 1 | 0.026 | 1 |
| 6 cm apart | 0.079 | 1.07 (0.74 to 1.57), 4/6 | 0.074 | **1.71 (1.38 to 2.11), 0/6** | 0.033 | **1.32 (1.11 to 1.57), 1/6** |
| 10 cm apart | 0.058 | 0.95 (0.71 to 1.26), 4/6 | 0.055 | **1.34 (1.15 to 1.55), 0/6** | 0.031 | **1.16 (1.07 to 1.27), 1/6** |
| 30 cm apart | 0.339 | 1.39 (0.93 to 2.82), 3/6 | 0.042 | 1.05 (0.90 to 1.25), 3/6 | 0.031 | 1.04 (0.93 to 1.16), 2/6 |
| 40 cm apart | 0.335 | 1.35 (0.84 to 2.77), 3/6 | 0.058 | 1.13 (0.82 to 1.75), 4/6 | 0.031 | 1.09 (0.93 to 1.31), 2/6 |
| 25 cm high | 0.210 | 1.26 (0.99 to 1.85), 1/6 | 0.045 | 1.06 (0.94 to 1.30), 5/6 | 0.029 | 1.11 (0.67 to 1.77), 2/6 |
| 90 cm high | 0.146 | 1.16 (0.66 to 2.27), 1/6 | 0.045 | 1.08 (0.94 to 1.29), 3/6 | 0.022 | 1.00 (0.79 to 1.26), 3/6 |
| 10° down | 0.109 | 1.02 (0.89 to 1.19), 3/6 | 0.053 | 0.97 (0.88 to 1.07), 3/6 | 0.035 | 1.06 (0.57 to 1.77), 2/6 |
| 30° up | 0.352 | 1.55 (0.95 to 3.03), 3/6 | 0.058 | **1.35 (1.06 to 1.75), 1/6** | 0.062 | **2.24 (1.50 to 3.34), 1/6** |
| 50° lens | 0.319 | **2.07 (1.18 to 3.76), 1/6** | 0.054 | **1.49 (1.19 to 1.90), 0/6** | 0.059 | **1.82 (1.26 to 2.65), 1/6** |
| 100° lens | 0.048 | **0.52 (0.31 to 0.88), 4/6** | 0.051 | 1.07 (0.98 to 1.17), 2/6 | 0.024 | 0.90 (0.66 to 1.18), 3/6 |
| 120° lens | 0.031 | **0.40 (0.23 to 0.70), 5/6** | 0.054 | 1.09 (0.94 to 1.25), 2/6 | 0.029 | 1.05 (0.85 to 1.29), 3/6 |

Bold: the range leaves out 1. Height also meets the second half of the decision rule in three places
(VO at both heights, VIO at 25 cm). No guideline is drawn from that: most of those drives differ from
the control by only a few percent, and for VIO at 25 cm the count and the average point in opposite
directions. Counting drives without looking at the size of the difference was a weak rule.

Error of a pose from tags alone, 70° lens, while driving: median, then 90th percentile (m).

| Distance | 0 to 2 m | 2 to 3 m | 3 to 4 m | 4 to 6 m | 6 to 9 m |
|---|---:|---:|---:|---:|---:|
| One tag | 0.005, 0.02 | 0.020, 0.04 | 0.027, 0.05 | 0.058, 0.61 | too few |
| Several | 0.010, 0.02 | 0.010, 0.02 | 0.009, 0.03 | 0.006, 0.07 | 0.018, 0.11 |

`python -m placement.report` prints all tables, also for the other lenses.

## Two devices on one robot

What if two Orange Pis with their own cameras each send a pose and the robot averages them? No new
rendering was needed: two of the setups above stand for two devices, each with a calibration error of
its own. Five setups that were not clearly worse than the control, on six drives, 480 pairs per row:

| | How alike the errors are (correlation) | Error of the average, against one device (90% range) | Better than both |
|---|---:|---:|---:|
| VIO, an IMU each | 0.26 | 0.72 (0.63 to 0.83) | 37% of pairs |
| VIO, one shared IMU | 0.41 | 0.78 (0.70 to 0.86) | 32% |
| VIO + tags, an IMU each | 0.35 | 0.79 (0.74 to 0.85) | 25% |
| VIO + tags, one shared IMU | 0.45 | 0.82 (0.77 to 0.87) | 22% |

- **Expect 20 to 30% less error than from one device picked at random**, a little more if each has its
  own IMU. Independent errors would give 0.71.
- **It isn't better than the better of the two** (1.02 to 1.30 times its error). A plain average is
  pulled off by the worse device, and nobody knows during a match which one that is. Weighting by each
  device's own uncertainty was not tried.
- **All these cameras face forward** and see much the same scene. A pair facing front and back should
  err less alike and see tags more often; that needs new renders. Nor does this show the other gain, one device
  carrying on when the other loses its way.

`python -m placement.fuse run DIR`, then `python -m placement.fuse report DIR`.

## Limits

- **Simulated.** Nothing here was checked on a real robot.
- **Six short drives** (at most 8 s, 3 to 12 m). With 33 comparisons at 90%, about three can stand
  out by chance. The guidelines rest on effects that show up in more than one mode or at more than one
  step of the same sweep. The ranges say how well these drives agree, not how every field behaves.
- **The robot isn't in its own view.** On a real robot, bumpers and mechanisms can cover part of the
  image, above all with wide lenses, low mounts and cameras tilted down.
- **The calibration errors are assumed** and equal for all setups. A wide lens is harder to calibrate,
  and cameras far apart are harder to hold still against each other, so both may do worse in practice.
- **One thing changed at a time.** Combinations, such as wide lenses on cameras 10 cm apart, weren't
  tried, nor were cameras that look sideways or backward.

## Running it

From `devTools/placement`, with the simulator's Python environment, the simulation library, and
`vioReplay` built (`./gradlew vio-core:installVioReplayWindowsx86-64Executable`):

```bash
../sim/.venv/Scripts/python -m placement.render   # about 3 h, goes on where it stopped
../sim/.venv/Scripts/python -m placement.score    # about 45 min
../sim/.venv/Scripts/python -m placement.report
```
