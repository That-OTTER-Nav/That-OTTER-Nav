# Two coprocessors with VIO, looking out of opposite sides

Does a second coprocessor, with its own cameras and VIO facing backward, improve the pose when both go into WPILib's
estimator with `addVisionMeasurement`? The user guide has the [advice](../../docs/source/docs/vio/combining-odometry.md);
this is the evidence.

**In short:** while both work, the usual error stays at about 4 cm. What the second one buys is safety. If either stops, the
error stays near 5 cm instead of growing to half a meter. But plain `addVisionMeasurement` lets a lost VIO drag a good one
along, so leave out poses that VIO itself is unsure of.

## Results

With the two [changes to VIO](#what-changed-in-vio) that came out of the first run of this test.

Ten simulated matches, 4 to 34 s each. Error of the robot's position (RMSE of a drive): median, with the 90th percentile in
parentheses. The change is from the mean of the two coprocessors alone, over drives, with its 95 % range.

| Both work | Error (cm) | Change |
|---|---:|---:|
| Front only | 5.4 (22.3) | |
| Rear only | 4.1 (11.3) | |
| Both | 4.2 (14.1) | -17 % (-28 to -6) |
| Both, deviations x 3 | 4.0 (8.2) | -30 % (-43 to -16) |
| Both, squared deviations x 3 (below) | 4.0 (6.2) | -40 % (-60 to -19) |
| Front only, poses with a deviation over 10 cm left out | 6.3 (14.8) | |
| Rear only, the same | 4.2 (31.0) | |
| **Both, the same** | **4.1 (6.3)** | -49 % (-66 to -27), from the two rows above |
| The front's poses, each given twice | 5.4 (22.6) | -1 % (-2 to 0), from front only |

| One is out | Front only | Rear only | Both | Both, unsure poses left out |
|---|---:|---:|---:|---:|
| Stops for good after 3 s (either one) | 50.5 (65.7) | 50.0 (72.8) | 4.7 (15.6) | 5.6 (12.7) |
| Each out for 2 s of every 5, in turn | 14.0 (30.9) | 18.3 (28.5) | 4.4 (21.9) | 5.1 (7.9) |

| The rear's poses arrive after 100 ms, the front's after 50 | Error (cm) | Change |
|---|---:|---:|
| Both | 5.9 (17.4) | +12 % (-3 to +32) |
| Both, newer poses added again after a late one | 4.7 (17.2) | -20 % (-50 to +9) |
| Both, that and unsure poses left out | 4.5 (8.4) | -31 % (-56 to -7) |

What the changes to VIO did here, 90th percentile (cm). The medians moved by 0.3 at most, except that a front VIO which stops after 3 s went from 60.5 to 50.5:

| | Before | After |
|---|---:|---:|
| Front only | 28.4 | 22.3 |
| Rear only | 47.4 | 11.3 |
| Both | 38.1 | 14.1 |
| Both, unsure poses left out | 8.4 | 6.3 |

Two drives account for it: `auto_trace_2024/v00` (front alone 85.8 to 24.4, both 49.7 to 14.0) and `teleop_2026_hard_bumps/v00` (rear alone 51.2 to 7.3,
both 36.8 to 11.0). The other eight moved by 0.1 at most.

- **It is the second view that helps,** not the second measurement: the same poses given twice change nothing. The errors of
  the two VIOs are unrelated (correlation 0.01).
- **Both together rarely beat the better one:** in 4 of 10 drives. But you do not know beforehand which one that will be.
- **In 3 of 10 drives one VIO, or both, was far off for a while:** by 0.4 to 1.6 m at worst. Those drives make the 90th percentiles, and most of the
  average change.
- **WPILib's estimator follows an unsure VIO too much.** It moves by state / (state + measurement) with deviations, where a
  Kalman filter has their squares. In `teleop_2025_welded_reef/v00` the rear VIO said 94 cm and was 136 cm off. Each of
  its poses still moved the estimate by 10 %, and the error went from 2.9 cm with the front only to 15.4 cm. Giving it
  deviation² / 0.1 m makes it a Kalman filter's share; leaving out unsure poses does better here and is simpler.
- **The 10 cm limit was chosen on these drives.** 5 and 20 cm do as well (5.8 and 6.4 at the 90th percentile). It
  cannot find a VIO that is wrong but sure: in `teleop_2026_hard_bumps/v00` the front was up to 25 cm off when it said 9 cm, and 86 cm off when it said 24 cm.
- **A later second coprocessor can do harm** if its poses are simply added: WPILib's estimator throws away the newer poses of
  the other one each time. Adding them again repairs that.
- **A place on the field comes sooner:** 0.6 s after the start on average with both, 1.5 s with the front and 0.9 s with the rear.
- **With half the wheel slip** (`--mild`) the changes are about the same, and one that stops costs 32 to 33 cm instead of 50.

## How it was made

- **The drives** are from the [simulated library](../sim/README.md): two or fewer of each kind, 3 of them hard matches with
  collisions and bumps. Their images were rendered again with the stereo pair turned by 180° about the robot's center. Motion,
  opponents, lenses and light are the same.
- **Two VIOs** run by themselves on the two pairs, with the default settings and AprilTags, at 20 pairs a second. Both get the same IMU
  readings, as from one IMU over the network. Each pair has calibration errors of its own.
- **WPILib's `SwerveDrive4PoseEstimator`** gets both, each pose with the deviations VIO publishes. Underneath are slipping
  wheels with `SwerveSlipCompensator`, as in [SKID.md](SKID.md), 3 draws of the slip per drive.
- **Scored from when both have a place on the field,** so the time in which only one has is not counted in favor of two.

## Why a VIO was far off

This is about the first run, before the changes to VIO.

The simulation itself was checked first, and is consistent on all ten drives:

- **One IMU, one robot pose.** Both sides have the same readings, the same body frame and the same true path.
- **Camera offsets.** Each rear pair is the front one turned by 180° about the robot's center, to rounding. With the true
  offsets, tags in `auto_trace_2024/v00` project to where they were detected, to about 0.1 px on average.
- **The IMU fits the motion.** Integrated for one second from the true state, the ideal IMU ends within about 1 cm (median) and 0.1° (worst).
- **No robot reaches into a camera.** One touches ours by 13 cm for 0.1 s, in `auto_2025_welded_coral/v04`.

With perfect calibration, a perfect IMU and the true start, but no tags, the front VIO of `auto_trace_2024/v00` stays within 4.5 cm
of the truth. The errors come from VIO:

| Drive | What happened | How we know |
|---|---|---|
| `auto_trace_2024/v00`, front, 2.1 m | Its first tags are 14 m away and 14 px wide. One such view gives the heading to about 10°, and the first one put the robot 2.1 m off. The next ones are wrong to the same side, but VIO counts them as independent: after 0.3 s it said 1.7° and 41 cm, and was 5.5° and 1.3 m off. So it corrects itself only slowly, until a third tag comes into view | With perfect sensors it is still up to 0.95 m off with tags, and 4.5 cm without |
| `teleop_2026_hard_bumps/v00`, rear, 3.1 m | An opponent fills the view. VIO rejects the motion it sees against that robot, rightly, but after 5 rejections in a row its recovery rule takes it as the truth. Then the view is lost, and it goes on with a wrong speed | Without that rule (`--fusion relocalize_after_rejections=100000`) the worst error is 0.65 m |
| `teleop_2025_welded_reef/v00`, rear, 1.6 m | Dark, blank walls: almost nothing to follow for 5 s, so it lives on the IMU. It says so: 1.1 m | Tracked features |

The blank walls are the simulation's: a real field has far more to follow. So nothing was changed for that one. The front VIO of
`teleop_2026_hard_bumps/v00` was up to 0.9 m off too. There the filter added up the IMU's readings wrongly
around each image: it held the last reading up to the image's time, then used the mean of the last and the next reading for
the rest of the interval. In a collision two readings 10 ms apart differ by up to 100 m/s², and that left a speed error of up
to 0.5 m/s, which the filter did not know of. This is fixed (below); the tables above are from before that fix.

## What changed in VIO

- **An image no longer changes what the IMU adds up to** (`Eskf::PropagateTo`). Up to the image's time, the readings are taken on the line
  between the last one and the next. If the next one is not there yet, the last one is held, and what that left out is added when it comes.
  On 8 drives with 4 IMUs each, the error on the floor is x0.89 and in height x0.80 (geometric means). It is the slow IMU that gains: navX2 at
  100 readings per second x0.71, Pigeon 2 x1.00. The front VIO of `teleop_2026_hard_bumps/v00` goes from 22 to 5 cm (RMS), and is no longer
  more than 3 deviations off. Single runs also get worse: at most from 2.3 to 3.6 cm, and from 6.1 to 8.7 cm while a VIO saw nothing for
  3.8 s and said so. On EuRoC's V1_03 the error goes from 5.3 to 4.4 cm, and 9 of the cameras' motions are rejected instead of 65.
- **Far tags are solved together with what the filter knows** (`TagLocalizer::LocalizeNear`). Before, each image's tags gave a pose of their
  own, which was then averaged in. From far away that pose leans to one side. Now the tags' corners are weighed at the filter's own pose, so the
  tilt that gravity gives and the pose so far have their say. `--tag-rounds 0` is the old way.
- **Recovery checks what the cameras follow** (`Eskf::ShouldRecover`). It exists because a VIO whose own speed is wrong would otherwise never
  accept the cameras again. A wrong speed looks different from another robot in view:

| Of the rejected motions | Own speed is wrong | Another robot in view |
|---|---:|---:|
| Camera's rotation against the gyro's, per image | up to 0.3° | up to 5.9° |
| Change of the difference in speed, over 5 images | 0.2 m/s, at most 0.6 | 1.9 m/s |

  So only motions that turn as the gyro does and differ from VIO's speed by the same amount count towards the 5. If they differ by more than the
  IMU can have drifted since the cameras last agreed, they must go on for 1 s: that is for a robot which passes straight on at a steady
  speed, and looks the same otherwise. After 2.5 s it recovers in any case. `--fusion recovery_check=0` is the old way.
  Until 2026-12-31 these two were 20 and 50 images, which is the same at 20 pairs a second. At 60, a third of a second was enough, and in two
  simulated matches without other robots (`spike_2024/v07` and `v09`) VIO took over a wrong speed from the cameras. With tags they were
  off by 56.4 and 62.4 cm, and are now by 1.8 and 0.7 cm.
  Waiting longer costs something when VIO's own speed is the wrong one: of the ten hard matches, each with and without tags, 17 of 20 runs stayed
  the same, and without tags `teleop_2026_hard_bumps/v03` went from 21.5 to 62.3 cm, `v02` from 44.0 to 22.9 cm and
  `teleop_2024_hard_trace/v00` from 43.6 to 45.6 cm. On EuRoC, TUM-VI and PennCOSYVIO nothing changed (21 recordings, two settings).

Eight drives at 20 pairs a second, five hard and three ordinary. RMSE of the position from the second image on the field, with the largest error in parentheses:

| Drive | Before (cm) | After (cm) |
|---|---:|---:|
| `auto_trace_2024/v00`, front | 97 (229) | **26 (39)** |
| `teleop_2026_hard_bumps/v00`, rear | 56 (321) | **19 (66)** |
| the same, front | 31 (92) | 31 (92) |
| `teleop_2025_welded_reef/v00`, rear | 49 (161) | 49 (161) |
| `teleop_2026_hard_bumps/v01`, rear | 2.2 (12) | 2.2 (12) |
| `teleop_2024_hard_trace/v01`, rear | 5.1 (16) | 5.2 (17) |
| `auto_2026_welded_tower/v01`, front | 4.4 (12) | 4.2 (13) |
| `auto_2025_welded_coral/v07`, front | 4.3 (7) | 4.4 (7) |

In the first, the error was 4.2 times the published deviation (median) and is now 0.8 times. On EuRoC's five flights with recoveries (V1_02, V1_03, V2_01 to
V2_03, 22 in all) nothing changes: every one still happens, at the same image. The limits were chosen on the hard bumps drive and
checked on EuRoC. Only one drive has another robot that sets the old rule off, so how well this works in real matches is open.

## What this does not show

- **Ten drives are few.** The ranges are wide, and the hard matches are only 3.
- One run of VIO per side and drive, although runs scatter by about 12 %.
- The wheels are a model, and nothing here ran on two real coprocessors. Delays are assumed, and constant.
- Both pairs take their images at the same moments. Real ones would not, which should help a little.
- The rear pair never loses its images, except where the table says so.

## To repeat it

`python -m pvbench.twovio render`, `run`, then `fuse`: see [twovio.py](pvbench/twovio.py). Rendering needs Isaac Sim and takes
3 to 14 minutes a drive. `fuse` needs the cache of [`pvbench.skid`](SKID.md#to-repeat-it).
