# Two coprocessors with VIO, looking out of opposite sides

Does a second coprocessor, with its own cameras and VIO facing backward, improve the pose when both go into WPILib's
estimator with `addVisionMeasurement`? The user guide has the [advice](../../docs/source/docs/vio/combining-odometry.md);
this is the evidence.

**In short:** while both work, the usual error stays at about 4 cm. What the second one buys is safety. If either stops, the
error stays near 5 cm instead of growing to half a meter. But plain `addVisionMeasurement` lets a lost VIO drag a good one
along, so leave out poses that VIO itself is unsure of.

## Results

Measured before the two [changes to VIO](#what-changed-in-vio) that came out of this, and not repeated since.

Ten simulated matches, 4 to 34 s each. Error of the robot's position (RMSE of a drive): median, with the 90th percentile in
parentheses. The change is from the mean of the two coprocessors alone, over drives, with its 95 % range.

| Both work | Error (cm) | Change |
|---|---:|---:|
| Front only | 5.5 (28.4) | |
| Rear only | 4.1 (47.4) | |
| Both | 4.1 (38.1) | -14 % (-26 to -1) |
| Both, deviations x 3 | 4.0 (26.6) | -27 % (-41 to -14) |
| Both, squared deviations x 3 (below) | 4.0 (13.6) | -40 % (-60 to -18) |
| Front only, poses with a deviation over 10 cm left out | 6.3 (15.2) | |
| Rear only, the same | 4.2 (31.0) | |
| **Both, the same** | **4.1 (8.4)** | -48 % (-65 to -25), from the two rows above |
| The front's poses, each given twice | 5.4 (28.9) | -1 % (-2 to 0), from front only |

| One is out | Front only | Rear only | Both | Both, unsure poses left out |
|---|---:|---:|---:|---:|
| Stops for good after 3 s (either one) | 60.5 (75.8) | 50.0 (72.9) | 4.8 (37.9) | 5.6 (19.3) |
| Each out for 2 s of every 5, in turn | 14.1 (37.2) | 18.6 (44.6) | 4.4 (35.1) | 5.1 (14.1) |

| The rear's poses arrive after 100 ms, the front's after 50 | Error (cm) | Change |
|---|---:|---:|
| Both | 5.9 (49.4) | +18 % (+3 to +37) |
| Both, newer poses added again after a late one | 4.8 (22.4) | -26 % (-54 to +5) |
| Both, that and unsure poses left out | 4.5 (9.9) | -40 % (-62 to -11) |

- **It is the second view that helps,** not the second measurement: the same poses given twice change nothing. The errors of
  the two VIOs are unrelated (correlation 0.00).
- **Both together rarely beat the better one:** in 3 of 10 drives. But you do not know beforehand which one that will be.
- **In 3 of 10 drives one VIO, or both, was far off for a while:** by 1 to 2 m at worst, after losing sight of the tags or because of a bad
  first place on the field. Those drives make the 90th percentiles, and most of the average change.
- **WPILib's estimator follows an unsure VIO too much.** It moves by state / (state + measurement) with deviations, where a
  Kalman filter has their squares. In `teleop_2025_welded_reef/v00` the rear VIO said 94 cm and was 136 cm off. Each of
  its poses still moved the estimate by 10 %, and the error went from 2.9 cm with the front only to 15.4 cm. Giving it
  deviation² / 0.1 m makes it a Kalman filter's share; leaving out unsure poses does better here and is simpler.
- **The 10 cm limit was chosen on these drives.** 5 cm does as well (9.4 at the 90th percentile), 20 cm does not (28.2). It
  cannot find a VIO that is wrong but sure: in `auto_trace_2024/v00` the front was still 44 cm off when it said 6 cm.
- **A later second coprocessor does harm** if its poses are simply added: WPILib's estimator throws away the newer poses of
  the other one each time. Adding them again repairs that.
- **A place on the field comes sooner:** 0.6 s after the start on average with both, 1.5 s with the front and 0.9 s with the rear.
- **With half the wheel slip** (`--mild`) the changes are about the same, and one that stops costs 33 to 39 cm instead of 50 to 61.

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
`teleop_2026_hard_bumps/v00` was up to 0.9 m off too; that one was not traced.

## What changed in VIO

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
  IMU can have drifted since the cameras last agreed, it takes 20 (1 s): that is for a robot which passes straight on at a steady
  speed, and looks the same otherwise. After 50 it recovers in any case. `--fusion recovery_check=0` is the old way.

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
