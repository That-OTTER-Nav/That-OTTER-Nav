# Wheel slip compensation, with and without VIO (2026-12-31)

Should robot code compensate for slipping wheels as Orbit 1690 does
([Software Sessions part II, 27:54](https://www.youtube.com/watch?v=N6ogT5DjGOk&t=1674s)), can physics improve on it,
and does it help once VIO goes into WPILib's pose estimator?

**Yes for a swerve drive, in robot code.** In 28 real matches that were not used to tune it, a model with tire friction
cut the drift of wheel odometry over 5 s from 0.83 to 0.53 m; Orbit's rule reached 0.58 m. In the pose
estimator (simulated drives) it is worth about a third with tags alone, 1.4 cm while VIO works, and a third when VIO
drops out. It is insurance for VIO, not a better VIO.

It is in PhotonLib as `SwerveSlipCompensator` (Java), and
[Combining VIO With Other Odometry](../../docs/source/docs/vio/combining-odometry.md) tells teams how to use it.

## The methods

All start by taking the part that turning causes, gyro rate times module position, out of each module's motion. What is
left must be the same for all modules.

- **Orbit's rule:** if the fastest module is over 1.5 times the slowest, and over 0.3 m/s faster, leave the fast ones
  out of the average. The idea is Orbit's; the numbers are ours. Ratios of 1.3, 1.5 and 2 came out about equal.
- **Friction** (ours):
  1. A driven wheel that slips turns too fast, so slower modules count for more: the weight is
     exp(-(speed - slowest) / 0.4 m/s). There is no threshold to jump across.
  2. Tires cannot push harder than friction, so the estimated velocity on the field changes by at most 1.1 g times the
     loop time. This also catches all wheels spinning together, which comparing modules cannot.
- **Trust:** for 0.25 s after a slip, trust the odometry less.

It needs only the encoders and the gyro. WPILib's estimator needs no change: `update` gets the module positions of a
robot that moved as compensated. WPILib cannot change its trust in the wheels while running, but only the ratio
to the vision deviations counts, so those are divided by 3 instead.

It cannot see a robot that is pushed, slides with its wheels stopped, or keeps spinning all wheels against an
obstacle. A tank drive has no redundant modules, so this does not apply to it.

## Real matches: wheels against AprilTags

Team 3467, 2026, 53 logs with every module at 250 Hz. The two numbers of the friction model were chosen on 25 matches from
two events. Over 5 s, median of the matches:

| | Drift, 28 other matches | Of the displacement | Better than plain in | Drift, all 53 |
|---|---:|---:|---:|---:|
| Plain (WPILib) | 0.83 m | 22.4 % | | 0.82 m |
| Orbit's rule | 0.58 m | 15.9 % | 23 | 0.59 m |
| Friction | 0.53 m | 14.1 % | 28 | 0.52 m |

- **Friction beats Orbit's rule in 26 of the 28,** by about 10 %. Most of the gain over plain odometry is Orbit's idea.
- **The numbers are not critical.** Limits of 1.0 and 1.1 g differ by 1 cm. We took the higher one, because a limit that is too low lags
  behind hard starts.
- **It is not just a wheel-size correction.** The true path is 0.99 of the measured length (plain: 0.89), and the best wheel size
  for each match improves it only to 0.51 m.
- **This robot spins its wheels a lot.** Others may gain less.
- **One team only.** Of a second team's logs (2204, 2024), 5 matches had enough tags. They decide nothing.
- The tags' own error, about 10 cm, is in all these figures.

### Tried and left out

- **A tire model that solves for the forces of all wheels:** worse than Orbit's rule. It sides with the majority, and
  often most wheels spin.
- **The accelerometer,** to predict the velocity: worse. The logs have it only once per loop.
- **Trusting fast wheels more while braking,** when a slipping wheel is too slow: no gain.
- **Motor currents:** did not tell slipping wheels from others.
- **Orbit-style distrust after a blow over 2 g:** weak support in the logs, and it needs one more sensor.

## In WPILib's pose estimator

67 simulated swerve drives, WPILib's `SwerveDrive4PoseEstimator` at 50 Hz, each with three random draws of the slip. RMSE
of the position the robot has at each moment, in cm: median (90th percentile).

| Estimator gets | Plain | Orbit | Orbit, trust | Friction | Friction, trust | Last better than plain in |
|---|---:|---:|---:|---:|---:|---:|
| Wheels, no vision | 101.4 (172.9) | 62.3 (109.2) | | 56.5 (107.0) | | 65 (no trust) |
| Wheels + tags | 27.6 (66.3) | 22.5 (50.2) | 20.1 (49.0) | 20.2 (50.6) | 18.8 (47.4) | 65 |
| Wheels + VIO | 5.8 (12.2) | 4.9 (11.3) | 4.7 (11.2) | 4.5 (11.1) | 4.4 (11.0) | 61 |
| Wheels + VIO, deviations x 3 | 6.7 (12.9) | 5.4 (11.8) | 5.0 (11.5) | 5.0 (11.3) | 4.5 (11.1) | 62 |
| Wheels + tags + VIO | 5.7 (10.3) | 4.6 (8.4) | 4.8 (8.3) | 4.5 (8.4) | 4.4 (8.2) | 58 |
| Wheels + VIO that is out for 2 s of every 5 | 24.3 (42.6) | 16.2 (34.0) | 16.2 (33.9) | 16.6 (32.4) | 16.4 (32.2) | 62 |
| Wheels + tags + VIO that stops after 3 s | 25.5 (62.6) | 17.8 (47.3) | 16.6 (44.7) | 16.0 (46.4) | 16.3 (43.3) | 63 |
| VIO alone, as it arrives | 11.3 (28.0) | | | | | |
| VIO alone, moved on by its speed | 3.6 (15.4) | | | | | |

- **With VIO working, the wheels only bridge its delay** (50 ms assumed). That is worth having: VIO alone is
  11 cm behind the moving robot.
- **These drives do not decide between Orbit's rule and friction;** the differences are small. The real matches do.
- **Less trust after a slip adds little,** most with tags alone.
- **With half the slip** (`--mild`), 16.4 becomes 13.5 cm with tags and 14.7 becomes 12.1 cm with gaps. With VIO working there
  is no gain: 3.9 cm either way.

## What is modeled

- **The wheels.** No recording has wheels and VIO together. Each module gets the errors of a real module at
  similar speed and turning, from the matches above, and all share some extra slip.
- **The match with reality is rough.** The amounts of slip were set to come near the measured drift, but one setting cannot meet all three:

  | Drift, of the displacement | Plain | Orbit | Friction |
  |---|---:|---:|---:|
  | Simulated | 24.6 % | 15.1 % | 15.0 % |
  | Measured, all 53 matches | 22.5 % | 16.5 % | 14.4 % |

  So these drives overstate the gain over plain odometry somewhat.
- **The modules' errors are taken relative to the friction estimate,** because the true motion of the real robot is not known
  closely enough. That may favor the friction model here. The comparison with the tags does not have this problem.
- **VIO is our real output** on the rendered images with default settings, tag map included, at most 30 poses a second.
- **Assumed:** 50 ms delay, and VIO deviations of 3 cm and 0.01 rad. The gyro is a simulated Pigeon 2.
- One run of VIO per drive.

## To repeat it

`python -m pvbench.skid`: see [skid.py](pvbench/skid.py). It needs `devTools/datasets` on the Python path and the logs of
[WHS-FRC-3467](../datasets/README.md), which have no license and are not redistributed here. One of its tests and one of
`SwerveSlipCompensator`'s use the same numbers, so that the two stay the same.
