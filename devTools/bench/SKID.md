# Wheel slip compensation, with and without VIO

Everything with simulated drives was measured with commit [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31). The figures from real matches come from logs and have no VIO in them.

Should robot code compensate for slipping wheels as Orbit 1690 does
([Software Sessions part II, 27:54](https://www.youtube.com/watch?v=N6ogT5DjGOk&t=1674s)), can physics improve on it,
and does it help once VIO goes into WPILib's pose estimator?

**Yes for a swerve drive, in robot code.** In 28 real matches that were not used to tune it, a model with tire friction
cut the drift of wheel odometry over 5 s from 0.83 to 0.53 m; Orbit's rule reached 0.58 m. In the pose
estimator (simulated drives) it is worth about a third with tags alone, 1.4 cm while VIO works, and 28 to 34 % when VIO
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
| Wheels, no vision | 99.2 (172.9) | 61.2 (109.2) | | 55.1 (106.3) | | 65 (no trust) |
| Wheels + tags | 27.6 (66.0) | 22.5 (46.9) | 19.4 (47.2) | 20.4 (46.4) | 18.8 (47.0) | 66 |
| Wheels + VIO | 5.3 (10.0) | 4.4 (8.8) | 4.3 (8.8) | 4.1 (8.2) | 3.9 (8.1) | 64 |
| Wheels + VIO, deviations x 3 | 6.2 (10.8) | 5.2 (9.4) | 4.7 (9.2) | 4.8 (8.9) | 4.2 (8.6) | 64 |
| Wheels + tags + VIO | 5.4 (9.6) | 4.4 (7.6) | 4.4 (7.7) | 4.1 (7.7) | 4.2 (7.6) | 60 |
| Wheels + VIO that is out for 2 s of every 5 | 23.6 (41.2) | 16.4 (30.1) | 16.3 (30.2) | 17.1 (28.5) | 16.9 (28.6) | 62 |
| Wheels + tags + VIO that stops after 3 s | 24.2 (62.2) | 17.8 (46.6) | 16.6 (46.1) | 16.0 (45.1) | 16.0 (44.0) | 64 |
| VIO alone, as it arrives | 9.7 (23.1) | | | | | |
| VIO alone, moved on by its speed | 3.1 (10.3) | | | | | |
| VIO alone, at the time of its images | 2.4 (6.6) | | | | | |

- **With VIO working, the wheels only bridge its delay** (50 ms assumed). That is worth having: VIO alone is
  10 cm off for the moving robot. Moving VIO's pose on by its own speed does as well, 3.1 cm in the median, without any wheels.
- **These drives do not decide between Orbit's rule and friction;** the differences are small. The real matches do.
- **Less trust after a slip adds little,** most with tags alone.
- **With half the slip** (`--mild`), 16.4 becomes 13.3 cm with tags and 14.0 becomes 12.0 cm with gaps. With VIO working there
  is next to no gain: 3.6 to 3.4 cm.

### By time without a tag, and by path

The same 67 drives and draws, split by moment (`python -m pvbench.skid split`): median of the drives (90th percentile), cm. Slip-corrected is
friction with trust. A usable tag is a single one within 4 m, or two or more.

| Since the last usable tag | Share of the time | Tags, plain | Tags, slip-corrected | VIO, plain | VIO, slip-corrected |
|---|---:|---:|---:|---:|---:|
| Under 0.1 s | 62 % | 19.8 (42.7) | 10.6 (21.5) | 4.8 (7.6) | 3.5 (6.7) |
| 0.1 to 1 s | 17 % | 31.6 (45.1) | 17.4 (28.3) | 5.4 (9.8) | 4.0 (9.3) |
| 1 to 2 s | 8 % | 47.5 (73.6) | 27.6 (42.1) | 4.8 (9.7) | 3.8 (7.3) |
| 2 s or more | 13 % | 70.7 (126.4) | 42.0 (72.9) | 6.4 (12.9) | 4.0 (12.9) |

| Driving over 1 m/s | Drives | VIO as it arrives | VIO moved on by its speed | VIO, plain | VIO, slip-corrected |
|---|---:|---:|---:|---:|---:|
| Steady, straight (under 1 m/s² along, 0.5 across) | 43 | 14.7 (19.5) | 2.7 (7.2) | 5.5 (8.4) | 4.7 (7.2) |
| Straight, speeding up or braking (over 3 m/s² along) | 33 | 12.2 (14.8) | 4.1 (6.5) | 5.2 (9.0) | 4.0 (7.1) |
| Curve (2 to 4 m/s² across) | 47 | 15.1 (23.6) | 3.3 (7.8) | 5.5 (8.5) | 4.9 (7.9) |
| Tight curve (over 4 m/s² across) | 27 | 15.8 (21.5) | 4.1 (6.7) | 5.3 (7.3) | 4.4 (6.7) |

- **Moving VIO on by its speed is a straight line,** so it is best at a steady speed on a straight. In a tight curve, or while speeding up
  or braking, its error is half as large again, and slip-corrected wheels are about as good.
- The rows hold different drives: not every drive has every kind of moment.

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
