# Combining VIO With Other Odometry

Give the wheels and the gyro to WPILib's pose estimator in every loop, and VIO's poses as vision measurements. On a swerve drive, take the wheel slip out first with `SwerveSlipCompensator`. This page shows how, and how to add tags from other cameras or another tracker.

## What Each Source Is Good For

| Source | Good | Bad |
|---|---|---|
| **Wheels and gyro** | There at once, in every loop, whatever the cameras see | Slip and collisions add errors that never go away |
| **VIO** | Does not care about wheel slip. Drifts slowly, and not at all while it sees tags | Arrives late, by the time it takes to process the images. Stops if the coprocessor does |
| **AprilTags from other cameras** | A place on the field, without drift | Only while a tag is in view. Jumpy from far away |

Together, VIO keeps the pose right, and the wheels carry it over VIO's delay and through any gap.

## A Swerve Drive

```java
private final SwerveSlipCompensator slip = new SwerveSlipCompensator(moduleTranslations);
private final SwerveDrivePoseEstimator poseEstimator =
    new SwerveDrivePoseEstimator(kinematics, gyroAngle(), measuredPositions(), new Pose2d());

@Override
public void robotPeriodic() {
  poseEstimator.update(gyroAngle(), slip.update(gyroAngle(), measuredPositions()));
  for (var e : vio.getAllUnreadEstimates()) {
    if (e.onField()) {
      poseEstimator.addVisionMeasurement(
          e.estimatedPose().toPose2d(), e.timestampSeconds(), slip.adjustStdDevs(e.stdDevs()));
    }
  }
}
```

- **`moduleTranslations`** are the ones you give to `SwerveDriveKinematics`, in the same order.
- When you reset the pose, give the estimator the compensated positions: `poseEstimator.resetPosition(gyroAngle(), slip.getModulePositions(), pose)`. With the measured ones, the pose jumps in the next loop. `resetPose(pose)` needs no positions.
- When you zero the gyro or the encoders, call `slip.reset(gyroAngle(), measuredPositions())` right after it. Then reset the estimator with `resetPosition`, as above.
- Log `slip.isSlipping()` to see where your robot loses its grip.

`SwerveSlipCompensator` is only in the Java library so far. Like `PhotonVio`, it needs {ref}`this project's own build of PhotonLib <docs/vio/robot-code:Using VIO in Robot Code>`.

### What the Compensator Does

It takes the part that turning causes out of each module's motion. What is left must be the same for all modules, because the robot moves in one piece. Then it uses two things we know about tires:

1. A driven wheel that slips turns too fast. So the slower modules count for more: one that is 0.4 m/s faster than the slowest counts about a third as much.
2. Friction limits how hard tires can push. Between tread and carpet that is about 1.1 g. The estimated speed cannot change faster than that, even if all wheels spin at once.

During a slip and for a quarter of a second after it, `adjustStdDevs` divides the standard deviations of x and y by 3, so that vision corrects what is left sooner.

Comparing the modules is an idea of team Orbit 1690, from their [software sessions](https://www.youtube.com/watch?v=N6ogT5DjGOk&t=1674s). They leave out modules that are much faster than the slowest. The friction limit is our addition.

It cannot see a robot that is pushed, that slides with its wheels stopped, or that is held in place while all its wheels keep spinning. Only VIO or tags correct those.

For a slippery floor or very grippy wheels, give another friction coefficient first: `new SwerveSlipCompensator(1.3, moduleTranslations)`. Choose it rather too high than too low. When it is too low, the pose lags behind hard starts and stops.

## A Tank Drive

Use `DifferentialDrivePoseEstimator` in the same way, without the compensator: two sides are not enough to tell which one slips. Take the heading from the gyro, never from the wheels. If the wheels slip a lot, follow VIO more closely, as the next section shows.

## How Closely the Estimator Follows VIO

WPILib's estimator moves its pose part of the way to every measurement. How far depends only on two numbers: the standard deviation you gave the estimator for its own state (0.1 m if you gave none), and the one that comes with the measurement.

part of the way = state / (state + measurement)

| Measurement's standard deviation, with 0.1 for the state | Moves, per measurement |
|---:|---:|
| 0.03 m | 77 % |
| 0.1 m | 50 % |
| 0.3 m | 25 % |
| 0.9 m | 10 % |

- The estimator does not know how much time has passed: thirty measurements a second pull thirty times. That is why even large standard deviations follow VIO closely.
- To follow VIO more closely, give the estimator a larger state standard deviation. For less, multiply VIO's, by 2 or 3 to begin with.

## Adding Other Sources

Wheels, or unpowered odometry wheels in their place, go into `update`. Everything that gives a finished pose goes into `addVisionMeasurement`: `PhotonPoseEstimator`, another vendor's camera, or a headset.

Add measurements in the order they were taken. When WPILib's estimator gets one that is older than the last, it throws the newer ones away. Two sources with different delays would keep erasing each other's corrections. So collect them in each loop and sort them:

```java
record Measurement(Pose2d pose, double time, Matrix<N3, N1> stdDevs) {}

var all = new ArrayList<Measurement>();
for (var e : vio.getAllUnreadEstimates()) {
  if (e.onField()) {
    all.add(new Measurement(e.estimatedPose().toPose2d(), e.timestampSeconds(), e.stdDevs()));
  }
}
// ... add the other sources' measurements to the list ...
all.sort(Comparator.comparingDouble(Measurement::time));
for (var m : all) {
  poseEstimator.addVisionMeasurement(m.pose(), m.time(), slip.adjustStdDevs(m.stdDevs()));
}
```

This sorts within one loop. If one source is always later than the other, its measurements still erase newer ones. The {ref}`code for two coprocessors <docs/vio/combining-odometry:Two Coprocessors With VIO>` adds those again.

For every source, check that:

- It is on the field. Skip VIO's poses while `onField()` is false. Skip a headset's until it has been placed.
- It means the same point of the robot, the center on the floor, and the same origin, the blue corner.
- Its time is when the image was taken, on the FPGA's clock. Phoenix has its own clock: convert with `Utils.currentTimeToFPGATime`.
- No tag counts twice. VIO uses the tags in its left camera. Leave that camera out of `PhotonPoseEstimator`.
- It does not contain your wheels. Do not feed back a pose that another estimator already fused with the same wheel odometry.

:::{note}
Phoenix's generated swerve code has a pose estimator of its own, which takes the module positions itself, so the compensator cannot go in between. Run a second `SwerveDrivePoseEstimator` on the `ModulePositions` and `RawHeading` from `getState()`. We have not tested this.
:::

## Two Coprocessors With VIO

A second coprocessor with VIO, whose cameras look out of the other side of the robot, is worth it for safety. While both work, the pose is hardly better than with one. When one stops or loses its place, the other keeps the pose right.

{ref}`Set up both <docs/vio/robot-code:VIO on Two Coprocessors>`, then give both to the same estimator:

```java
record Measurement(Pose2d pose, double time, Matrix<N3, N1> stdDevs) {}

private static final double MAX_STD_DEV = 0.1; // m
private final List<PhotonVio> vios = List.of(new PhotonVio("otter-front"), new PhotonVio("otter-rear"));
private final List<Measurement> recent = new ArrayList<>();

private void addVio() {
  double oldest = Double.POSITIVE_INFINITY;
  for (var vio : vios) {
    for (var e : vio.getAllUnreadEstimates()) {
      var std = e.stdDevs();
      if (!e.onField() || Math.max(std.get(0, 0), std.get(1, 0)) > MAX_STD_DEV) continue;
      recent.add(new Measurement(e.estimatedPose().toPose2d(), e.timestampSeconds(), std));
      oldest = Math.min(oldest, e.timestampSeconds());
    }
  }
  recent.removeIf(m -> m.time() < Timer.getFPGATimestamp() - 1);
  recent.sort(Comparator.comparingDouble(Measurement::time));
  for (var m : recent) {
    // Also the newer ones from earlier loops, which a late one erases
    if (m.time() >= oldest) {
      poseEstimator.addVisionMeasurement(m.pose(), m.time(), slip.adjustStdDevs(m.stdDevs()));
    }
  }
}
```

- Leave out the poses VIO is unsure of, as `MAX_STD_DEV` does. WPILib's estimator follows them more than it should, so a coprocessor that is lost would drag the good one along. Do this only with AprilTags on: without them, VIO grows less sure all the time, and in the end all its poses would be left out.
- Clear `recent` when you reset the pose. Otherwise the old poses pull it back.
- A VIO that is wrong but sure still does harm. If the two disagree by more than half a meter, show it on your dashboard.

## What We Measured

To test the compensator on real matches, we rebuilt the wheel odometry of team 3467's 2026 matches from their logs and compared it with the AprilTags. In the 28 matches that we did not use to choose its settings, the wheels were off by this much after 5 seconds:

| | Median error | Better than plain in |
|---|---:|---:|
| Plain wheel odometry | 83 cm | |
| Orbit 1690's rule | 58 cm | 23 of 28 |
| `SwerveSlipCompensator` | 53 cm | 28 of 28 |

This is one robot, and it spins its wheels a lot. Expect less from it on a robot that slips less.

We also ran everything together in WPILib's estimator, on 67 simulated swerve drives. Median error of the position, with the worst 1 drive in 10 in parentheses:

| The estimator gets | Plain | With the compensator |
|---|---:|---:|
| Wheels only | 99 cm (173) | 55 cm (106) |
| Wheels and tags | 28 cm (66) | 19 cm (47) |
| Wheels and VIO | 5.3 cm (10) | 3.9 cm (8) |
| Wheels and VIO, which is out for 2 of every 5 seconds | 24 cm (41) | 17 cm (29) |
| Wheels, tags, and VIO that stops after 3 seconds | 24 cm (62) | 16 cm (44) |

- While VIO works, the wheels matter little. They carry the pose over VIO's delay, for which we assumed 50 ms. That is still worth having: used directly, VIO's pose was 10 cm off while the robot moved. Moving it on by VIO's own speed did as well without wheels: 3.1 cm (10).
- The compensator is for when VIO fails. If your robot slips only half as much, it gains next to nothing while VIO works, and 2 to 3 cm of about 14 cm when VIO drops out.

For two coprocessors, we ran 10 simulated swerve drives with a second pair of cameras facing backward. All used the compensator. Median error, with the worst 1 drive in 10 in parentheses:

| | One coprocessor | Both, simply added | Both, as in the code above |
|---|---:|---:|---:|
| Both work | 4 cm (8 to 12) | 4.3 cm (7) | 4.1 cm (5) |
| One stops after 3 seconds | 52 to 53 cm (66) | 4.8 cm (9) | 5.7 cm (11) |
| Each is out for 2 of every 5 seconds, in turn | 13 to 18 cm (21 to 28) | 4.3 cm (10) | 5.0 cm (8) |

If the second coprocessor's poses arrive 50 ms later than the first's, simply adding them can be worse than using one coprocessor alone. Ten drives are few, so take these numbers as a rough guide. [More about this test](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/TWOVIO.md)

The simulated drives were measured with commit [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31).

No recording has both wheels and VIO, so the wheels here are a model: true motion with the slip from the real matches added. [The write-up](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/SKID.md) has the details.
