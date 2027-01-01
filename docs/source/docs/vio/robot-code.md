# Using VIO in Robot Code

PhotonLib's `PhotonVio` class receives VIO's poses, and {ref}`sends the IMU's readings <docs/vio/imu:Sending IMU Readings>`. Create one for each coprocessor that runs VIO, with the coprocessor's hostname:

```{eval-rst}
.. tab-set-code::

    .. code-block:: java

        private final PhotonVio vio = new PhotonVio("thatotternav");

    .. code-block:: c++

        photon::PhotonVio vio{"thatotternav"};

    .. code-block:: python

        self.vio = PhotonVio("thatotternav")
```

`thatotternav` is the default, and you can leave it out. If you renamed the coprocessor, give its new name, spelled exactly as under **Settings → Network**. If That OTTER Nav does not manage the network there, or runs on your own computer, it is the operating system's name for the device. A device updated from PhotonVision may still be called `photonvision`.

:::{note}
`PhotonVio` is only in this project's own PhotonLib. {ref}`Install it <docs/programming/photonlib/adding-vendordep:Installing PhotonLib>` in place of the original. The Python version has no release yet: build it from `photon-lib/py`.
:::

## Adding VIO to a Pose Estimator

VIO's estimates go into WPILib's pose estimator as vision measurements:

```{eval-rst}
.. tab-set-code::

    .. code-block:: java

        @Override
        public void robotPeriodic() {
          poseEstimator.update(gyroAngle, wheelPositions);
          for (var e : vio.getAllUnreadEstimates()) {
            if (e.onField()) {
              poseEstimator.addVisionMeasurement(
                  e.estimatedPose().toPose2d(), e.timestampSeconds(), e.stdDevs());
            }
          }
        }

    .. code-block:: c++

        void RobotPeriodic() override {
          poseEstimator.Update(gyroAngle, wheelPositions);
          for (const auto& e : vio.GetAllUnreadEstimates()) {
            if (e.onField) {
              poseEstimator.AddVisionMeasurement(
                  e.estimatedPose.ToPose2d(), e.timestamp, e.stdDevs);
            }
          }
        }

    .. code-block:: python

        def robotPeriodic(self):
            self.poseEstimator.update(gyroAngle, wheelPositions)
            for e in self.vio.getAllUnreadEstimates():
                if e.onField:
                    self.poseEstimator.addVisionMeasurement(
                        e.estimatedPose.toPose2d(), e.timestampSeconds, e.stdDevs)
```

- Always check `onField`. Until VIO has seen a tag, or with AprilTags off, the pose is measured from where VIO started. Giving that to a pose estimator would throw the robot across the field.
- Call it once per loop. It hands out each estimate once, and keeps only the latest 20.
- If the estimator follows VIO too closely, multiply the standard deviations, by 2 or 3 to begin with. WPILib treats every measurement as independent, but successive VIO poses share their errors.
- If you use `PhotonPoseEstimator` too and VIO uses AprilTags, the same tags count twice. VIO looks for tags with the left camera, so leave that one out of `PhotonPoseEstimator`, or raise the standard deviations.

## What an Estimate Contains

| Java | Meaning |
|---|---|
| `estimatedPose()` | The robot's `Pose3d` |
| `timestampSeconds()` | When the images were taken, on the clock that WPILib's pose estimators use |
| `stdDevs()` | Expected error of x (m), y (m) and heading (rad) |
| `stdDevs3d()` | Expected error of x, y and z (m), roll, pitch and yaw (rad) |
| `poseEstimator3dStdDevs()` | Expected error of x, y and z (m), and one angle (rad), for WPILib's 3D pose estimators |
| `velocity()` | Speed in m/s, along the pose's axes |
| `onField()` | Whether the pose is on the field |

## Setting the Starting Pose

If you place the robot carefully, tell VIO where it stands, and it is on the field before it sees a tag. Repeat the call while the robot is disabled, until VIO has taken the pose:

```java
@Override
public void disabledPeriodic() {
  if (!vio.isFieldPoseApplied()) {
    vio.setFieldPose(startingPose, 0.05, Math.toRadians(2));
  }
}
```

The pose goes to the coprocessor over NetworkTables. The two numbers are how far off the robot may stand, in meters and radians (one standard deviation), so a tag seen later still corrects it. C++ has `SetFieldPose` and `IsFieldPoseApplied`, Python the same names as Java.

## Using the Pose in 3D

If your robot drives over bumps or climbs, use one of WPILib's 3D pose estimators, such as `SwerveDrivePoseEstimator3d`. Give it the whole pose:

```java
for (var e : vio.getAllUnreadEstimates()) {
  if (e.onField()) {
    poseEstimator.addVisionMeasurement(
        e.estimatedPose(), e.timestampSeconds(), e.poseEstimator3dStdDevs());
  }
}
```

WPILib takes one standard deviation for all rotation, so `poseEstimator3dStdDevs()` gives it the largest of roll, pitch and yaw, usually yaw. Use `stdDevs3d()` if your code can use all six. In C++ they are `PoseEstimator3dStdDevs()` and `stdDevs3d`, in Python `poseEstimator3dStdDevs()` and `stdDevs3d`.

## VIO on Two Coprocessors

Give each its own hostname under **Settings → Network**, such as `otter-front` and `otter-rear`. Each publishes under its own name, `/photonvision/vio/<hostname>`:

```java
private final PhotonVio front = new PhotonVio("otter-front");
private final PhotonVio rear = new PhotonVio("otter-rear");
```

- Send the IMU's readings through one of them only. Both coprocessors listen to the same topic, so sending them through both would give every reading twice.
- Call `setFieldPose` and `getStatus` on each. The two run on their own.
- To combine their poses, see {ref}`Two Coprocessors With VIO <docs/vio/combining-odometry:Two Coprocessors With VIO>`.
- Two coprocessors with the same hostname overwrite each other's poses. That OTTER Nav shows an alert when it notices this.

## Watching the Status

`getStatus()` says what VIO is doing. Show it on your dashboard, and check it before a match.

| Status | Meaning |
|---|---|
| `UNAVAILABLE` | That OTTER Nav is not connected, VIO has not been on since it started, or the coprocessor has another hostname |
| `OFF` | Switched off, or calibrating |
| `STARTING` | Waiting for the first images |
| `WAITING_FOR_IMU` | No usable IMU readings yet, or they stopped |
| `WAITING_FOR_TAG` | AprilTags are on, and none has been seen yet |
| `RUNNING` | Giving estimates |
| `ERROR` | Something is wrong. The VIO page says what |

## When IMU Readings Stop

VIO bridges short gaps with the cameras. After half a second without readings, for instance because robot code restarted, it stops giving poses, and `getStatus()` returns `WAITING_FOR_IMU`. When the readings are back it starts over:

- With AprilTags on, the next tag puts it back on the field.
- Without them, call `setFieldPose` with where the robot is **now**, such as your pose estimator's pose. Its starting pose is no longer right. Until then `onField` is false.

## Logging

That OTTER Nav publishes how VIO is doing next to its poses: frame rates, delays, features, AprilTags, IMU biases and the VIO page's warnings. They are under `/photonvision/vio/<hostname>/diagnostics` and [listed here](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/vio-jni/README.md#diagnostics). Keep them, so that you can find out after a match what went wrong.

- With WPILib's data logs, one line logs all of it: `DataLogManager.start()`.
- With AdvantageKit, they have to be inputs, because it does not log other NetworkTables values. The [vioadvantagekit example](https://github.com/That-OTTER-Nav/That-OTTER-Nav/tree/main/photonlib-java-examples/vioadvantagekit) does this in the style of AdvantageKit's vision template. Copy `Vio`, `VioIO` and `VioIOPhotonVio` into your project. You can then replay a log with other limits for accepting poses. This does not run VIO itself again; {ref}`a recording <docs/vio/troubleshooting:Recording a Problem>` does.
- Without any robot code, That OTTER Nav keeps {ref}`logs of its own <docs/vio/troubleshooting:Reading the Logs>`.

:::{note}
AdvantageKit's `LoggedRobot` has no `addPeriodic`. Send the IMU's readings from a `Notifier` instead, as the example does.
:::

## Without PhotonLib

The NetworkTables topics are described in [vio-jni/README.md](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/vio-jni/README.md#the-networktables-topics).
