# vio-jni

Setting up VIO on a robot is described in the [user guide](../docs/source/docs/vio/index.md). This page is for developers.

Runs [vio-core](../vio-core)'s estimator inside the PhotonVision server. One native library, `viojni`, with vio-core linked in; three Java classes, `LiveVio`, `LiveImuCalibration` and `LiveRigCalibration`, that take their configuration and give their results as JSON (described in [LiveVio.h](../vio-core/src/main/native/include/vio/live/LiveVio.h)).

The server side is in `photon-core`, package `org.photonvision.vision.vio`, and the page is **VIO** in the web UI.

## Building

`./gradlew shadowJar` packs the library into the server's jar. To build only the server, name the native projects too, or Gradle leaves their libraries out:

```
./gradlew photon-targeting:jar vio-jni:jar photon-server:shadowJar
```

If the library is missing or does not load, the server runs as usual and the VIO page says so.

## Setting up

### Where to mount the cameras

From a [study in simulation](../devTools/placement/README.md), not checked on a real robot:

- About 20 cm apart. Closer than that is less accurate, and farther apart brought no clear gain.
- Lenses of 70° to 100° across the image. Without an IMU, 100° to 120°.
- Level to about 10° up. At 30° up the cameras saw AprilTags about half as often.
- At any height with a free view, on a stiff plate that holds both cameras.

### Steps

1. Calibrate each camera by itself on the **Camera** page, both at the same resolution.
2. On the **VIO** page, choose the left and right camera, enter where the left one sits on the robot, and save.
3. **Stereo calibration:** take 8 or more snapshots of a calibration board that both cameras see. A row error below 0.5 px is good.
4. With an IMU: choose its model, enter the distances from the IMU to the left camera, and have robot code send its readings ([below](#robot-code)), or [connect it to the device](#an-imu-connected-to-the-device). Then run the **IMU calibration**, which finds the angles and the time offset while you turn the robot about all three axes.
   Steps 3 and 4 can be done in one go, without measuring the distances, with the [rig calibration](#rig-calibration).
5. With an IMU: run the **level calibration** with the robot standing on a level floor. It takes 3 seconds and is saved. VIO then knows which way is up if it has to start while the robot drives.
6. Switch on **Estimate the robot's position**. Keep the robot still while it starts. If it has to start over while driving, it goes by the level calibration; without one, by the camera's angles on the robot; and if those are not set either, it finds out from the motion.

The two cameras have to take their images at the same moment. Pairs farther apart than the limit on the page are not used.

The "repeatability" the IMU calibration shows is how well its measurements agree with each other. On EuRoC recordings the angles were 0.1 to 0.25 degrees from the dataset's own calibration, more than the repeatability figure suggests.

### Rig calibration

One recording of a ChArUco board gives the right camera's place next to the left one and, with an IMU, the left camera's place on the IMU (distances as well as angles) and the time offset, much as Kalibr does. Each camera's own calibration still comes first.

1. Fix the board in place, 0.5 to 1 m from the cameras, and press **Start Recording**. VIO pauses.
2. For about 30 s, tilt, turn and shift the robot smoothly but briskly, with the board in both images. If the robot is too heavy, take off the cameras and the IMU together, on the part that holds them.
3. Press **Finish Recording**, compare the numbers with the robot, then **Use These Values**.

Each number comes with its uncertainty (1 sigma). A motion can leave something open: a robot that only drives and turns doesn't show how high the camera is above the IMU. Such a distance keeps the value it had, and the page says so. If the camera's direction stays open, there is no IMU result.

In simulated recordings of 30 s with 0.2 px of corner noise and the presets' IMU errors, the camera came out within 7 mm and 0.1° of the truth on the IMU, the time offset within 0.1 ms, and the right camera within 0.1 mm. Real recordings have not been tried yet.

## Robot code

photon-lib's `PhotonVio` sends the IMU's readings and receives the poses, in Java, C++ and Python. Create one for each coprocessor, with its hostname (`thatotternav` if left out), and send the IMU's readings through one of them only. It also starts the time synchronization that lets PhotonVision place the readings in time.

```java
private final PhotonVio vio = new PhotonVio();

private final Notifier imuSender = new Notifier(this::sendImu);

// In the robot's constructor: imuSender.startPeriodic(0.005);
private void sendImu() {
  vio.sendImu(new PhotonVio.ImuReading(
      Timer.getFPGATimestamp(),   // better: the time the IMU gives, on this clock
      gyroX, gyroY, gyroZ,        // rad/s
      accelX, accelY, accelZ));   // m/s^2
}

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
```

C++, with `#include <photon/PhotonVio.h>`:

```cpp
photon::PhotonVio vio;

vio.SendImu({.timestamp = frc::Timer::GetFPGATimestamp(),
             .gyroX = gyroX, .gyroY = gyroY, .gyroZ = gyroZ,
             .accelX = accelX, .accelY = accelY, .accelZ = accelZ});

for (const auto& e : vio.GetAllUnreadEstimates()) {
  if (e.onField) {
    poseEstimator.AddVisionMeasurement(e.estimatedPose.ToPose2d(), e.timestamp, e.stdDevs);
  }
}
```

Python:

```python
from photonlibpy import ImuReading, PhotonVio

self.vio = PhotonVio()

self.vio.sendImu(ImuReading(Timer.getFPGATimestamp(), (gyroX, gyroY, gyroZ), (accelX, accelY, accelZ)))

for e in self.vio.getAllUnreadEstimates():
    if e.onField:
        self.poseEstimator.addVisionMeasurement(e.estimatedPose.toPose2d(), e.timestampSeconds, e.stdDevs)
```

- **Rate:** send 100 readings a second or more. If the IMU collects readings between calls, give `sendImu` all of them, oldest first.
- **Axes:** give the readings in the IMU's own axes, not turned into the robot's or the field's. When the IMU is still, the axis pointing up reads +9.8 m/s².
- **Time:** the timestamp has to be on the clock of `Timer.getFPGATimestamp()`. Some vendors' timestamps are on another clock and have to be converted first.
- **`onField`:** until an AprilTag is seen or robot code gives a [starting pose](#starting-pose), the pose is relative to where VIO started. Do not give it to a pose estimator that works on the field.
- **Trust:** successive poses share their errors, so the pose estimator will trust them somewhat too much. Raise the standard deviations if it follows VIO too closely.
- **`getStatus()`** says what VIO is doing. On an error, the VIO page says what is wrong.

### Starting pose

Robot code usually knows where the robot starts. Given that, VIO is on the field without seeing an AprilTag first, or without using them at all. Tags correct the pose from then on.

```java
@Override
public void disabledPeriodic() {
  if (!vio.isFieldPoseApplied()) {
    // How far off it may be, 1 standard deviation: 5 cm, 2 degrees
    vio.setFieldPose(startingPose, 0.05, Math.toRadians(2));
  }
}
```

C++ has `SetFieldPose` and `IsFieldPoseApplied`, Python `setFieldPose` and `isFieldPoseApplied`.

- **Repeat it until it was applied**, as above. PhotonVision may still be starting, and it forgets the pose when VIO starts over; `isFieldPoseApplied()` is false again then. A repeated pose is not applied twice.
- **A later pose** works too, for example from a reset button: give the time the robot was there, at most 2 seconds ago, and VIO adds the motion since. It replaces VIO's position and heading.
- **Give honest standard deviations.** Tags that disagree with a pose claimed too exactly are rejected at first.
- **Roll and pitch** are only used without an IMU. With one, VIO knows them better.
- It needs the time synchronization, which `PhotonVio` starts.

### The NetworkTables topics

For robot code that cannot use photon-lib. The IMU's readings go to the raw topic `/photonvision/vio/imu` (it can be changed on the page), which all coprocessors share, published with `sendAll` and `keepDuplicates`. Each value is one or more readings of 44 bytes, little-endian:

| Bytes | Type | Meaning |
|---|---|---|
| 0 | u8 | version: 1 |
| 1 | u8 | what is valid: 1 gyro, 2 accelerometer, 4 yaw. VIO needs gyro and accelerometer |
| 2-3 | u16 | sequence number |
| 4-11 | i64 | when it was measured, microseconds of `RobotController.getFPGATime()` |
| 12-23 | 3 x f32 | gyro x, y, z (rad/s) |
| 24-35 | 3 x f32 | accelerometer x, y, z (m/s²) |
| 36-39 | f32 | yaw (rad) |
| 40-43 | u32 | 0 |

The starting pose goes to `/photonvision/vio/<hostname>/fieldPose`, a `double[11]`: an id other than 0, the time (microseconds of `RobotController.getFPGATime()`), x, y, z (m), the rotation as a quaternion w, x, y, z, and the standard deviations of position (m) and heading (rad). Send it with the same id until `fieldPoseId` has that id. A new pose needs a new id.

The results are under `/photonvision/vio/<hostname>`, with the hostname from the network settings, or the operating system's if the program does not manage the network. After a change of the hostname VIO starts over under the new one. The values of one estimate have the same timestamp, which is when the images were taken; `pose` is sent last.

| Topic | Type | |
|---|---|---|
| `pose` | `Pose3d` struct | the robot, on the field if `onField`, else from where it started |
| `stdDevs` | `double[3]` | x (m), y (m), heading (rad) |
| `stdDevs3d` | `double[6]` | x, y, z (m), roll, pitch, yaw (rad) |
| `velocity` | `Translation3d` struct | m/s, in the pose's frame |
| `onField` | boolean | whether the pose with the same timestamp is on the field. Also set to false, without a pose, when VIO stops or starts over |
| `fieldPoseId` | integer | the id of the last `fieldPose` that the poses include, 0 if none |
| `status` | string | `off`, `starting`, `waitingForImu`, `waitingForTag`, `running`, or `error` |

`VioNetworkTest` in photon-core checks these over a real connection: the estimator in the server on one side, `PhotonVio` on the other.

### Diagnostics

Under `/photonvision/vio/<hostname>/diagnostics`, for logs and dashboards. Robot code does not need them to use the pose. Those of a frame have the timestamp of its `pose`:

| Topic | Type | |
|---|---|---|
| `features`, `withDepth`, `inliers` | integer | patches followed, those with a distance, and those that agree on the motion |
| `voLost` | boolean | too little to see: the cameras could not measure the motion |
| `stationary` | boolean | taken to stand still |
| `tagsSeen`, `tagsUsed`, `tagOutcome` | integer, integer, string | AprilTags in the last image searched, and what became of them |
| `mapViews` | integer | views remembered (**Recognize Places**) |
| `gyroBias`, `accelBias` | `double[3]` | what the IMU reads too much: rad/s, m/s² |
| `timeOffsetMs`, `timeOffsetSigmaMs` | double | between the images' and the IMU's times, and its uncertainty |
| `disparityOffsetPx`, `disparitySlopePx`, each with `Sigma`; `disparityPairs` | double; integer | what the stereo calibration is off by, as learned while driving, and from how many views |
| `tightActive`, `tightResults`, `tightRefused` | boolean, integer, integer | the combined solution of images and IMU, only if it is on |
| `restarts` | integer | how often it started over: no IMU readings for more than 0.5 s, or the estimator failed |
| `computeMs`, `latencyMs` | double | time spent on the pair; from taking the images to the result |

These come five times a second:

| Topic | Type | |
|---|---|---|
| `activity` | string | `OFF`, `RUNNING`, or the calibration that is running |
| `warnings` | `string[]` | what the VIO page warns of |
| `leftFps`, `rightFps`, `pairFps` | double | images of each camera, and pairs of them |
| `skewMs` | double | average time between the two images of a pair |
| `imuHz` | double | IMU readings |
| `imuMissing` | double | share of the IMU's readings that is missing, 0 to 1, over the last ten seconds |
| `imuLongestGapMs` | double | longest time between two IMU readings, over the last ten seconds |
| `droppedPairs` | integer | pairs left out because the estimator was busy, since VIO started |
| `clockSynchronized` | boolean | whether the robot's clock is known. Without it, IMU times are less exact and `fieldPose` is ignored |

## Logs on the device

While VIO is on, the server writes the topics above, the IMU readings on its own clock (`vio/imu/gyro`, `vio/imu/accel`), the estimator's configuration (`vio/config`) and the time synchronization to a WPILib data log. The files are in `vio_logs`, beside `photonvision_config`; **Download Logs** on the VIO page gives all of them as a zip file.

- NetworkTables topics have the names that WPILib's `DataLogManager` gives them, such as `NT:/photonvision/vio/thatotternav/pose`.
- An hour takes about 50 MB, measured with 20 pairs and 200 IMU readings a second. A new file begins at 50 MB and whenever VIO is switched on. The oldest are deleted to stay below 200 MB. Nothing is logged with less than 500 MB free.
- What was written in the last quarter of a second is lost when the power goes.

## An IMU connected to the device

Instead of the robot's IMU, VIO can read one wired to the device PhotonVision runs on, over I2C or SPI. Set **IMU Connected To** to **This device** on the VIO page. The kernel stamps the readings, so neither the network nor robot code affects their times.

- It needs a Linux Industrial I/O driver that gives the gyro and accelerometer through a buffer with timestamps, as those for the BMI160, BMI270, ICM-426xx, LSM6DSx and MPU-6050 do. The driver has to be set up in the device tree. `ls /sys/bus/iio/devices` shows the devices Linux knows.
- The first such IMU is used, at the slowest rate it has of at least 200 readings a second.
- The page's list of IMU models has none of these chips yet. Choose a similar one, and raise the noise scale if VIO trusts it too much.
- It has been tested against files laid out like the kernel's, not yet with a real chip.

## Recording on the robot

**Start Recording** on the VIO page saves the raw stereo images, the IMU readings and VIO's results until you stop it, until the settings change or VIO starts over, or until less than 1 GB is free. The recordings are listed on the page, to download as a zip file or delete. On the device they are in `vio_recordings`, beside `photonvision_config`.

To replay one on a desk, unpack it and run the server's own code on it, with the settings it had:

```
vioReplay vio_2026-12-26_14-03-22 --live
```

This prints how far the poses are from the ones the robot got. To try other settings instead, use the usual options, such as `--mode vio --imu-noise-scale 10` (10 is the page's default) and `--tags`. The server also plays a recording back, as below.

- **A replay starts fresh.** If VIO had already been running when the recording began, it had learned the IMU's biases and the replay has not, so the two differ: by up to 7 cm and 3 degrees in a test on EuRoC V1_01. A recording begun as VIO started gave the same poses exactly.
- **Space:** a pair of 752x480 images takes 0.4 MB. At 1280x800 and 30 pairs a second, expect about 2 GB a minute, which is a lot for a microSD card. An M.2 drive is the better place.
- **Pairs left out:** if the device cannot keep up, whole pairs are left out and the page says how many. VIO itself never waits for the recording. How fast an Orange Pi 5 can record has not been measured yet.
- **Power loss:** at most the last seconds are missing. The page lists such a recording as cut off; it still replays.
- **What is in it:** [FORMAT.md](../devTools/datasets/FORMAT.md#recordings-made-by-the-server).

## Trying it without hardware

In test mode the server plays a recording in the EuRoC layout as two calibrated cameras and an IMU, over and over at its own pace, and sets up the VIO page for it:

```
java -jar that-otter-nav-<version>.jar --test-mode --vio-dataset F:/vio-data/euroc/V1_01_easy
```

To have the IMU readings come over NetworkTables instead, as from a robot, add `--vio-imu-from-network` and run [benchimu](../devTools/benchimu/README.md) on another computer.
