# vio-jni

Runs [vio-core](../vio-core)'s estimator inside the PhotonVision server. One native library, `viojni`, with vio-core linked in; two Java classes, `LiveVio` and `LiveImuCalibration`, that take their configuration and give their results as JSON (described in [LiveVio.h](../vio-core/src/main/native/include/vio/live/LiveVio.h)).

The server side is in `photon-core`, package `org.photonvision.vision.vio`, and the page is **VIO** in the web UI.

## Building

`./gradlew shadowJar` packs the library into the server's jar. To build only the server, name the native projects too, or Gradle leaves their libraries out:

```
./gradlew photon-targeting:jar vio-jni:jar photon-server:shadowJar
```

If the library is missing or does not load, the server runs as usual and the VIO page says so.

## Setting up

1. Calibrate each camera by itself on the **Camera** page, both at the same resolution.
2. On the **VIO** page, choose the left and right camera, enter where the left one sits on the robot, and save.
3. **Stereo calibration:** take 8 or more snapshots of a calibration board that both cameras see. A row error below 0.5 px is good.
4. With an IMU: choose its model, enter the distances from the IMU to the left camera, and have robot code send its readings ([below](#robot-code)). Then run the **IMU calibration**, which finds the angles and the time offset while you turn the robot about all three axes.
5. Switch on **Estimate the robot's position**. Keep the robot still while it starts.

The two cameras have to take their images at the same moment. Pairs farther apart than the limit on the page are not used.

The "repeatability" the IMU calibration shows is how well its measurements agree with each other. On EuRoC recordings the angles were 0.1 to 0.25 degrees from the dataset's own calibration, more than the repeatability figure suggests.

## Robot code

photon-lib's `PhotonVio` sends the IMU's readings and receives the poses, in Java, C++ and Python. It also starts the time synchronization that lets PhotonVision place the readings in time.

```java
private final PhotonVio vio = new PhotonVio();

// In the robot's constructor: addPeriodic(this::sendImu, 0.005);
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
- **`onField`:** without AprilTags, or before the first one is seen, the pose is relative to where VIO started. Do not give it to a pose estimator that works on the field.
- **Trust:** successive poses share their errors, so the pose estimator will trust them somewhat too much. Raise the standard deviations if it follows VIO too closely.
- **`getStatus()`** says what VIO is doing. On an error, the VIO page says what is wrong.

### The NetworkTables topics

For robot code that cannot use photon-lib. The IMU's readings go to the raw topic `/photonvision/vio/imu` (it can be changed on the page), published with `sendAll` and `keepDuplicates`. Each value is one or more readings of 44 bytes, little-endian:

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

The results are under `/photonvision/vio`. The values of one estimate have the same timestamp, which is when the images were taken; `pose` is sent last.

| Topic | Type | |
|---|---|---|
| `pose` | `Pose3d` struct | the robot, on the field with AprilTags on, else from where it started |
| `stdDevs` | `double[3]` | x (m), y (m), heading (rad) |
| `velocity` | `Translation3d` struct | m/s, in the pose's frame |
| `onField` | boolean | whether the pose with the same timestamp is on the field. Also set to false, without a pose, when VIO stops or starts over |
| `status` | string | `off`, `starting`, `waitingForImu`, `waitingForTag`, `running`, or `error` |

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
java -jar photonvision-<version>.jar --test-mode --vio-dataset F:/vio-data/euroc/V1_01_easy
```
