# Setting Up an IMU for VIO

VIO needs the IMU's **raw turning rates and accelerations on all three axes**, at least 100 times a second. Robot code reads them and sends them to That OTTER Nav over NetworkTables. The heading your IMU computes is not used.

## Which IMUs Work

The units differ between vendors, and PhotonLib takes **radians per second** and **meters per second squared**. All methods below are the Java ones.

| IMU | Gyro | Accelerometer | Watch out for |
|---|---|---|---|
| **CTRE Pigeon 2** | `getAngularVelocityXDevice()`, Y, Z: °/s | `getAccelerationX()`, Y, Z: g | **The raw gyro is sent only 4 times a second until you raise it.** See the example below |
| **Redux Canandgyro** | `getAngularVelocityRoll()`, `Pitch`, `Yaw`: **turns/s** | `getAccelerationX()`, Y, Z: g | Sent 10 times a second by default. Set both frame periods to 0.01 s in `CanandgyroSettings` |
| **navX-MXP, navX2-MXP** | `getRawGyroX()`, Y, Z: °/s | `getRawAccelX()`, Y, Z: g | Ask for 200 Hz in the constructor. Not `getWorldLinearAccelX()`, which has gravity removed |
| **ADIS16470** | `getRate(IMUAxis.kX)`, `kY`, `kZ`: °/s | `getAccelX()`, Y, Z: m/s² | |
| **ADIS16448** | `getGyroRateX()`, Y, Z: °/s | `getAccelX()`, Y, Z: see right | WPILib 2026.2.1 appears to return 1000 times too much. Do the {ref}`check at rest <docs/vio/imu:Checking the Readings>` |
| **CTRE Pigeon (first version)** | `getRawGyro()`: °/s | `getBiasedAccelerometer()`: 16384 is 1 g | Check on the VIO page that readings come fast enough |
| **CTRE Pigeon 3** | As the Pigeon 2 | As the Pigeon 2 | We have not confirmed this |

These do not work with an IMU mode:

- **ADXRS450** and other gyros with a single axis.
- **goBILDA Pinpoint**, which gives only a heading and position.

Use {ref}`cameras only <docs/vio/choosing-a-mode:Cameras Only, or Cameras and IMU>` with these.

**SystemCore's built-in IMU** is in the list on the VIO page, but this version of PhotonLib is for WPILib 2026 and the roboRIO, so it does not run on SystemCore yet.

:::{note}
This table comes from the vendors' documentation and source code, read in December 2026. We have not run these IMUs with VIO. Check your vendor's current documentation, and always check the readings at rest.
:::

## Sending IMU Readings

`PhotonVio` sends the readings. Call `sendImu` from a `Notifier`, which runs in a thread of its own. The normal 20 ms loop is too slow, and `addPeriodic` has to wait for it: {ref}`readings go missing <docs/vio/imu:What We Measured: Sending the Readings>`.

```{eval-rst}
.. tab-set-code::

    .. code-block:: java

        private final PhotonVio vio = new PhotonVio();
        private final Notifier imuSender = new Notifier(this::sendImu);

        public Robot() {
          imuSender.startPeriodic(0.005);
        }

        private void sendImu() {
          vio.sendImu(new PhotonVio.ImuReading(
              Timer.getFPGATimestamp(),
              gyroX, gyroY, gyroZ,        // rad/s
              accelX, accelY, accelZ));   // m/s^2
        }

    .. code-block:: c++

        // #include <frc/Notifier.h>
        // #include <photon/PhotonVio.h>
        photon::PhotonVio vio;
        // After the IMU and vio, so that it stops before they are gone
        frc::Notifier imuSender{[this] { SendImu(); }};

        Robot() {
          imuSender.StartPeriodic(5_ms);
        }

        void SendImu() {
          vio.SendImu({.timestamp = frc::Timer::GetFPGATimestamp(),
                       .gyroX = gyroX, .gyroY = gyroY, .gyroZ = gyroZ,
                       .accelX = accelX, .accelY = accelY, .accelZ = accelZ});
        }

    .. code-block:: python

        import sys

        from photonlibpy import ImuReading, PhotonVio
        from wpilib import Notifier, Timer

        def robotInit(self):
            # Else Python lets the Notifier wait up to 5 ms for the main loop
            sys.setswitchinterval(0.0002)
            self.vio = PhotonVio()
            self.imuSender = Notifier(self.sendImu)
            self.imuSender.startPeriodic(0.005)

        def sendImu(self):
            self.vio.sendImu(ImuReading(
                Timer.getFPGATimestamp(),
                (gyroX, gyroY, gyroZ),        # rad/s
                (accelX, accelY, accelZ)))    # m/s^2
```

- `sendImu` now runs beside the rest of your code. Use the objects that read the IMU there only, or check with your vendor that two threads may use them.
- Send the values in the IMU's own axes. Do not turn them into the robot's axes, and do not use values that are "world" or corrected for how the IMU is mounted. The IMU calibration finds out how it sits.
- Leave gravity in.
- The time is on the clock of `Timer.getFPGATimestamp()`. If the IMU gives the time of each reading, use that, converted to this clock. The time you read it is good enough to start with, because VIO learns a constant delay.
- If the IMU stores readings between calls, give `sendImu` all of them, oldest first.

### Example: Pigeon 2

```java
private final Pigeon2 pigeon = new Pigeon2(0);
private final PhotonVio vio = new PhotonVio();
private final Notifier imuSender = new Notifier(this::sendImu);

// Only sendImu uses these, because it runs in the Notifier's thread
private final StatusSignal<AngularVelocity> gx = pigeon.getAngularVelocityXDevice();
private final StatusSignal<AngularVelocity> gy = pigeon.getAngularVelocityYDevice();
private final StatusSignal<AngularVelocity> gz = pigeon.getAngularVelocityZDevice();
private final StatusSignal<LinearAcceleration> ax = pigeon.getAccelerationX();
private final StatusSignal<LinearAcceleration> ay = pigeon.getAccelerationY();
private final StatusSignal<LinearAcceleration> az = pigeon.getAccelerationZ();
private double lastTime = 0;

public Robot() {
  // Without this the gyro signals arrive 4 times a second
  BaseStatusSignal.setUpdateFrequencyForAll(200, gx, gy, gz, ax, ay, az);
  imuSender.startPeriodic(0.005);
}

private void sendImu() {
  BaseStatusSignal.refreshAll(gx, gy, gz, ax, ay, az);
  double time = gx.getTimestamp().getTime();
  if (time == lastTime) return; // nothing new
  lastTime = time;
  vio.sendImu(new PhotonVio.ImuReading(
      Utils.currentTimeToFPGATime(time), // Phoenix has its own clock
      Math.toRadians(gx.getValueAsDouble()),
      Math.toRadians(gy.getValueAsDouble()),
      Math.toRadians(gz.getValueAsDouble()),
      9.80665 * ax.getValueAsDouble(),
      9.80665 * ay.getValueAsDouble(),
      9.80665 * az.getValueAsDouble()));
}
```

This has not been run on a Pigeon 2. Watch the CAN bus utilization in the Driver Station after raising the rate, and use 100 instead of 200 if the bus is busy.

## Checking the Readings

Wrong units and axes are the most likely mistakes, and VIO cannot tell you about them. Print the six values and check them before calibrating:

1. With the robot level and at rest, the axis pointing up reads about **+9.8**, and the other two are near 0. If it reads 1, you are sending g. If it reads -9.8, a sign is wrong. If it reads 0, gravity has been removed.
2. At rest, all three gyro values are close to 0.
3. Turn the robot left by hand, a quarter turn in about a second. The gyro axis pointing up reads about **+1.6** on average. If it reads about 90, you are sending degrees. If it is negative, a sign is wrong.
4. Once VIO is on, **IMU readings** on the VIO page shows 100 per second or more, and **IMU readings missing** stays below 10%.

## The IMU's Position

Under **Left Camera on the IMU**, enter the distances from the IMU to the left camera **along the IMU's own axes**, as printed on its case. A centimeter of accuracy is enough to begin with. Leave the angles to the {ref}`IMU calibration <docs/vio/calibration:IMU Calibration>`.

Mount the IMU firmly on the same frame as the cameras. If it is on foam, or on a part that flexes, it does not move the way the cameras do.

## What We Measured: Sending the Readings

**Send the readings from a `Notifier`.** That was as good as connecting the IMU to the coprocessor directly, over CAN. From `addPeriodic`, 30 to 43 % of the readings were never sent, because it waits while the robot's main loop is busy:

| How the readings get to the coprocessor | Readings that arrive | Median error | 1 run in 10 is worse than |
|---|---:|---:|---:|
| Directly, over CAN | 100 % | 4.0 cm | 9 cm |
| **NetworkTables, from a `Notifier`** | 95 % | 3.9 cm | 9 cm |
| NetworkTables, from `addPeriodic`, fast robot code | 70 % | 4.1 cm | 16 cm |
| NetworkTables, from `addPeriodic`, slow robot code | 57 % | 5.5 cm | 36 cm |

- These are 39 simulated drives with a simulated Pigeon 2 at 200 readings a second, without AprilTags. With tags, the `Notifier` and CAN were equal too.
- How long the main loop takes comes from the match logs of two teams. How late a `Notifier` runs is assumed: 0.3 ms on average. We have not measured it on a roboRIO.
- Python runs one thread at a time, so its `Notifier` needs the `sys.setswitchinterval` above. On a desktop computer, beside a main loop of 7 and 15 ms, it caught at least 99 % of 200 readings a second with it, and about half without. It did not slow the main loop measurably. If another thread of yours computes for long, try 0.001 instead: the two would switch very often.
- At 200 readings a second they take about 0.3 Mbit/s of the network between the roboRIO and the coprocessor. They cross the radio only if a dashboard subscribes to them.

[How this was measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/IMULINK.md)

## What We Measured: IMUs

If your robot already has one of these IMUs, use it. Most came out close together. We simulated each on the same 130 simulated matches, and ran VIO without AprilTags:

| IMU | Median error | 1 run in 10 is worse than |
|---|---:|---:|
| ADIS16448 | 5.8 cm | 17 cm |
| Pigeon 3 | 6.2 cm | 18 cm |
| Canandgyro | 6.2 cm | 18 cm |
| ADIS16470 | 6.2 cm | 18 cm |
| SystemCore's built-in IMU | 6.3 cm | 18 cm |
| navX3 | 6.4 cm | 18 cm |
| navX2-MXP | 6.4 cm | 19 cm |
| Pigeon 2 | 6.4 cm | 19 cm |
| navX-MXP | 8.4 cm | 45 cm |
| Pigeon (first version) | 8.7 cm | 52 cm |

- Read differences of about a centimeter as a tie. Only the last two stand apart, above all in their bad runs.
- These figures are for comparing IMUs only. They were made without two corrections that are on by default, {ref}`which about halve the error <docs/vio/setup:What We Measured: Settings>`.
- How the IMU is mounted matters more than which one it is. An angle VIO does not know about costs more than a lesser IMU: see {ref}`the IMU calibration <docs/vio/calibration:What We Measured: IMU Calibration>`.
- A higher rate does no harm and may help a little: from 100 to 400 readings a second, a Pigeon 2 stayed the same and a Pigeon 3 went from 4.8 to 3.9 cm, on six drives. That test is from an earlier build that was not recorded.
- The IMUs are models made from datasheets and robot logs. We have not run the real ones with VIO.

Measured with commit [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31). [How this was measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/BENCHMARKS.md#simulated-frc-matches), and [every IMU's figures](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/benchmarks/simulation_devices.csv)
