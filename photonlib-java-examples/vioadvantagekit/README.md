# VIO with AdvantageKit

Logs what That OTTER Nav's VIO says, and how it is doing, with [AdvantageKit](https://docs.advantagekit.org) 26.0.2 for WPILib 2026. It is arranged like AdvantageKit's [vision template](https://docs.advantagekit.org/getting-started/template-projects/vision-template/), with VIO's estimates in place of camera results.

| File | What it does |
|---|---|
| `VioIO` | The inputs: estimates, status, and the [diagnostics](../../vio-jni/README.md#diagnostics) |
| `VioIOPhotonVio` | Reads them from the coprocessor, and sends the IMU's readings |
| `Vio` | Logs the inputs, and gives the usable poses to a pose estimator |
| `Robot` | Sets up the logging. It has no drivetrain: its pose estimator stands still |

Copy the first three into your robot project, and pass your drivetrain's `addVisionMeasurement` to `Vio`. Set `kCoprocessor` in `Robot` to the coprocessor's hostname if you renamed it. Replace the ADIS16470 in `Robot` with your IMU; the [guide](../../docs/source/docs/vio/imu.md) has the units.

## What is logged

- `Vio/...`: the inputs, as they arrived in each loop.
- `RealOutputs/Vio/PosesAccepted` and `PosesRejected`: rejected are those that are not on the field, outside it, or more than 0.75 m from the carpet.
- `RealOutputs/RobotPose`: the pose estimator.

## Running it on a computer

Build PhotonLib and copy its vendor file here first ([how](../../docs/source/docs/contributing/building-photon.md)). In `photonlib-java-examples`:

```
./gradlew vioadvantagekit:simulateJava
```

It runs the NetworkTables server, so enter this computer's address as the team number on the coprocessor. If the coprocessor is a computer too, `kCoprocessor` is that computer's name. In simulation it sends no IMU readings: use cameras only, or [a recording](../../vio-jni/README.md#trying-it-without-hardware).

To replay a log, set `AKIT_LOG_PATH` to its path and run the same command. The poses are then accepted or rejected again by the code as it is now, and go to `ReplayOutputs` in a new log ending in `_sim`.

It has run in simulation against the server playing a EuRoC recording, and the replay gave the same poses. It has not run on a roboRIO yet.
