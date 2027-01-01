# Choosing a VIO Mode

Use cameras, IMU and AprilTags together if your IMU gives raw readings. That was the most accurate combination in our tests. Choose cameras only if your IMU gives nothing but a heading.

You make three choices, and any combination of them works.

## Cameras Only, or Cameras and IMU

This is **Sensors** on the VIO page.

| | Cameras only | Cameras and IMU |
|---|---|---|
| **Needs** | Two cameras | Also an IMU with raw gyro and accelerometer readings, and robot code that sends them |
| **Calibration** | The cameras and the pair | Also the IMU |
| **Blur, blank walls, covered cameras** | Can lose track of the motion | The IMU carries on for a second or two |
| **112 simulated matches, no tags: median error**, without refining the stereo calibration | 10 cm | 7 cm |
| **The same with the default settings** | Not measured | 4 cm |
| **Runs lost**, without refining / with the default settings | 9 / not measured | 3 / none |
| **Real recordings with tags** (PennCOSYVIO, 150 m walks) | 26 cm | 11 cm |

Start with cameras only if you want something running quickly. You can add the IMU later without repeating the stereo calibration.

## With or Without AprilTags

This is **Use AprilTags** on the VIO page.

- **On**, the default: the pose is on the field. Robot code can {ref}`set the starting pose <docs/vio/robot-code:Setting the Starting Pose>`; without it, VIO gives no pose until it has seen its first tag. It needs the right field layout in **Settings**, and finds only the 36h11 family that FRC uses.
- **Off**: the pose starts at zero where VIO started, and drifts slowly. Use this where there are no tags, or to see how well VIO does by itself.

## Using the Pose Directly, or Through a Pose Estimator

This is decided in robot code.

- We recommend going through WPILib's pose estimator. It combines VIO with your wheel odometry, and the robot still knows where it is if the coprocessor stops. {ref}`Using VIO in Robot Code <docs/vio/robot-code:Using VIO in Robot Code>` shows how, and {ref}`Combining VIO With Other Odometry <docs/vio/combining-odometry:Combining VIO With Other Odometry>` how to deal with wheel slip and more sources.
- Using it directly is simpler, and wheel slip has no effect, but nothing takes over if VIO stops.

## If You Already Use AprilTags

This is what VIO adds to a gyro and tags, in 101 simulated matches, ten of them with hard collisions:

| | Median error | 1 run in 10 is worse than | Median, hard collisions |
|---|---:|---:|---:|
| Gyro, tags and VIO | 2 cm | 4 cm | 4 cm |
| Gyro, tags and wheels | 16 cm | 64 cm | 22 cm |

{ref}`VIO, tags and wheels together <docs/vio/combining-odometry:What We Measured>` are measured separately. VIO gains the most while tags are out of view: two seconds or more after the last usable tag, the median error was 71 cm with tags and wheels, and 4 cm with VIO added.

Simulated matches were measured with commit [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31), the recordings above with [`1c9de474`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/1c9de474) (2026-12-31).

These are simulations, with assumed calibration errors and collisions. {ref}`How Accurate Is VIO? <docs/vio/performance:How Accurate Is VIO?>` has the details.
