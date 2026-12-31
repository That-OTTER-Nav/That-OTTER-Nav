# Choosing a VIO Mode

**Use cameras, IMU and AprilTags together if your IMU gives raw readings.** That was the most accurate combination in our tests. Choose cameras only if your IMU gives nothing but a heading.

There are three choices, and they are independent of each other.

## Cameras Only, or Cameras and IMU

This is **Sensors** on the VIO page.

| | Cameras only | Cameras and IMU |
|---|---|---|
| **Needs** | Two cameras | Also an IMU with raw gyro and accelerometer readings, and robot code that sends them |
| **Calibration** | The cameras and the pair | Also the IMU |
| **Blur, blank walls, covered cameras** | Can lose track of the motion | The IMU carries on for a second or two |
| **112 simulated matches, no tags: median error**, without refining the stereo calibration | 10 cm | 8 cm |
| **The same with the default settings** | Not measured | 4 cm |
| **The same matches: runs lost** | 9 | 1 |
| **Real recordings with tags** (PennCOSYVIO, 150 m walks) | 30 cm | 14 cm |

Start with cameras only if you want something running quickly. You can add the IMU later without repeating the stereo calibration.

## With or Without AprilTags

This is **Use AprilTags** on the VIO page.

- **On (the default):** the pose is on the field. VIO gives no pose until it has seen its first tag. It needs the right field layout in **Settings**, and finds only the 36h11 family that FRC uses.
- **Off:** the pose starts at zero where VIO started, and drifts slowly. Use this where there are no tags, or to see how well VIO does by itself.

## Using the Pose Directly, or Through a Pose Estimator

This is decided in robot code.

- **Through WPILib's pose estimator (recommended):** the estimator combines VIO with your wheel odometry, and the robot still knows where it is if the coprocessor stops. {ref}`Using VIO in Robot Code <docs/vio/robot-code:Using VIO in Robot Code>` shows how, and {ref}`Combining VIO With Other Odometry <docs/vio/combining-odometry:Combining VIO With Other Odometry>` how to deal with wheel slip and more sources.
- **Directly:** simpler, and unaffected by wheel slip, but nothing takes over if VIO stops.

## If You Already Use AprilTags

What does VIO add to a gyro and tags? In 101 simulated matches, ten of them with hard collisions:

| | Median error | 1 run in 10 is worse than | Median, hard collisions |
|---|---:|---:|---:|
| Gyro, tags and VIO | 2 cm | 7 cm | 4 cm |
| Gyro, tags and wheels | 16 cm | 65 cm | 23 cm |

{ref}`VIO, tags and wheels together <docs/vio/combining-odometry:What We Measured>` are measured separately. Expect the most from VIO where tags are out of view for long or the wheels slip. If your robot sees tags nearly all the time and its position is good enough now, VIO is probably not worth a second camera.

These are simulations, with assumed calibration errors and collisions. {ref}`How Accurate Is VIO? <docs/vio/performance:How Accurate Is VIO?>` has the details.
