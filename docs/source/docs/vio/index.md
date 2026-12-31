# Visual-Inertial Odometry (VIO)

VIO works out how the robot moves by watching the scene with two cameras, side by side. It can also use the robot's IMU, and AprilTags to find the robot's place on the field. It keeps tracking when no tag is in view, and wheel slip does not affect it.

:::{warning}
VIO is new. It has been tested and benchmarked on an Orange Pi 5, but not on a robot yet. The accuracy given here comes from recordings and simulated matches, processed on a desktop. Test it on your own robot, and keep a way to drive without it.
:::

```{image} images/overview.svg
:alt: Two cameras feed That OTTER Nav, which measures the motion between images and looks for AprilTags in the left one. A filter combines them with IMU readings from robot code, and sends the pose to the robot's pose estimator.
:width: 100%
```

## What You Need

- Two identical global-shutter cameras that take their images at the same moment, fixed side by side on a stiff plate. See {ref}`Mounting the Cameras <docs/vio/setup:Mounting the Cameras>`.
- A fast coprocessor. We use an Orange Pi 5. We expect it to keep up with 30 stereo pairs a second at 640x400. That is an estimate from desktop timings, so check **Compute time** on the VIO page of your own device.
- A calibration board, the same as for {ref}`calibrating a single camera <docs/calibration/calibration:Calibrating Your Camera>`.
- An IMU with raw gyro and accelerometer readings. This is optional, but we recommend it. {ref}`Which IMUs work <docs/vio/imu:Which IMUs Work>` lists them.

## Getting Started

1. {ref}`Choose a mode <docs/vio/choosing-a-mode:Choosing a VIO Mode>`: cameras only, or cameras and IMU.
2. {ref}`Mount the cameras and fill in the setup <docs/vio/setup:Setting Up VIO>`.
3. {ref}`Send the IMU's readings from robot code <docs/vio/imu:Sending IMU Readings>`, if you use one.
4. {ref}`Calibrate the pair, then the IMU <docs/vio/calibration:Calibrating VIO>`.
5. {ref}`Use the pose in robot code <docs/vio/robot-code:Using VIO in Robot Code>`.

## How It Works

For every pair of images, That OTTER Nav:

1. Finds small, distinct patches in the left image, and finds them again in the right one. The shift between the two gives each patch's distance.
2. Finds the same patches in the next pair. How they moved gives the robot's motion since then.
3. Adds the IMU, which carries the estimate from one image to the next, and through moments when the cameras see too little.
4. Corrects drift. AprilTags in the left image place the robot on the field. With **Recognize Places** on, it does the same when it sees a view it has seen before. Both searches run beside the tracking, so the pose does not wait for them: a tag corrects it a moment after the tag came into view.

Without tags, the pose is measured from where the robot was when VIO started, and errors slowly add up. With tags, the pose is on the field, and every good view of a tag removes drift.

VIO runs next to the cameras' own pipelines, not as a pipeline of its own, because it needs two cameras.

```{toctree}
:maxdepth: 1

choosing-a-mode
setup
imu
calibration
robot-code
combining-odometry
troubleshooting
performance
```
