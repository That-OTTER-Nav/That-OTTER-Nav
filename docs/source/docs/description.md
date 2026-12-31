# About That OTTER Nav

## Description

That OTTER Nav is free, open-source vision software for the _FIRST_ Robotics Competition. It runs on a coprocessor on the robot, and you set it up in a web browser. It does what [PhotonVision](https://photonvision.org), the project it is built on, does: AprilTags, object detection, colored shapes and driver cameras. It adds visual-inertial odometry (VIO), which follows the robot's motion with two cameras and an IMU, also while no AprilTag is in view.

The name stands for **O**ptical **T**racking and **T**ag-based **E**stimation for **R**eal-time Nav.

## What It Does

### AprilTags

It finds the field's tags and works out where the robot is from them. The default detector is NAPA, which uses less of the processor than PhotonVision's own detector; that one can still be chosen. See {ref}`2D AprilTag tuning <docs/apriltag-pipelines/2D-tracking-tuning:2D AprilTag Tuning / Tracking>`.

### Visual-Inertial Odometry

With two cameras side by side it tracks the robot between tags. Wheel slip does not affect it. See {ref}`VIO <docs/vio/index:Visual-Inertial Odometry (VIO)>`.

### Object Detection

It finds game pieces with a neural network on coprocessors that have a supported NPU. This part is PhotonVision's, unchanged.

### Calibration

Each camera is calibrated in the browser, because even two cameras of the same model differ. Pairs of cameras, and a camera pair with its IMU, are calibrated there too.

### PhotonLib

The vendor dependency gives robot code the targets, the poses and their exact times, in Java, C++ and Python. It keeps PhotonVision's class names, so code written for PhotonVision works, and adds `PhotonVio`.

### Several Cameras

One coprocessor can run several cameras, each with its own pipeline.

## Open Source

All code is [on GitHub](https://github.com/That-OTTER-Nav/That-OTTER-Nav) under the [GNU General Public License v3](https://www.gnu.org/licenses/quick-guide-gplv3.html). Pull requests are welcome.
