# vio-core

C++17 stereo visual(-inertial) odometry library. Planned in [PLAN.md](../PLAN.md), Phase 3.

- Ported from [Stereo_VO](https://github.com/Tim-HW/Stereo_VO) (MIT, see [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)), with its ROS plumbing replaced.
- Dependencies: Eigen, OpenCV and WPILib math (`Pose3d`, `Transform3d`, `Rotation3d`). No PhotonVision or ROS dependencies.
- Fusion modes: (a) VO only, no IMU; (b) VIO on the coprocessor; (c) pose + covariance output for fusion in WPILib's pose estimator.
- Includes a replay runner that reads the `devTools/datasets` format.

Not yet part of the Gradle build.
