# vio-core

C++ stereo visual(-inertial) odometry library. Planned in [PLAN.md](../PLAN.md), Phase 3. Status and results: [PHASE3_STATUS.md](PHASE3_STATUS.md). How the filter's rules and settings were chosen, with the evidence: [docs/vio-methods.pdf](docs/vio-methods.pdf) (built by `docs/methods/build.py`).

- The visual front end is ported from [Stereo_VO](https://github.com/Tim-HW/Stereo_VO) (MIT, see [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md) and [STEREO_VO_PORT.md](STEREO_VO_PORT.md)), with its ROS plumbing replaced.
- Dependencies: Eigen and WPILib math (wpimath), OpenCV, wpiutil (JSON). No PhotonVision or ROS dependencies.
- Fusion modes: (a) VO only; (b) VIO on the coprocessor; (c) pose + std devs for WPILib's pose estimator.

## Layout

| Path | What |
|---|---|
| `vio/Estimator.h` | The whole estimator, one stereo frame at a time. Tags and remembered views can be looked for on threads beside it (`Background`; on in the server) |
| `vio/StereoOdometry.h`, `vio/frontend/`, `vio/motion/` | Stereo VO (mode a): FAST + KLT tracking, stereo matching, PnP with covariance |
| `vio/backend/SlidingWindowBA.h` | Optional sliding-window bundle adjustment (GTSAM), off by default |
| `vio/imu/Imu.h`, [imu-presets.json](imu-presets.json) | IMU device presets (SystemCore, Pigeon, navX, Canandgyro, ADI, Pinpoint) and simulator |
| `vio/calib/` | Where the cameras and the IMU sit: `CameraImuCalibrator` from turning, `RigCalibrator` from a ChArUco board |
| `vio/fusion/Fusion.h` | `Eskf` (mode b), `PoseFilter` (mode a, heading-only IMUs), AprilTag field-pose updates |
| `vio/tags/`, `third_party/napa/` | Camera poses from AprilTags (`TagLocalizer`), found by NAPA (`NapaDetector`) or the AprilTag library |
| `vio/frontend/XFeat.h`, `third_party/rcdl/`, `models/` | Optional: a neural network that finds lost features and known places again, on the NPU of an RK3588 |
| `vio/fusion/VisionMeasurement.h` | Mode c output |
| `vio/transport/ImuTransport.h` | IMU wire format, sample buffer, clock-offset estimate |
| `vio/replay/` | EuRoC-layout reader/writer, KITTI odometry reader, stereo rectification, ATE/RPE and KITTI drift metrics |
| `src/replay/` | `vioReplay` command-line tool |
| `src/test/` | GoogleTests, with a rendered synthetic room (`SyntheticWorld.h`) |

## Build and test

Bundle adjustment needs GTSAM, built once per platform from the GTSAM 4.3.0 release tarball (unpacked at `build/third_party/gtsam-4.3.0`) against WPILib's Eigen: `vio-core/third_party/build_gtsam.sh <platform> <directory holding wpimath's Eigen/>`. Without that build, vio-core builds without bundle adjustment and its tests skip (`-PnoGtsam` does the same on purpose).

```
./gradlew vio-core:installViocoreTestWindowsx86-64ReleaseGoogleTestExe
vio-core/build/install/viocoreTest/windowsx86-64/release/lib/viocoreTest.exe

./gradlew vio-core:installVioReplayWindowsx86-64Executable
vio-core/build/install/vioReplay/windowsx86-64/vioReplay.bat <dataset> --mode vio --out traj.tum
```

On Linux use `linuxx86-64` / `linuxarm64` in the task names, or `devTools/testing/linux/run.sh [amd64|arm64] cpp`. `vioReplay` reads the dataset layout in [devTools/datasets/FORMAT.md](../devTools/datasets/FORMAT.md), or a KITTI odometry sequence (`dataset/sequences/NN`, mode vo only), and prints ATE and RPE when there is ground truth, plus KITTI's segment drift for KITTI. [fetch_datasets.py](../devTools/datasets/fetch_datasets.py) downloads EuRoC and KITTI. `--ba` turns on bundle adjustment. `--background T,M` looks for tags and remembered views beside VIO, as the server does, as if each search took T and M ms; without it, VIO waits for both. `--tracking-width W` tracks on images at most W pixels wide, as the server's **Video Motion Tracking Dimensions** do (640 there by default, full size here), and still looks for tags in the full ones. `--live` runs a recording made by the server as the server did ([vio-jni/README.md](../vio-jni/README.md#recording-on-the-robot)). For `--mode vio` on a dataset without IMU noise in `imu0/sensor.yaml`, pass `--imu-preset` and `--presets vio-core/imu-presets.json`.
