# Stereo_VO port (PLAN.md Phase 3, steps 1–2)

What vio-core took from [Tim-HW/Stereo_VO](https://github.com/Tim-HW/Stereo_VO) (MIT, ©2026 Timothée Fréville), what it replaced and what it dropped. Characterized at commit `e536304` (2026-12-22). License: [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md).

## What Stereo_VO is

A ROS 2 package (`twin_vo`) for stereo visual odometry on KITTI. About 1,700 lines of C++, of which about 1,300 are ROS-free:

| Stage | Stereo_VO | Notes |
|---|---|---|
| Features | FAST corners, topped up between 300 and 700 tracks | `frontend/feature_tracker` |
| Tracking | Pyramidal KLT left(k-1) → left(k), forward-backward check | |
| Stereo | KLT left → right on the rectified pair, row and disparity checks | `frontend/stereo_matcher` |
| Motion | 3D points of frame k-1 + pixels in frame k → `solvePnPRansac` (0.5 px) + `solvePnPRefineLM` | `motion/pnp_motion` |
| Fallback | Constant velocity when PnP fails | |
| Backend | Sliding-window bundle adjustment: GTSAM `IncrementalFixedLagSmoother`, landmark gate | `backend/sliding_window_ba`, 216 lines |
| Output | Pose snapped to a rigid transform each frame | |
| ROS | Image and camera-info subscribers, tf, odometry and path publishers, KITTI reader node, trajectory viewer | about 1,100 lines |

Published KITTI 00 results: 0.98 % drift with bundle adjustment, 1.73 % PnP-only at 0.5 px RANSAC (2.38 % at 2 px), 55 FPS on 4 cores. KITTI assumptions: rectified images, a fixed baseline from `calib.txt`, max depth 80 m, no IMU.

## Ported (MIT header kept in each file)

| vio-core | From |
|---|---|
| `vio/StereoConfig.h`, `StereoConfig.cpp` | `stereo_config.*`: KITTI `calib.txt` parsing plus a JSON loader; validation added |
| `vio/frontend/FeatureTracker.*` | `frontend/feature_tracker.*`: unchanged algorithm |
| `vio/frontend/StereoMatcher.*` | `frontend/stereo_matcher.*`: unchanged algorithm |
| `vio/motion/PnpMotion.*` | `motion/pnp_motion.*`, plus a **motion covariance** (new) |
| `vio/StereoOdometry.*` | `stereo_odometry.*`: frame loop, constant-velocity fallback, rigid snapping |

## Replaced

- **ROS messages, topics and tf** → plain C++ calls and WPILib geometry (`frc::Pose3d`, `Transform3d`) at the edges (`vio/Frames.h`), Eigen inside.
- **ROS bag / KITTI reader node** → `vio/replay/` (EuRoC/ASL layout, the internal dataset format) and the `vioReplay` tool.
- **Trajectory writer/viewer** → TUM output and ATE/RPE metrics (`vio/replay/Metrics.h`).
- **No uncertainty** → each motion now carries a covariance from the PnP Jacobians, with stereo depth noise propagated through the 3D points. The fusion filters need it, and mode c sends it as std devs.

## Dropped, for now

- ROS nodes, launch files, the trajectory viewer.

## Decision: bundle adjustment (decided: GTSAM)

| Option | Work | Risk |
|---|---|---|
| A. A small Eigen fixed-lag BA in vio-core (Gauss-Newton or LM over the last N keyframes, Schur complement on landmarks) | 1–2 weeks | Owning the solver. Easy to cross-compile and to give NEON paths. |
| B. Vendor GTSAM (and Boost/TBB) for linuxarm64 and windowsx86-64 | 1 week build work, then ongoing | A large dependency in the image. BSD license is fine. |
| C. Stay PnP-only and let the ESKF and AprilTag updates bound drift | none | Mode a drifts more between tags. |

Decided: **B**, GTSAM, as Stereo_VO uses it. Ported as `vio/backend/SlidingWindowBA.h` (`VoConfig::bundle_adjustment`, `vioReplay --ba`), on GTSAM 4.3.0 built without Boost or TBB against WPILib's Eigen ([third_party/build_gtsam.sh](third_party/build_gtsam.sh)). On KITTI 00 it reproduces the original: 0.98 % drift and 0.39°/100 m, as published. Off by default for now: see [PHASE3_STATUS.md](PHASE3_STATUS.md) for EuRoC, where it does not help yet.
