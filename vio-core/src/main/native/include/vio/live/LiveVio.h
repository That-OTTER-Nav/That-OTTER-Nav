/*
 * Copyright (C) Photon Vision.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <opencv2/core.hpp>

#include "vio/calib/RigCalibrator.h"
#include "vio/imu/Imu.h"
#include "vio/math/Se3.h"
#include "vio/tags/TagLocalizer.h"

// The estimator as a server uses it: configured by JSON, fed live, and
// reporting JSON. This is all that vio-jni wraps.
//
// Configuration (matrices are 16 numbers, row by row):
//   {"mode": "vo" | "vio",
//    "left", "right": {"width", "height",
//                      "intrinsics": [fx, fy, cx, cy],
//                      "distortion": [OpenCV's, 4 to 8 numbers]},
//    "left_from_right": right to left camera, both optical (OpenCV) frames,
//    "robot_from_camera": the left camera on the robot, WPILib axes (x
//                         forward, y left, z up),
//    "imu_from_camera": the left camera on the IMU, WPILib camera axes
//                       ("vio" only),
//    "imu_preset": one entry of imu-presets.json ("vio" only),
//    "imu_noise_scale": default 10, "accel_noise_scale": the accelerometer's,
//                       on top of it, default 1, "time_offset_s",
//                       "time_offset_sigma_s": the camera's, if calibrated,
//    "level_up": [x, y, z], optional: the direction in the IMU's axes that
//                points up when the robot stands level (LevelCalibration.h).
//                Default: as the left camera is mounted, unless that is left
//                at zero. For starts in motion ("vio" only),
//    "learn_level": default false: find "level_up" ("vio" only),
//    "map_reuse": default true,
//    "tight": default false: solve the last views and the IMU readings together
//             beside VIO, and follow that, while no tags are seen
//             (EstimatorOptions::tight; "vio" only),
//    "tracking_width": default 0: track on images at most this wide
//                      (EstimatorOptions::tracking_width),
//    "xfeat_recover", "xfeat_places": default false: XFeat finds features that
//                      were lost, or knows remembered views again (XFeat.h),
//    "xfeat_model": the path of its network,
//    "background": default true: tags and remembered views are looked for on
//                  threads of their own (EstimatorOptions::Background),
//    "background_cpus": default any: a list of the CPU cores for those threads.
//                       The tag detector uses one thread per core listed,
//    "disparity": {"offset_px", "slope_px": default 0, "offset_sigma_px",
//                  "slope_sigma_px": how well they are known, default 0.7},
//                  optional: learn what the stereo calibration is off by
//                  (DisparityCalibrator), from this start. In pixels of the
//                  camera's images, whatever the tracking width,
//    "tags": {"size_m", "layout": WPILib field layout}, optional}
namespace vio {

class LiveVio {
 public:
  // Throws std::exception, with a message for the user, for a configuration
  // that cannot work
  explicit LiveVio(const std::string& config_json);
  ~LiveVio();

  // In time order, on the images' clock. Any thread, unlike the rest.
  void AddImu(const ImuSample& sample);
  // The readings for an image with this stamp are all in ("vio"; always true
  // for "vo"). Waiting for it gives the best result, but is not required.
  bool Ready(int64_t stamp_ns) const;

  // Where robot code says the robot was at a time on the images' clock, on the
  // field; 1 sigma in m and rad. It is applied once, with the first estimate
  // from that time or later, moved along by the motion measured since. Nothing
  // happens if the same id was applied already, or if the time is before what
  // is remembered (2 s, and not before the estimator started or was last
  // placed on the field).
  // Robot code repeats a pose, with a new time, until it sees the id applied.
  // Throws std::exception for values that are not a pose.
  void SetFieldPose(int64_t id, int64_t stamp_ns, const Pose& T_field_robot,
                    double position_sigma, double yaw_sigma);

  // What someone else, such as PhotonVision's AprilTag pipeline, found in the
  // left image of the pair with this stamp, also when that is nothing. Before
  // or after the Process of that pair. While these come, and with
  // "background", nothing is spent on looking for tags here
  // (Estimator::AddTags). Without "tags" they are ignored.
  void AddTags(int64_t stamp_ns, std::vector<TagDetection> detections);

  // Grayscale, raw images taken together. Returns the frame's status:
  //   {"status": "waitingForImu" | "waitingForTag" | "running",
  //    "timestampNs", "pose": [x, y, z, qw, qx, qy, qz],
  //    "stdDevs": [x, y, heading],
  //    "stdDevs3d": [x, y, z, roll, pitch, yaw], "velocity": [x, y, z],
  //    "features", "withDepth", "inliers", "voLost", "stationary",
  //    "tagsSeen", "tagsUsed", "tagOutcome", "mapViews",
  //    "disparityOffsetPx", "disparityOffsetSigmaPx", "disparitySlopePx",
  //    "disparitySlopeSigmaPx", "disparityPairs" (of views they were learned
  //    from since the start; all of these only with "disparity"), "gyroBias",
  //    "accelBias", "timeOffsetMs", "timeOffsetSigmaMs", "restarts",
  //    "onField", "fieldPoseId", "computeMs",
  //    "xfeatProblem": only when XFeat was asked for and does not run}
  // The pose is the robot's, on the field if "onField": after a tag or
  // SetFieldPose. The tag values are of the last image whose tags are known,
  // with "background" an earlier one. Without a tag layout it is until then
  // from where the robot started, level, facing x. "fieldPoseId" is the last
  // one applied, 0 if none. With "learn_level" there is also
  //   "level": {"ok", "problem", "up": for "level_up", "atRest", "seconds",
  //             "spreadDeg", "progress": 0 to 1, "mountingDeg": from "up" to
  //             where the camera's place has it, null if that is not set}
  // Throws std::exception for images of the wrong size.
  std::string Process(int64_t stamp_ns, const cv::Mat& left,
                      const cv::Mat& right);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Finding how the left camera sits on the IMU, live (CameraImuCalibrator).
// Takes the same configuration; only the cameras and "left_from_right" count.
class LiveImuCalibration {
 public:
  explicit LiveImuCalibration(const std::string& config_json);
  ~LiveImuCalibration();

  void AddImu(const ImuSample& sample);
  void Process(int64_t stamp_ns, const cv::Mat& left, const cv::Mat& right);
  // {"ok", "problem", "rotation": [qw, qx, qy, qz] (IMU from camera, WPILib
  //  camera axes), "timeOffsetMs", "timeOffsetSigmaMs", "rotationSigmaDeg",
  //  "gyroBias", "gyroScale", "residualDegPerSec", "motions",
  //  "turnedDeg": [pitch, yaw, roll] of the camera}
  std::string Solve() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Finding from one recording of a ChArUco board, which stands still while the
// rig moves, how the right camera sits next to the left one and, with an IMU,
// where the left camera sits on it (RigCalibrator). Configuration, as above:
//   {"left", "right", "board": {"width", "height" (squares), "square_m"},
//    "imu_preset", "imu_from_camera": the best guess before}
// The last two are left out for the cameras alone.
class LiveRigCalibration {
 public:
  // Throws std::exception, with a message for the user
  explicit LiveRigCalibration(const std::string& config_json);
  ~LiveRigCalibration();

  void AddImu(const ImuSample& sample);
  // The board's inner corners in an image pair, in time order, by OpenCV's
  // ChArUco ids. Returns
  //   {"leftUsable", "rightUsable", "views": left images for the IMU so far,
  //    "stereoViews": places both cameras saw the board from,
  //    "turnedDeg": about each of the IMU's axes, back and forth}
  std::string AddViews(int64_t stamp_ns, const BoardCorners& left,
                       const BoardCorners& right);
  // Takes seconds. Either part is null if it could not be found:
  //   {"stereo": {"leftFromRight": 16 numbers, optical frames, "rmsPixels",
  //               "views", "positionSigma" (m), "rotationSigmaDeg": along the
  //               left camera's WPILib axes},
  //    "imu": {"position", "rotation": [qw, qx, qy, qz] (IMU from camera,
  //            WPILib camera axes), "positionSigma" (m), "rotationSigmaDeg":
  //            along the IMU's axes, "timeOffsetMs", "timeOffsetSigmaMs",
  //            "views"}}
  std::string Solve() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace vio
