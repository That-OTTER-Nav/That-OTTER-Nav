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

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "vio/imu/Imu.h"
#include "vio/math/Se3.h"

// Finds where a stereo pair's cameras and the IMU sit relative to each other,
// from a recording of a ChArUco board that stands still while the rig moves
// (as Kalibr does):
//   - the right camera in the left one's frame, from views both cameras have
//   - the left camera in the IMU's frame, and how far the image stamps are off
//     the IMU's clock, from the left camera's views and the IMU's readings
// The cameras' intrinsics are taken as given.
//
// A motion that doesn't show some part of the answer (a robot that only turns
// on the spot says nothing about the IMU's height) leaves that part at the
// prior, with a sigma that says so.
namespace vio {

struct RigCamera {
  std::vector<double> intrinsics;  // fu, fv, cu, cv
  std::vector<double> distortion;  // OpenCV's coefficients
};

struct RigBoard {
  int width = 0, height = 0;  // squares
  double square_m = 0.0;
};

// One camera's corners in one image. Id i is the inner corner in column
// i % (width - 1) and row i / (width - 1), as in OpenCV's CharucoDetector.
struct BoardCorners {
  std::vector<int> ids;
  std::vector<cv::Point2d> pixels;
};

struct StereoExtrinsics {
  Pose T_left_right = Pose::Identity();  // optical frames
  // 1 sigma, in the left camera's optical axes: rotation (rad), position (m)
  Vec3 rotation_sigma = Vec3::Zero(), position_sigma = Vec3::Zero();
  double rms_px = 0.0;
  int views = 0;
};

struct ImuExtrinsics {
  // The left camera's optical frame. The IMU's is its accelerometer's, if its
  // gyro isn't quite aligned with that.
  Pose T_imu_left = Pose::Identity();
  // 1 sigma, in the IMU's axes: rotation (rad), position (m)
  Vec3 rotation_sigma = Vec3::Zero(), position_sigma = Vec3::Zero();
  // Image time = stamp + time_offset_s, on the IMU's clock (as in Eskf)
  double time_offset_s = 0.0, time_offset_sigma_s = 0.0;
  Vec3 gyro_bias = Vec3::Zero(), accel_bias = Vec3::Zero();
  // How far the board poses are off the IMU's motion, RMS
  double rms_rotation = 0.0, rms_position = 0.0;  // rad, m
  int views = 0;
};

class RigCalibrator {
 public:
  struct Options {
    RigCamera left, right;
    RigBoard board;
    ImuModel imu;                  // noise, scale and alignment errors
    double imu_noise_scale = 3.0;  // multiplies the noise
    // The best guess before, and how far off it may be (1 sigma)
    Pose T_imu_left = Pose::Identity();
    double prior_rotation_sigma = 0.5;   // rad
    double prior_position_sigma = 0.3;   // m
    double prior_time_offset_sigma = 0.05;  // s
  };

  static constexpr int kMinCorners = 8;
  static constexpr int kMinStereoViews = 8;
  static constexpr int kMinImuViews = 100;

  // Throws std::invalid_argument for options that can't work
  explicit RigCalibrator(const Options& options);

  // Corners in one image pair, in time order; either side may be empty.
  // Returns whether each camera's view is usable: enough corners, spread out,
  // that fit a flat board.
  std::array<bool, 2> AddViews(int64_t stamp_ns, const BoardCorners& left,
                               const BoardCorners& right);
  void AddImu(const ImuSample& sample);

  int leftViews() const { return static_cast<int>(left_.size()); }
  int stereoViews() const { return static_cast<int>(stereo_.size()); }
  // How far the IMU has turned about each of its axes in all, both ways (rad)
  const Vec3& turned() const { return turned_; }

  // Empty when there are too few views, or the views don't agree. They only
  // read, so another thread can solve while nothing is added.
  std::optional<StereoExtrinsics> SolveStereo() const;
  std::optional<ImuExtrinsics> SolveImu() const;

 private:
  // A corner on the board, and seen: normalized image coordinates
  struct Point {
    Vec3 board;
    Eigen::Vector2d seen;
  };
  struct View {
    int64_t stamp_ns = 0;
    std::vector<Point> points;
    Pose T_board_camera = Pose::Identity();
    Mat6 information = Mat6::Zero();  // right perturbation
  };
  struct StereoView {
    View left, right;
  };

  std::optional<View> MakeView(int64_t stamp_ns, const RigCamera& camera,
                               const BoardCorners& corners) const;

  Options options_;
  std::vector<View> left_;  // without points
  std::vector<StereoView> stereo_;
  std::vector<ImuSample> imu_;
  Vec3 turned_ = Vec3::Zero();
};

}  // namespace vio
