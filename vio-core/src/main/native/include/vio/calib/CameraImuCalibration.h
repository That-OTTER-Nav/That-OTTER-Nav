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
#include <string>
#include <vector>

#include "vio/StereoOdometry.h"
#include "vio/imu/Imu.h"
#include "vio/math/Se3.h"

namespace vio {

struct CameraImuCalibration {
  // Good enough to use. If not, `problem` says what to do about it.
  bool ok = false;
  std::string problem;

  // Turns left-camera (optical) vectors into the IMU's frame
  Mat3 R_imu_camera = Mat3::Identity();
  // Image time on the IMU's clock = image stamp + this (as in the Eskf)
  double time_offset_s = 0.0;
  Vec3 gyro_bias = Vec3::Zero();  // rad/s

  // 1 sigma, from the scatter of the motions
  double rotation_sigma_rad = 0.0;  // worst axis
  double time_offset_sigma_s = 0.0;
  // Turn rate the calibration does not explain, RMS (rad/s)
  double residual = 0.0;
  // What the gyro reads for each radian the camera turns: 1, unless the
  // readings are in other units or axes
  double gyro_scale = 0.0;

  int motions = 0;  // camera motions used
  // How much the camera turned in all about each of its axes (x right, y
  // down, z forward), rad: the coverage. Two of them have to be large.
  Vec3 turned = Vec3::Zero();
};

// How the camera sits on the IMU, from the two watching the same motion: every
// turn the VO sees between two frames is one the gyro measured too, in other
// axes and on another clock. Wave the robot (or the camera and IMU together)
// through turns about at least two axes in front of something with texture.
//
// Finds the rotation, the time offset and the gyro's bias. Not the lever arm:
// turning by hand hardly shows it (it needs strong angular acceleration), and
// a ruler or CAD gives it to a few millimetres.
class CameraImuCalibrator {
 public:
  // Readings with a gyro, in time order (others are ignored)
  void AddImu(const ImuSample& sample);
  // The left camera's rotation (optical frames, R_prev_curr) between two
  // image stamps
  void AddMotion(int64_t from_ns, int64_t to_ns, const Mat3& R_prev_curr);
  // The same from a VO frame, if the VO measured it well. R_camera_rectified:
  // rectified to raw left camera.
  void AddFrame(const VoFrame& frame, const Mat3& R_camera_rectified);

  CameraImuCalibration Solve() const;
  int motions() const { return static_cast<int>(motions_.size()); }

 private:
  struct Motion {
    int64_t from_ns, to_ns;
    Mat3 R;
  };
  // Integral of the gyro (rad) from the first reading to t
  Vec3 Integral(int64_t t_ns) const;
  // The IMU's rotation over [from, to], less the bias
  Mat3 GyroRotation(int64_t from_ns, int64_t to_ns, const Vec3& bias) const;

  std::vector<ImuSample> imu_;
  std::vector<Vec3> integral_;  // at each reading
  std::vector<Motion> motions_;
  int64_t last_frame_ns_ = 0;
  bool has_frame_ = false;
};

}  // namespace vio
