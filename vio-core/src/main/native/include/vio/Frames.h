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

#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Transform3d.h>

#include "vio/math/Se3.h"

// Frames used by vio-core, and conversions to WPILib types.
//
//   optical  OpenCV camera frame: x right, y down, z forward (images, PnP)
//   camera   WPILib camera frame: x forward, y left, z up (robot-to-camera
//            transforms in PhotonVision use this one)
//   body     the robot (or IMU) frame, WPILib convention: x forward, y left,
//            z up
//   world    the filter's world frame: the WPILib field frame once AprilTags
//            have been seen, otherwise the body frame at start-up
namespace vio {

// R_camera_optical: optical axes expressed in the WPILib camera frame
inline Mat3 CameraFromOptical() {
  Mat3 R;
  R << 0.0, 0.0, 1.0,  //
      -1.0, 0.0, 0.0,  //
      0.0, -1.0, 0.0;
  return R;
}

inline Pose ToPose(const frc::Pose3d& p) {
  Pose T = Pose::Identity();
  T.linear() = p.Rotation().ToMatrix();
  T.translation() = Vec3(p.X().value(), p.Y().value(), p.Z().value());
  return T;
}

inline Pose ToPose(const frc::Transform3d& t) {
  Pose T = Pose::Identity();
  T.linear() = t.Rotation().ToMatrix();
  T.translation() = Vec3(t.X().value(), t.Y().value(), t.Z().value());
  return T;
}

inline frc::Pose3d ToPose3d(const Pose& T) {
  const Vec3 t = T.translation();
  return frc::Pose3d(
      frc::Translation3d(units::meter_t{t.x()}, units::meter_t{t.y()},
                         units::meter_t{t.z()}),
      frc::Rotation3d(Eigen::Matrix3d(ClosestRotation(T.linear()))));
}

inline frc::Transform3d ToTransform3d(const Pose& T) {
  const Vec3 t = T.translation();
  return frc::Transform3d(
      frc::Translation3d(units::meter_t{t.x()}, units::meter_t{t.y()},
                         units::meter_t{t.z()}),
      frc::Rotation3d(Eigen::Matrix3d(ClosestRotation(T.linear()))));
}

// T_body_optical from PhotonVision's robot-to-camera transform (WPILib camera
// frame)
inline Pose BodyFromOptical(const Pose& T_body_camera) {
  Pose T_camera_optical = Pose::Identity();
  T_camera_optical.linear() = CameraFromOptical();
  return T_body_camera * T_camera_optical;
}

// Yaw of a rotation (about world z), as WPILib's Rotation3d::Z() reports it
inline double Yaw(const Mat3& R) { return std::atan2(R(1, 0), R(0, 0)); }

}  // namespace vio
