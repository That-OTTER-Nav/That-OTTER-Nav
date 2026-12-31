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

#include <frc/geometry/Pose2d.h>

#include "vio/math/Se3.h"

// Mode c (WPILib fusion): the coprocessor sends its field pose with standard
// deviations, and robot code passes them to a WPILib pose estimator:
//
//   estimator.AddVisionMeasurement(m.pose, units::second_t{m.timestamp_s},
//                                  m.std_devs);
//
// WPILib takes each measurement as absolute and independent, so send only
// poses anchored by AprilTags (localized()), at a rate the std devs allow
// for: poses from one filter are correlated from frame to frame.
namespace vio {

struct VisionMeasurement {
  double timestamp_s = 0.0;  // robot clock (FPGA / SystemCore time)
  frc::Pose2d pose;
  std::array<double, 3> std_devs{};  // x (m), y (m), heading (rad)
  // For users of the whole pose: x, y, z (m), roll, pitch, yaw (rad). Roll and
  // pitch are about the robot's forward and left directions, taken level.
  std::array<double, 6> std_devs_3d{};
};

// T_field_body with its covariance (right perturbation, [rot; trans]) to a
// 2D measurement: x and y in the field frame, and yaw. And all six deviations.
VisionMeasurement ToVisionMeasurement(double timestamp_s,
                                      const Pose& T_field_body,
                                      const Mat6& covariance);

}  // namespace vio
