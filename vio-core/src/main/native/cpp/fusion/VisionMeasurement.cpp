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

#include "vio/fusion/VisionMeasurement.h"

#include <cmath>

#include <units/angle.h>
#include <units/length.h>

#include "vio/Frames.h"

namespace vio {

VisionMeasurement ToVisionMeasurement(double timestamp_s,
                                      const Pose& T_field_body,
                                      const Mat6& covariance) {
  const Mat3 R = T_field_body.linear();
  // Position: world = R * body perturbation
  const Mat3 Ptt = R * covariance.bottomRightCorner<3, 3>() * R.transpose();
  // Yaw: a body rotation dtheta turns the field heading by (R dtheta).z
  const Eigen::RowVector3d J = R.row(2);
  const double yaw_var =
      (J * covariance.topLeftCorner<3, 3>() * J.transpose())(0, 0);
  VisionMeasurement m;
  m.timestamp_s = timestamp_s;
  m.pose = frc::Pose2d(units::meter_t{T_field_body.translation().x()},
                       units::meter_t{T_field_body.translation().y()},
                       units::radian_t{Yaw(R)});
  m.std_devs = {std::sqrt(std::fmax(Ptt(0, 0), 0.0)),
                std::sqrt(std::fmax(Ptt(1, 1), 0.0)),
                std::sqrt(std::fmax(yaw_var, 0.0))};
  return m;
}

}  // namespace vio
