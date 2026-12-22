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

#include "photon/estimation/RotTrlTransform3d.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Rotation3d.h>
#include <frc/geometry/Transform3d.h>
#include <units/angle.h>
#include <units/length.h>

#include "gtest/gtest.h"

namespace {
void ExpectPoseNear(const frc::Pose3d& expected, const frc::Pose3d& actual) {
  EXPECT_NEAR(0, expected.Translation().Distance(actual.Translation()).value(),
              1e-9);
  // Smallest angle of the rotation between them.
  double angle = (actual.Rotation() - expected.Rotation()).Angle().value();
  angle = std::fmod(angle, 2 * std::numbers::pi);
  EXPECT_NEAR(0, std::min(angle, 2 * std::numbers::pi - angle), 1e-9);
}

frc::Pose3d MakePose(double x, double y, double z, double roll, double pitch,
                     double yaw) {
  return frc::Pose3d{units::meter_t{x}, units::meter_t{y}, units::meter_t{z},
                     frc::Rotation3d{units::radian_t{roll},
                                     units::radian_t{pitch},
                                     units::radian_t{yaw}}};
}
}  // namespace

// Regression test for a photonvision-vio fix: upstream set rot = last -
// initial, which is only right when the two rotations commute (this case was
// ~26 deg off).
TEST(RotTrlTransform3dTest, TwoPoseConstructorMapsInitialToLast) {
  auto a = MakePose(1, 2, 3, 0.1, 0.2, 0.3);
  auto b = MakePose(-4, 0.5, 1, -0.3, 0.0, 2.0);
  photon::RotTrlTransform3d rt{a, b};
  ExpectPoseNear(b, rt.Apply(a));
  ExpectPoseNear(a, rt.Inverse().Apply(b));

  // Rigid motion: relative transforms between poses are preserved.
  auto c = MakePose(0.5, -1, 2, 0.4, -0.2, -1.0);
  frc::Transform3d rel{a, c};
  ExpectPoseNear(rt.Apply(a).TransformBy(rel), rt.Apply(c));
}

TEST(RotTrlTransform3dTest, TwoPoseConstructorWithLargeRotations) {
  auto a = MakePose(0, 0, 0, std::numbers::pi / 2, 0, 0);
  auto b = MakePose(1, 1, 1, 0, std::numbers::pi / 2, std::numbers::pi / 2);
  ExpectPoseNear(b, photon::RotTrlTransform3d{a, b}.Apply(a));
}

TEST(RotTrlTransform3dTest, MakeRelativeToMapsPoseToOrigin) {
  auto a = MakePose(1.5, -2, 0.6, 0.1, -0.2, 0.7);
  ExpectPoseNear(frc::Pose3d{},
                 photon::RotTrlTransform3d::MakeRelativeTo(a).Apply(a));
}
