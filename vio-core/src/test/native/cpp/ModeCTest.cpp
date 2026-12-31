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

#include <array>
#include <cmath>
#include <cstdio>

#include <frc/estimator/SwerveDrivePoseEstimator.h>
#include <frc/kinematics/SwerveDriveKinematics.h>
#include <frc/kinematics/SwerveDriveOdometry.h>
#include <gtest/gtest.h>

#include "SyntheticWorld.h"
#include "vio/Frames.h"
#include "vio/fusion/Fusion.h"
#include "vio/fusion/VisionMeasurement.h"

namespace vio {
namespace {

TEST(VisionMeasurementTest, RotatesThePositionCovarianceIntoTheField) {
  Pose T = Pose::Identity();
  T.linear() =
      Eigen::AngleAxisd(1.5707963267948966, Vec3::UnitZ()).toRotationMatrix();
  T.translation() = Vec3(4.0, 2.0, 0.0);
  Mat6 cov = Mat6::Zero();
  cov.diagonal() << 1e-4, 1e-4, 0.0025, 0.01, 0.0004, 1e-4;
  const VisionMeasurement m = ToVisionMeasurement(12.5, T, cov);
  EXPECT_DOUBLE_EQ(m.timestamp_s, 12.5);
  EXPECT_NEAR(m.pose.X().value(), 4.0, 1e-12);
  EXPECT_NEAR(m.pose.Rotation().Radians().value(), 1.5707963267948966, 1e-12);
  // Facing +y: body x (0.1 m) is field y, body y (0.02 m) is field x
  EXPECT_NEAR(m.std_devs[0], 0.02, 1e-12);
  EXPECT_NEAR(m.std_devs[1], 0.1, 1e-12);
  EXPECT_NEAR(m.std_devs[2], 0.05, 1e-12);
}

TEST(VisionMeasurementTest, GivesAllSixDeviations) {
  // Facing +y, the nose 0.2 rad down, uncertain about its own three axes
  const Mat3 heading =
      Eigen::AngleAxisd(1.5707963267948966, Vec3::UnitZ()).toRotationMatrix();
  const Mat3 tilt = Eigen::AngleAxisd(0.2, Vec3::UnitY()).toRotationMatrix();
  Pose T = Pose::Identity();
  T.linear() = heading * tilt;
  Mat6 cov = Mat6::Zero();
  // Written level: roll 0.03, pitch 0.02, yaw 0.01; then as the body sees it
  const Mat3 level = Vec3(9e-4, 4e-4, 1e-4).asDiagonal();
  cov.topLeftCorner<3, 3>() = tilt.transpose() * level * tilt;
  const Mat3 field = Vec3(0.01, 0.04, 0.09).asDiagonal();
  cov.bottomRightCorner<3, 3>() = T.linear().transpose() * field * T.linear();
  const VisionMeasurement m = ToVisionMeasurement(1.0, T, cov);
  const std::array<double, 6> want{0.1, 0.2, 0.3, 0.03, 0.02, 0.01};
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(m.std_devs_3d[i], want[i], 1e-9) << i;
  }
  EXPECT_NEAR(m.std_devs[2], 0.01, 1e-9);
}

// Mode c end to end: WPILib's swerve pose estimator, fed wheel odometry with
// a 5 % distance error, wheel slip and a drifting gyro, plus vision
// measurements from a VO + AprilTag filter, beats the odometry alone.
TEST(ModeCTest, SwervePoseEstimatorBeatsBiasedOdometry) {
  const test::Path path;
  const std::array<frc::Translation2d, 4> modules = {
      frc::Translation2d(0.3_m, 0.3_m), frc::Translation2d(0.3_m, -0.3_m),
      frc::Translation2d(-0.3_m, 0.3_m), frc::Translation2d(-0.3_m, -0.3_m)};
  frc::SwerveDriveKinematics<4> kinematics(modules[0], modules[1], modules[2],
                                           modules[3]);
  auto pose2d = [](const Pose& T) {
    return frc::Pose2d(units::meter_t{T.translation().x()},
                       units::meter_t{T.translation().y()},
                       units::radian_t{Yaw(T.linear())});
  };
  constexpr double kDistanceScale = 1.05;
  constexpr double kGyroDrift = 0.5 * 3.14159265 / 180.0 / 60.0;  // 0.5 deg/min
  auto gyro = [&](double t) {
    return frc::Rotation2d(
        units::radian_t{Yaw(path.At(t).linear()) + kGyroDrift * t});
  };

  std::array<frc::SwerveModulePosition, 4> positions;
  auto module_angles = [&](double t) {
    constexpr double h = 1e-4;
    const Pose T0 = path.At(t - h), T1 = path.At(t + h);
    const Vec3 v = T0.linear().transpose() *
                   (T1.translation() - T0.translation()) / (2.0 * h);
    const double w = WrapAngle(Yaw(T1.linear()) - Yaw(T0.linear())) / (2 * h);
    std::array<std::pair<double, double>, 4> out;  // speed, angle
    for (int i = 0; i < 4; ++i) {
      const double vx = v.x() - w * modules[i].Y().value();
      const double vy = v.y() + w * modules[i].X().value();
      out[i] = {std::hypot(vx, vy), std::atan2(vy, vx)};
    }
    return out;
  };
  for (int i = 0; i < 4; ++i) {
    positions[i] = {
        0_m, frc::Rotation2d(units::radian_t{module_angles(0.0)[i].second})};
  }

  const frc::Pose2d start = pose2d(path.At(0.0));
  frc::SwerveDriveOdometry<4> odometry(kinematics, gyro(0.0), positions, start);
  frc::SwerveDrivePoseEstimator<4> estimator(kinematics, gyro(0.0), positions,
                                             start, {0.1, 0.1, 0.1},
                                             {0.5, 0.5, 0.5});

  // The coprocessor: VO at 30 Hz, a field pose from tags every second
  PoseFilter vio_filter;
  vio_filter.Reset(path.At(0.0), Mat6::Identity() * 1e-8);
  Rng rng(4);
  Mat6 vo_cov = Mat6::Zero();
  vo_cov.diagonal() << Vec3::Constant(4e-6), Vec3::Constant(1.6e-5);
  Mat6 tag_cov = Mat6::Zero();
  tag_cov.diagonal() << Vec3::Constant(1e-4), Vec3::Constant(0.0025);
  auto perturb = [&rng](const Pose& T, const Mat6& cov) {
    Vec6 n;
    for (int i = 0; i < 6; ++i) n[i] = std::sqrt(cov(i, i)) * rng.Normal();
    return T * ExpSE3(n);
  };

  constexpr double dt = 0.02;  // the robot loop
  double odo_sq = 0.0, fused_sq = 0.0;
  int steps = 0, frames = 0;
  Pose last_frame = path.At(0.0);
  for (double t = dt; t <= 30.0 + 1e-9; t += dt) {
    // Coprocessor frames that fall in this loop period
    for (; (frames + 1) / 30.0 <= t + 1e-9; ++frames) {
      const double tf = (frames + 1) / 30.0;
      const Pose truth = path.At(tf);
      vio_filter.Predict(static_cast<int64_t>(tf * 1e9),
                         perturb(last_frame.inverse() * truth, vo_cov), vo_cov);
      last_frame = truth;
      if ((frames + 1) % 30 == 0) {
        vio_filter.UpdateFieldPose(
            {static_cast<int64_t>(tf * 1e9), perturb(truth, tag_cov), tag_cov});
      }
      // Mode c: send a measurement every third frame (10 Hz), once anchored
      if ((frames + 1) % 3 == 0 && vio_filter.localized()) {
        const VisionMeasurement m =
            ToVisionMeasurement(tf, vio_filter.pose(), vio_filter.covariance());
        estimator.AddVisionMeasurement(m.pose, units::second_t{m.timestamp_s},
                                       m.std_devs);
      }
    }
    const auto modules_now = module_angles(t);
    for (int i = 0; i < 4; ++i) {
      // Wheels slip for 0.3 s every 4 s (pushing, a bump): they spin 40 %
      // further than the robot moves, each by its own amount
      const bool slipping = std::fmod(t, 4.0) > 3.7;
      const double slip = slipping ? 1.0 + 0.4 * (0.5 + 0.5 * i / 3.0) : 1.0;
      positions[i].distance +=
          units::meter_t{modules_now[i].first * dt * kDistanceScale * slip};
      positions[i].angle =
          frc::Rotation2d(units::radian_t{modules_now[i].second});
    }
    odometry.Update(gyro(t), positions);
    estimator.UpdateWithTime(units::second_t{t}, gyro(t), positions);

    const frc::Pose2d truth = pose2d(path.At(t));
    const double odo =
        odometry.GetPose().Translation().Distance(truth.Translation()).value();
    const double fused = estimator.GetEstimatedPosition()
                             .Translation()
                             .Distance(truth.Translation())
                             .value();
    odo_sq += odo * odo;
    fused_sq += fused * fused;
    ++steps;
  }
  const double odo_rms = std::sqrt(odo_sq / steps);
  const double fused_rms = std::sqrt(fused_sq / steps);
  std::printf(
      "Mode c, 30 s: wheel odometry RMS %.3f m, WPILib estimator with VIO "
      "measurements %.3f m\n",
      odo_rms, fused_rms);
  EXPECT_LT(fused_rms, 0.5 * odo_rms);
  EXPECT_LT(fused_rms, 0.15);
}

}  // namespace
}  // namespace vio
