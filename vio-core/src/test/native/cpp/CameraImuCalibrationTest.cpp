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

#include "vio/calib/CameraImuCalibration.h"

#include <cmath>
#include <string>

#include <gtest/gtest.h>

namespace vio {
namespace {

constexpr double kDeg = 3.14159265358979 / 180.0;

struct Rig {
  Mat3 R_imu_camera =
      ExpSO3(Vec3(0.3, -1.2, 0.8)) * ExpSO3(Vec3(0.0, 0.1, 0.0));
  Vec3 bias{0.02, -0.03, 0.01};
  double offset_s = 0.0;     // image time = stamp + this
  double gyro_units = 1.0;   // what the gyro sends for 1 rad/s
  Vec3 axes{1.0, 1.0, 1.0};  // how much it turns about each IMU axis
  double noise = 1.0;
  int imu_hz = 200;
};

Vec3 Rate(const Rig& rig, double t) {
  return rig.axes.cwiseProduct(Vec3(0.9 * std::sin(1.7 * t),
                                    0.7 * std::sin(2.3 * t + 1.0),
                                    0.8 * std::sin(1.1 * t + 2.0)));
}

// Turned by hand for `seconds`, seen by a gyro and by 30 Hz stereo VO
CameraImuCalibration Calibrate(const Rig& rig, double seconds) {
  Rng rng(3);
  CameraImuCalibrator calibrator;
  const int64_t t0 = 5'000'000'000;
  auto ns = [](double s) {
    return static_cast<int64_t>(std::llround(s * 1e9));
  };
  for (int i = 0; i <= seconds * rig.imu_hz; ++i) {
    const double t = static_cast<double>(i) / rig.imu_hz;
    ImuSample s;
    s.timestamp_ns = t0 + ns(t);
    s.has_gyro = true;
    s.gyro = rig.gyro_units *
             (Rate(rig, t) + rig.bias + rig.noise * 0.005 * rng.Normal3());
    calibrator.AddImu(s);
  }
  VoFrame frame;
  double last = 0.0;
  for (int k = 0; k < seconds * 30; ++k) {
    const double t = k / 30.0;
    frame.first = k == 0;
    frame.pnp_inliers = 100;
    frame.timestamp_ns = t0 + ns(t - rig.offset_s);
    Mat3 R = Mat3::Identity();
    constexpr int kSteps = 100;
    for (int i = 0; i < kSteps && k > 0; ++i) {
      const double dt = (t - last) / kSteps;
      R = R * ExpSO3(Rate(rig, last + (i + 0.5) * dt) * dt);
    }
    frame.motion.linear() = rig.R_imu_camera.transpose() * R *
                            rig.R_imu_camera *
                            ExpSO3(rig.noise * 0.0005 * rng.Normal3());
    // One in twenty is badly wrong
    if (k % 20 == 7) {
      frame.motion.linear() =
          frame.motion.linear() * ExpSO3(rig.noise * 0.02 * rng.Normal3());
    }
    calibrator.AddFrame(frame, Mat3::Identity());
    last = t;
  }
  return calibrator.Solve();
}

TEST(CameraImuCalibrationTest, FindsRotationOffsetAndBias) {
  for (const double offset : {0.0, 0.037, -0.12}) {
    Rig rig;
    rig.offset_s = offset;
    const auto c = Calibrate(rig, 30.0);
    ASSERT_TRUE(c.ok) << c.problem;
    EXPECT_LT(LogSO3(rig.R_imu_camera.transpose() * c.R_imu_camera).norm(),
              0.1 * kDeg);
    EXPECT_NEAR(c.time_offset_s, offset, 5e-4);
    EXPECT_LT((c.gyro_bias - rig.bias).norm(), 2e-3);
    EXPECT_NEAR(c.gyro_scale, 1.0, 0.02);
  }
}

TEST(CameraImuCalibrationTest, ItsUncertaintyMatchesItsError) {
  Rig rig;
  rig.offset_s = 0.01;
  const auto c = Calibrate(rig, 30.0);
  ASSERT_TRUE(c.ok) << c.problem;
  EXPECT_LT(LogSO3(rig.R_imu_camera.transpose() * c.R_imu_camera).norm(),
            4.0 * c.rotation_sigma_rad);
  EXPECT_LT(std::abs(c.time_offset_s - rig.offset_s),
            4.0 * c.time_offset_sigma_s);
  EXPECT_LT(c.rotation_sigma_rad, 0.1 * kDeg);
}

TEST(CameraImuCalibrationTest, WorksAtTheRoboRiosRate) {
  Rig rig;
  rig.imu_hz = 50;
  rig.offset_s = 0.02;
  const auto c = Calibrate(rig, 30.0);
  ASSERT_TRUE(c.ok) << c.problem;
  EXPECT_LT(LogSO3(rig.R_imu_camera.transpose() * c.R_imu_camera).norm(),
            0.3 * kDeg);
  EXPECT_NEAR(c.time_offset_s, 0.02, 2e-3);
}

// It must say what is missing instead of giving a wrong answer
TEST(CameraImuCalibrationTest, NamesWhatIsWrong) {
  EXPECT_FALSE(CameraImuCalibrator().Solve().ok);
  auto problem = [](const Rig& rig, double seconds) {
    const auto c = Calibrate(rig, seconds);
    EXPECT_FALSE(c.ok);
    return c.problem;
  };
  auto has = [](const std::string& s, const char* what) {
    return s.find(what) != std::string::npos;
  };
  Rig rig;
  EXPECT_TRUE(has(problem(rig, 1.0), "too few"));
  Rig one_axis;
  one_axis.axes = Vec3(0.02, 0.02, 1.0);
  EXPECT_TRUE(has(problem(one_axis, 30.0), "another axis"));
  Rig still;
  still.axes = Vec3(0.01, 0.01, 0.01);
  EXPECT_TRUE(has(problem(still, 30.0), "Turn more"));
  Rig degrees;
  degrees.gyro_units = 1.0 / kDeg;
  EXPECT_TRUE(has(problem(degrees, 30.0), "degrees per second"));
}

TEST(CameraImuCalibrationTest, RefusesLeftHandedAxes) {
  // The gyro's x reversed: no rotation of the camera explains that
  Rig rig;
  CameraImuCalibrator calibrator;
  VoFrame frame;
  frame.pnp_inliers = 100;
  double last = 0.0;
  for (int k = 0; k < 900; ++k) {
    const double t = k / 30.0;
    ImuSample s;
    s.has_gyro = true;
    s.timestamp_ns = frame.timestamp_ns = static_cast<int64_t>(t * 1e9);
    s.gyro = Rate(rig, t).cwiseProduct(Vec3(-1, 1, 1));
    calibrator.AddImu(s);
    frame.first = k == 0;
    frame.motion.linear() = ExpSO3(Rate(rig, 0.5 * (t + last)) * (t - last));
    calibrator.AddFrame(frame, Mat3::Identity());
    last = t;
  }
  EXPECT_FALSE(calibrator.Solve().ok);
}

}  // namespace
}  // namespace vio
