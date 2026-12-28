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

#include "vio/calib/RigCalibrator.h"

#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

#include "vio/Frames.h"

namespace vio {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

// A rig carried in front of a board, seen and measured with noise
struct Recording {
  RigCalibrator::Options options;
  Pose T_imu_left, T_left_right;
  double time_offset = 0.0;  // image time = stamp + this
  double pixel_noise = 0.2;
  std::string device = "systemcore";
  uint64_t seed = 7;
  double seconds = 30.0;
  int flipped_every = 0;  // a gross error in every nth view
  std::function<Pose(double)> path;  // the IMU in the world, z up

  static Pose Make(double roll, double pitch, double yaw, const Vec3& t) {
    Pose T = Pose::Identity();
    T.linear() = (Eigen::AngleAxisd(yaw, Vec3::UnitZ()) *
                  Eigen::AngleAxisd(pitch, Vec3::UnitY()) *
                  Eigen::AngleAxisd(roll, Vec3::UnitX()))
                     .toRotationMatrix();
    T.translation() = t;
    return T;
  }

  Recording() {
    options.left.intrinsics = {450, 452, 372, 243};
    options.left.distortion = {-0.12, 0.03, 0.001, -0.001, 0.002};
    options.right.intrinsics = {455, 454, 380, 236};
    options.right.distortion = {-0.11, 0.02, -0.001, 0.001, 0.0};
    options.board = {8, 8, 0.03};
    T_imu_left = BodyFromOptical(
        Make(1.5 * kDeg, -12 * kDeg, 4 * kDeg, Vec3(0.12, 0.05, 0.08)));
    T_left_right = Make(0.4 * kDeg, -0.8 * kDeg, 0.3 * kDeg,
                        Vec3(0.1203, 0.0011, -0.0024));
    path = [](double t) {  // carried by hand, about every axis
      return Make(
          0.35 * std::sin(1.9 * t), 0.30 * std::sin(1.4 * t + 0.6),
          0.35 * std::sin(1.1 * t + 0.2),
          Vec3(0.12 * std::sin(1.7 * t), 0.15 * std::sin(1.3 * t + 1.0),
               1.0 + 0.12 * std::sin(2.1 * t)));
    };
  }

  RigCalibrator Play() const {
    const auto preset = ImuPreset::Load(
        std::string(VIO_CORE_DIR) + "/imu-presets.json", device);
    RigCalibrator::Options o = options;
    o.imu = preset.model;
    RigCalibrator c(o);
    // 0.6 m ahead, facing the rig, and not quite upright
    Pose T_world_board = Make(0.05, 0.08, -0.04, Vec3(0.75, 0.0, 1.05));
    Mat3 R;  // x to the rig's right, y down, z away from it
    R << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    T_world_board.linear() = T_world_board.linear() * R;
    const double half = options.board.width * options.board.square_m / 2;
    T_world_board.translation() -=
        T_world_board.linear() * Vec3(half, half, 0.0);

    ImuSimulator imu(preset, seed);
    Rng rng(seed + 4);
    const double h = 1e-3;
    int64_t next_imu = 0;
    const int64_t period = std::llround(1e9 / preset.model.rate_hz);
    int index = 0;
    const int64_t start = 1'000'000'000;
    for (int64_t t = start + 200'000'000; t < start + seconds * 1e9;
         t += 40'000'000, ++index) {
      for (; next_imu <= t + 150'000'000; next_imu += period) {
        const double s = next_imu * 1e-9;
        const Pose T = path(s);
        const Vec3 rate =
            LogSO3(path(s - h).linear().transpose() * path(s + h).linear()) /
            (2 * h);
        const Vec3 acc =
            (path(s + h).translation() - 2 * T.translation() +
             path(s - h).translation()) /
            (h * h);
        c.AddImu(imu.Sample(next_imu, rate, SpecificForce(T.linear(), acc),
                            Yaw(T.linear())));
      }
      const Pose T_left = path(t * 1e-9 + time_offset) * T_imu_left;
      BoardCorners l =
          See(options.left, T_left.inverse() * T_world_board, &rng);
      const BoardCorners r = See(
          options.right, (T_left * T_left_right).inverse() * T_world_board,
          &rng);
      if (flipped_every && index % flipped_every == 0) {
        for (auto& p : l.pixels) p.x = 0.93 * p.x + 25;
      }
      c.AddViews(t, l, r);
    }
    return c;
  }

  BoardCorners See(const RigCamera& camera, const Pose& T_camera_board,
                   Rng* rng) const {
    BoardCorners out;
    const auto& k = camera.intrinsics;
    const int columns = options.board.width - 1;
    for (int id = 0; id < columns * (options.board.height - 1); ++id) {
      const Vec3 p =
          T_camera_board * Vec3((id % columns) * options.board.square_m,
                                (id / columns) * options.board.square_m, 0.0);
      if (p.z() < 0.05 || std::hypot(p.x(), p.y()) > 1.2 * p.z()) continue;
      std::vector<cv::Point2d> px;
      cv::projectPoints(std::vector<cv::Point3d>{{p.x(), p.y(), p.z()}},
                        cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0),
                        cv::Matx33d(k[0], 0, k[2], 0, k[1], k[3], 0, 0, 1),
                        camera.distortion, px);
      px[0].x += pixel_noise * rng->Normal();
      px[0].y += pixel_noise * rng->Normal();
      if (px[0].x < 0 || px[0].y < 0) continue;
      if (px[0].x > 751 || px[0].y > 479) continue;
      out.ids.push_back(id);
      out.pixels.push_back(px[0]);
    }
    return out;
  }

  Vec3 RotationError(const Pose& T) const {
    return LogSO3(T.linear() * T_imu_left.linear().transpose());
  }
};

TEST(RigCalibratorTest, FindsTheRightCamera) {
  Recording rec;
  const RigCalibrator c = rec.Play();
  const auto s = c.SolveStereo();
  ASSERT_TRUE(s);
  const Pose e = rec.T_left_right.inverse() * s->T_left_right;
  std::cout << "stereo: " << e.translation().norm() * 1e3 << " mm, "
            << LogSO3(e.linear()).norm() / kDeg << " deg, rms " << s->rms_px
            << " px, " << s->views << " views, sigma "
            << s->position_sigma.transpose() * 1e3 << " mm\n";
  EXPECT_LT(e.translation().norm(), 0.0005);
  EXPECT_LT(LogSO3(e.linear()).norm(), 0.03 * kDeg);
  EXPECT_NEAR(s->rms_px, 0.2 * std::sqrt(2.0), 0.03);
  const Vec3 dp =
      s->T_left_right.translation() - rec.T_left_right.translation();
  for (int i = 0; i < 3; ++i) {
    EXPECT_LT(std::abs(dp[i]), 4 * s->position_sigma[i]) << i;
    EXPECT_LT(s->position_sigma[i], 0.0005) << i;
  }
}

// From a guess 15 deg and 10 cm off, with the camera's clock off too. A device
// with scale and alignment errors is harder to place: the sigmas must say so.
TEST(RigCalibratorTest, FindsTheImuAndTheTimeOffset) {
  double squares = 0.0;
  int count = 0;
  const double offsets[] = {0.017, -0.030, 0.0};
  const char* devices[] = {"ideal", "systemcore", "pigeon2", "navx2-mxp"};
  for (int i = 0; i < 8; ++i) {
    Recording rec;
    rec.device = devices[i % 4];
    rec.seed = 7 + i;
    const double offset = rec.time_offset = offsets[i % 3];
    rec.options.T_imu_left =
        rec.T_imu_left *
        Recording::Make(0.15, -0.15, 0.15, Vec3(0.06, -0.06, 0.05));
    const RigCalibrator c = rec.Play();
    const auto start = std::chrono::steady_clock::now();
    const auto r = c.SolveImu();
    const std::chrono::duration<double> took =
        std::chrono::steady_clock::now() - start;
    ASSERT_TRUE(r) << rec.device;
    const Vec3 dr = rec.RotationError(r->T_imu_left);
    const Vec3 dp = r->T_imu_left.translation() - rec.T_imu_left.translation();
    std::cout << rec.device << " " << offset * 1e3 << " ms: rotation "
              << dr.transpose() / kDeg << " (sigma "
              << r->rotation_sigma.transpose() / kDeg << ") deg, position "
              << dp.transpose() * 1e3 << " (sigma "
              << r->position_sigma.transpose() * 1e3 << ") mm, offset "
              << (r->time_offset_s - offset) * 1e3 << " (sigma "
              << r->time_offset_sigma_s * 1e3 << ") ms, " << r->views
              << " views, " << took.count() << " s\n";
    const bool ideal = rec.device == "ideal";
    EXPECT_LT(dr.norm(), (ideal ? 0.1 : 0.6) * kDeg) << rec.device;
    EXPECT_LT(dp.norm(), ideal ? 0.003 : 0.025) << rec.device;
    EXPECT_NEAR(r->time_offset_s, offset, 0.001) << rec.device;
    for (int k = 0; k < 3; ++k) {
      EXPECT_LT(std::abs(dr[k]), 4 * r->rotation_sigma[k]) << rec.device << k;
      EXPECT_LT(std::abs(dp[k]), 4 * r->position_sigma[k]) << rec.device << k;
      EXPECT_LT(r->rotation_sigma[k], 1.0 * kDeg) << rec.device;
      EXPECT_LT(r->position_sigma[k], 0.02) << rec.device;
      squares += std::pow(dr[k] / r->rotation_sigma[k], 2) +
                 std::pow(dp[k] / r->position_sigma[k], 2);
      count += 2;
    }
  }
  // Neither much too small nor much too large on the whole
  const double ratio = std::sqrt(squares / count);
  std::cout << "error / sigma: " << ratio << " RMS\n";
  EXPECT_GT(ratio, 0.4);
  EXPECT_LT(ratio, 1.8);
}

// A drivetrain that only turns and drives on a flat floor can't show how high
// the camera sits above the IMU: that stays at the guess, and it says so
TEST(RigCalibratorTest, SaysWhatAFlatMotionDoesNotShow) {
  Recording rec;
  rec.path = [](double t) {
    return Recording::Make(0, 0, 0.45 * std::sin(1.3 * t),
                           Vec3(0.15 * std::sin(0.9 * t),
                                0.2 * std::sin(1.1 * t + 0.5), 1.0));
  };
  rec.options.T_imu_left = rec.T_imu_left;
  rec.options.T_imu_left.translation() += Vec3(0.02, -0.02, 0.05);
  const auto r = rec.Play().SolveImu();
  ASSERT_TRUE(r);
  const Vec3 dp = r->T_imu_left.translation() - rec.T_imu_left.translation();
  std::cout << "flat: position " << dp.transpose() * 1e3 << " (sigma "
            << r->position_sigma.transpose() * 1e3 << ") mm, rotation "
            << rec.RotationError(r->T_imu_left).transpose() / kDeg
            << " (sigma " << r->rotation_sigma.transpose() / kDeg
            << ") deg\n";
  EXPECT_GT(r->position_sigma.z(), 0.1);
  EXPECT_LT(r->position_sigma.x(), 0.05);
  EXPECT_LT(std::abs(dp.x()), 0.03);
}

TEST(RigCalibratorTest, SurvivesWrongViews) {
  Recording rec;
  rec.flipped_every = 12;
  rec.options.T_imu_left = rec.T_imu_left;
  const RigCalibrator c = rec.Play();
  const auto r = c.SolveImu();
  ASSERT_TRUE(r);
  EXPECT_LT(rec.RotationError(r->T_imu_left).norm(), 1.0 * kDeg);
  EXPECT_LT((r->T_imu_left.translation() - rec.T_imu_left.translation()).norm(),
            0.02);
}

TEST(RigCalibratorTest, RefusesTooLittle) {
  Recording rec;
  rec.seconds = 1.0;
  const RigCalibrator c = rec.Play();
  EXPECT_FALSE(c.SolveImu());
  RigCalibrator empty(rec.options);
  EXPECT_FALSE(empty.SolveStereo());
  EXPECT_FALSE(empty.SolveImu());
  // Too few corners, or all of them in one row
  BoardCorners row;
  for (int i = 0; i < 7; ++i) {
    row.ids.push_back(i);
    row.pixels.emplace_back(100 + 20 * i, 200);
  }
  EXPECT_FALSE(empty.AddViews(1, row, {})[0]);
  RigCalibrator::Options bad = rec.options;
  bad.left.intrinsics.clear();
  EXPECT_THROW(RigCalibrator{bad}, std::invalid_argument);
}

}  // namespace
}  // namespace vio
