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

#include "vio/live/LiveVio.h"

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <wpi/json.h>

#include "SyntheticWorld.h"

namespace vio {
namespace {

constexpr char kPresets[] = VIO_CORE_DIR "/imu-presets.json";
constexpr double kFps = 30.0;
constexpr int64_t kStart_ns = 5'000'000'000;

std::vector<double> Matrix(const Pose& T) {
  std::vector<double> v;
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) v.push_back(T.matrix()(r, c));
  }
  return v;
}

int64_t Ns(double t) {
  return kStart_ns + static_cast<int64_t>(std::llround(t * 1e9));
}

// A robot with the IMU off its centre and turned from its axes, driven round
// the synthetic room
struct Robot {
  test::Room room;
  test::Path path;
  test::StereoRig rig;
  Pose T_robot_imu = [] {
    Pose T = Pose::Identity();
    T.linear() = ExpSO3(Vec3(0, 0, 1.5707963)) * ExpSO3(Vec3(0.05, 0, 0));
    T.translation() = Vec3(-0.1, 0.05, 0.02);
    return T;
  }();

  wpi::json Config(const std::string& mode) const {
    const auto& c = rig.camera;
    wpi::json camera;
    camera["width"] = c.width;
    camera["height"] = c.height;
    camera["intrinsics"] = std::vector<double>{c.fx, c.fy, c.cx, c.cy};
    camera["distortion"] = std::vector<double>(5, 0.0);
    Pose right = Pose::Identity();
    right.translation().x() = c.baseline;
    wpi::json j;
    j["mode"] = mode;
    j["left"] = j["right"] = camera;
    j["left_from_right"] = Matrix(right);
    j["robot_from_camera"] = Matrix(rig.T_body_camera);
    if (mode == "vio") {
      j["imu_from_camera"] = Matrix(T_robot_imu.inverse() * rig.T_body_camera);
      wpi::json file;
      std::ifstream(kPresets) >> file;
      j["imu_preset"] = file.at("presets").at(0);
      j["imu_noise_scale"] = 1.0;
    }
    return j;
  }

  ImuSample Imu(double t) const {
    ImuSample s;
    s.timestamp_ns = Ns(t);
    s.has_gyro = s.has_accel = true;
    const Pose T = path.At(t) * T_robot_imu;
    s.gyro = T_robot_imu.linear().transpose() * path.AngularVelocityBody(t);
    constexpr double h = 1e-3;
    const Vec3 a =
        ((path.At(t + h) * T_robot_imu).translation() - 2.0 * T.translation() +
         (path.At(t - h) * T_robot_imu).translation()) /
        (h * h);
    s.accel = SpecificForce(T.linear(), a);
    return s;
  }
};

TEST(LiveVioTest, FollowsTheRobotInBothModes) {
  const Robot robot;
  for (const std::string mode : {"vo", "vio"}) {
    LiveVio live(robot.Config(mode).dump());
    const double t0 = 0.3;
    // The start: level, at the origin, facing x
    Pose start = Pose::Identity();
    start.linear() = ExpSO3(Vec3(0, 0, Yaw(robot.path.At(t0).linear())));
    start.translation() = robot.path.At(t0).translation();
    int imu = 0;
    wpi::json last;
    for (int k = 0; k < 90; ++k) {
      const double t = t0 + k / kFps;
      for (; imu / 400.0 <= t; ++imu) live.AddImu(robot.Imu(imu / 400.0));
      last = wpi::json::parse(live.Process(
          Ns(t), robot.rig.Render(robot.room, robot.path.At(t), false),
          robot.rig.Render(robot.room, robot.path.At(t), true)));
      ASSERT_EQ(last.at("status").get<std::string>(), "running");
    }
    const double end = t0 + 89 / kFps;
    const Pose truth = start.inverse() * robot.path.At(end);
    const auto pose = last.at("pose").get<std::vector<double>>();
    EXPECT_LT((Vec3(pose[0], pose[1], pose[2]) - truth.translation()).norm(),
              0.08)
        << mode;
    const Mat3 R = Eigen::Quaterniond(pose[3], pose[4], pose[5], pose[6])
                       .toRotationMatrix();
    EXPECT_LT(LogSO3(R.transpose() * truth.linear()).norm(), 0.03) << mode;
    const auto v = last.at("velocity").get<std::vector<double>>();
    const Vec3 true_v = start.linear().transpose() *
                        (robot.path.At(end + 0.01).translation() -
                         robot.path.At(end - 0.01).translation()) /
                        0.02;
    EXPECT_LT((Vec3(v[0], v[1], v[2]) - true_v).norm(), 0.2) << mode;
    EXPECT_EQ(last.at("restarts").get<int>(), 0);
  }
}

// A gyro far off its datasheet: raw readings before the device's own
// correction, or one that was moving while it calibrated itself
TEST(LiveVioTest, LearnsABiasFarBeyondTheDatasheet) {
  const Robot robot;
  wpi::json config = robot.Config("vio");
  wpi::json file;
  std::ifstream(kPresets) >> file;
  for (const auto& p : file.at("presets")) {
    if (p.at("name") == "pigeon2") config["imu_preset"] = p;
  }
  ASSERT_EQ(config["imu_preset"].at("name"), "pigeon2");
  config["imu_noise_scale"] = 10.0;
  const Vec3 bias(0.06, -0.05, 0.08);
  LiveVio live(config.dump());
  const double t0 = 0.3;
  const Pose start = robot.path.At(t0);
  int imu = 0;
  wpi::json last;
  double end = t0;
  for (int k = 0; k < 120; ++k) {
    const double t = end = t0 + k / kFps;
    for (; imu / 200.0 <= t; ++imu) {
      ImuSample s = robot.Imu(imu / 200.0);
      s.gyro += bias;
      live.AddImu(s);
    }
    last = wpi::json::parse(live.Process(
        Ns(t), robot.rig.Render(robot.room, robot.path.At(t), false),
        robot.rig.Render(robot.room, robot.path.At(t), true)));
  }
  Pose level = Pose::Identity();
  level.linear() = ExpSO3(Vec3(0, 0, Yaw(start.linear())));
  level.translation() = start.translation();
  const Vec3 truth = (level.inverse() * robot.path.At(end)).translation();
  const auto pose = last.at("pose").get<std::vector<double>>();
  EXPECT_LT((Vec3(pose[0], pose[1], pose[2]) - truth).norm(), 0.1);
  const auto b = last.at("gyroBias").get<std::vector<double>>();
  EXPECT_LT((Vec3(b[0], b[1], b[2]) - bias).norm(), 0.02);
  EXPECT_LT(std::abs(last.at("timeOffsetMs").get<double>()), 10.0);
}

TEST(LiveVioTest, WaitsForTheImuAndForATag) {
  const Robot robot;
  const cv::Mat left = robot.rig.Render(robot.room, robot.path.At(0), false);
  const cv::Mat right = robot.rig.Render(robot.room, robot.path.At(0), true);
  auto status = [&](LiveVio& live, double t) {
    return wpi::json::parse(live.Process(Ns(t), left, right))
        .at("status")
        .get<std::string>();
  };
  wpi::json config = robot.Config("vio");
  config["tags"] = wpi::json::parse(R"({"size_m": 0.1651, "layout": {"tags": [
    {"ID": 1, "pose": {"translation": {"x": 1, "y": 2, "z": 1},
     "rotation": {"quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}}}}],
    "field": {"length": 16, "width": 8}}})");
  LiveVio live(config.dump());
  EXPECT_FALSE(live.Ready(Ns(0)));
  EXPECT_EQ(status(live, 0.05), "waitingForImu");
  // Too few readings yet to level itself on
  for (int i = 0; i < 50; ++i) live.AddImu(robot.Imu(i / 400.0));
  EXPECT_EQ(status(live, 0.1), "waitingForImu");
  for (int i = 0; i < 100; ++i) live.AddImu(robot.Imu(i / 400.0));
  EXPECT_TRUE(live.Ready(Ns(0.2)));
  EXPECT_FALSE(live.Ready(Ns(0.3)));
  EXPECT_EQ(status(live, 0.2), "waitingForTag");
}

// Drives a robot, with its IMU, and parses what comes out
struct Drive {
  Robot robot;
  LiveVio live;
  int imu = 0;
  int k = 0;
  bool imu_works = true;
  static constexpr double kT0 = 0.3;

  explicit Drive(const std::string& mode) : live(Robot{}.Config(mode).dump()) {}
  double Time() const { return kT0 + (k - 1) / kFps; }  // of the last frame
  wpi::json Run(int frames) {
    wpi::json last;
    for (int i = 0; i < frames; ++i) {
      const double t = kT0 + k++ / kFps;
      for (; imu / 400.0 <= t; ++imu) {
        if (imu_works) live.AddImu(robot.Imu(imu / 400.0));
      }
      last = wpi::json::parse(live.Process(
          Ns(t), robot.rig.Render(robot.room, robot.path.At(t), false),
          robot.rig.Render(robot.room, robot.path.At(t), true)));
    }
    return last;
  }
};

Pose PoseOf(const wpi::json& j) {
  const auto v = j.at("pose").get<std::vector<double>>();
  Pose T = Pose::Identity();
  T.translation() = Vec3(v[0], v[1], v[2]);
  T.linear() = Eigen::Quaterniond(v[3], v[4], v[5], v[6]).toRotationMatrix();
  return T;
}

Vec3 VelocityOf(const wpi::json& j) {
  const auto v = j.at("velocity").get<std::vector<double>>();
  return Vec3(v[0], v[1], v[2]);
}

TEST(LiveVioTest, APoseFromRobotCodePlacesItOnTheField) {
  // The field is not where the path's own frame is
  Pose T_field_room = Pose::Identity();
  T_field_room.linear() = ExpSO3(Vec3(0, 0, 2.5));
  T_field_room.translation() = Vec3(5, 4, 0);
  for (const std::string mode : {"vo", "vio"}) {
    for (const bool before_first_frame : {true, false}) {
      Drive d(mode);
      auto truth = [&](double t) {
        return Rigid(T_field_room * d.robot.path.At(t));
      };
      double at = Drive::kT0;
      if (!before_first_frame) {
        const auto j = d.Run(12);
        EXPECT_FALSE(j.at("onField").get<bool>());
        EXPECT_EQ(j.at("fieldPoseId").get<int64_t>(), 0);
        at = d.Time() - 0.25;  // it arrives late
      }
      d.live.SetFieldPose(7, Ns(at), truth(at), 0.02, 0.01);
      auto j = d.Run(1);
      EXPECT_TRUE(j.at("onField").get<bool>());
      EXPECT_EQ(j.at("fieldPoseId").get<int64_t>(), 7);
      // Given again, it does nothing
      d.live.SetFieldPose(7, Ns(d.Time()), Pose::Identity(), 0.02, 0.01);
      j = d.Run(10);
      EXPECT_EQ(j.at("fieldPoseId").get<int64_t>(), 7);
      const Pose now = truth(d.Time());
      EXPECT_LT((PoseOf(j).translation() - now.translation()).norm(), 0.05)
          << mode << before_first_frame;
      EXPECT_LT(LogSO3(PoseOf(j).linear().transpose() * now.linear()).norm(),
                0.04)
          << mode << before_first_frame;
      const Vec3 v = (truth(d.Time() + 0.01).translation() -
                      truth(d.Time() - 0.01).translation()) /
                     0.02;
      EXPECT_LT((VelocityOf(j) - v).norm(), 0.25) << mode << before_first_frame;
      // The uncertainty given is still there: odometry cannot reduce it
      const auto sigma = j.at("stdDevs").get<std::vector<double>>();
      EXPECT_GT(sigma[0], 0.015);
      EXPECT_LT(sigma[0], 0.08);
      const auto all = j.at("stdDevs3d").get<std::vector<double>>();
      ASSERT_EQ(all.size(), 6u);
      EXPECT_EQ(all[0], sigma[0]);
      EXPECT_EQ(all[5], sigma[2]);
    }
  }
}

TEST(LiveVioTest, StartsOverWhenTheImuWasGone) {
  Drive d("vio");
  auto error = [&](const wpi::json& j) {
    return (PoseOf(j).translation() - d.robot.path.At(d.Time()).translation())
        .norm();
  };
  d.Run(10);
  d.live.SetFieldPose(1, Ns(d.Time()), d.robot.path.At(d.Time()), 0.02, 0.01);
  EXPECT_TRUE(d.Run(5).at("onField").get<bool>());
  // A short gap: the cameras carry it
  d.imu_works = false;
  auto j = d.Run(12);  // 0.4 s
  EXPECT_EQ(j.at("status"), "running");
  EXPECT_TRUE(j.at("onField").get<bool>());
  EXPECT_LT(error(j), 0.1);
  d.imu_works = true;
  j = d.Run(10);
  EXPECT_EQ(j.at("status"), "running");
  EXPECT_EQ(j.at("restarts").get<int>(), 0);
  EXPECT_LT(error(j), 0.1);
  // A long one: no pose at all, rather than a wrong one
  d.imu_works = false;
  j = d.Run(17);
  EXPECT_EQ(j.at("status"), "waitingForImu");
  EXPECT_FALSE(j.contains("pose"));
  EXPECT_EQ(j.at("restarts").get<int>(), 1);
  EXPECT_EQ(d.Run(10).at("status"), "waitingForImu");
  // Back, but its place on the field is lost until it is told again. The old
  // pose, which robot code repeats, does not count.
  d.imu_works = true;
  d.live.SetFieldPose(1, Ns(Drive::kT0 + 0.3), Pose::Identity(), 0.02, 0.01);
  j = d.Run(20);
  EXPECT_EQ(j.at("status"), "running");
  EXPECT_FALSE(j.at("onField").get<bool>());
  EXPECT_EQ(j.at("restarts").get<int>(), 1);
  d.live.SetFieldPose(2, Ns(d.Time()), d.robot.path.At(d.Time()), 0.02, 0.01);
  j = d.Run(10);
  EXPECT_TRUE(j.at("onField").get<bool>());
  EXPECT_LT(error(j), 0.1);
}

TEST(LiveVioTest, APoseTurnsTheVelocityAndKeepsTheTilt) {
  for (const std::string mode : {"vo", "vio"}) {
    Drive a(mode), b(mode);
    a.Run(8);
    b.Run(8);
    Pose flat = Pose::Identity();
    flat.linear() = ExpSO3(Vec3(0, 0, -1.2));
    flat.translation() = Vec3(3, 2, 0);
    // Just before the next frame, whose time the learned offset moves a little
    b.live.SetFieldPose(1, Ns(b.Time() + 1.0 / kFps - 0.005), flat, 0.05, 0.02);
    const auto without = a.Run(1), with = b.Run(1);
    EXPECT_LT((PoseOf(with).translation() - flat.translation()).norm(), 0.03);
    EXPECT_NEAR(Yaw(PoseOf(with).linear()), -1.2, 0.03);
    // The same speed, seen from the robot
    EXPECT_LT((PoseOf(with).linear().transpose() * VelocityOf(with) -
               PoseOf(without).linear().transpose() * VelocityOf(without))
                  .norm(),
              0.02)
        << mode;
    if (mode == "vio") {
      EXPECT_LT((PoseOf(with).linear().transpose() * Vec3::UnitZ() -
                 PoseOf(without).linear().transpose() * Vec3::UnitZ())
                    .norm(),
                1e-6);
    }
  }
}

TEST(LiveVioTest, IgnoresAPoseItCannotPlace) {
  Drive d("vio");
  d.Run(5);
  Pose somewhere = Pose::Identity();
  somewhere.translation() = Vec3(5, 4, 0);
  // From before it started
  d.live.SetFieldPose(1, Ns(Drive::kT0 - 0.2), somewhere, 0.05, 0.02);
  EXPECT_EQ(d.Run(1).at("fieldPoseId").get<int64_t>(), 0);
  // Not yet
  d.live.SetFieldPose(1, Ns(d.Time() + 2.5 / kFps), somewhere, 0.05, 0.02);
  EXPECT_EQ(d.Run(2).at("fieldPoseId").get<int64_t>(), 0);
  // A repeat with a later time does not put it off
  d.live.SetFieldPose(1, Ns(d.Time() + 10), somewhere, 0.05, 0.02);
  EXPECT_EQ(d.Run(1).at("fieldPoseId").get<int64_t>(), 1);
  EXPECT_THROW(d.live.SetFieldPose(2, Ns(1), somewhere, 0.0, 0.02),
               std::exception);
  somewhere.translation().x() = std::nan("");
  EXPECT_THROW(d.live.SetFieldPose(2, Ns(1), somewhere, 0.05, 0.02),
               std::exception);
}

TEST(LiveVioTest, APoseStandsInForTheFirstTag) {
  const Robot robot;
  wpi::json config = robot.Config("vo");
  config["tags"] = wpi::json::parse(R"({"size_m": 0.1651, "layout": {"tags": [
    {"ID": 1, "pose": {"translation": {"x": 1, "y": 2, "z": 1},
     "rotation": {"quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}}}}],
    "field": {"length": 16, "width": 8}}})");
  LiveVio live(config.dump());
  auto run = [&](double t) {
    return wpi::json::parse(live.Process(
        Ns(t), robot.rig.Render(robot.room, robot.path.At(t), false),
        robot.rig.Render(robot.room, robot.path.At(t), true)));
  };
  auto j = run(0.1);
  EXPECT_EQ(j.at("status").get<std::string>(), "waitingForTag");
  EXPECT_FALSE(j.at("onField").get<bool>());
  live.SetFieldPose(1, Ns(0.12), robot.path.At(0.12), 0.05, 0.02);
  j = run(0.13);
  EXPECT_EQ(j.at("status").get<std::string>(), "running");
  EXPECT_TRUE(j.at("onField").get<bool>());
}

TEST(LiveVioTest, LearnsWhatTheCalibrationIsOffByAndStartsFromIt) {
  const Robot robot;
  wpi::json config = robot.Config("vio");
  // As if calibrated with the right camera turned by half a pixel
  Pose right = Pose::Identity();
  right.translation().x() = robot.rig.camera.baseline;
  right.linear() = ExpSO3(Vec3(0, -0.5 / robot.rig.camera.fx, 0));
  config["left_from_right"] = Matrix(right);
  const auto run = [&](const wpi::json& c, int frames) {
    LiveVio live(c.dump());
    wpi::json last;
    int imu = 0;
    for (int k = 0; k < frames; ++k) {
      const double t = 0.3 + k / kFps;
      for (; imu / 400.0 <= t; ++imu) live.AddImu(robot.Imu(imu / 400.0));
      last = wpi::json::parse(live.Process(
          Ns(t), robot.rig.Render(robot.room, robot.path.At(t), false),
          robot.rig.Render(robot.room, robot.path.At(t), true)));
    }
    return last;
  };
  EXPECT_FALSE(run(config, 1).contains("disparityOffsetPx"));
  config["disparity"] = wpi::json::object();
  const wpi::json learned = run(config, 240);
  EXPECT_GT(learned.at("disparityPairs").get<int>(), 3);
  EXPECT_NEAR(learned.at("disparityOffsetPx").get<double>(), 0.5, 0.25);
  EXPECT_LT(learned.at("disparityOffsetSigmaPx").get<double>(), 0.5);

  config["disparity"]["offset_px"] = learned.at("disparityOffsetPx");
  config["disparity"]["offset_sigma_px"] = 0.2;
  config["disparity"]["slope_px"] = learned.at("disparitySlopePx");
  const wpi::json next = run(config, 1);
  EXPECT_EQ(next.at("disparityOffsetPx"), learned.at("disparityOffsetPx"));
  EXPECT_EQ(next.at("disparitySlopePx"), learned.at("disparitySlopePx"));
  EXPECT_NEAR(next.at("disparityOffsetSigmaPx").get<double>(), 0.2, 1e-9);
  EXPECT_EQ(next.at("disparityPairs").get<int>(), 0);

  // The same on images shrunk for tracking: in and out it stays in pixels of
  // the camera's own
  config["tracking_width"] = robot.rig.camera.width / 2;
  const wpi::json small = run(config, 1);
  for (const char* key : {"disparityOffsetPx", "disparitySlopePx",
                          "disparityOffsetSigmaPx", "disparitySlopeSigmaPx"}) {
    EXPECT_NEAR(small.at(key).get<double>(), next.at(key).get<double>(), 1e-9)
        << key;
  }
  // Fewer pixels say less, so here the start must not hold it back
  config["disparity"] = {{"offset_sigma_px", 1.4}, {"slope_sigma_px", 1.4}};
  const wpi::json shrunk = run(config, 240);
  const double error = shrunk.at("disparityOffsetPx").get<double>() - 0.5;
  EXPECT_LT(std::abs(error), 0.25);
  EXPECT_LT(std::abs(error), shrunk.at("disparityOffsetSigmaPx").get<double>());
}

// Learned standing still, then used by one that starts while it drives
TEST(LiveVioTest, FollowsTheTightSolveWhenAsked) {
  const Robot robot;
  wpi::json config = robot.Config("vio");
  const auto run = [&] {
    LiveVio live(config.dump());
    wpi::json last;
    int imu = 0;
    for (int k = 0; k < 60; ++k) {
      const double t = 0.3 + k / kFps;
      for (; imu / 400.0 <= t; ++imu) live.AddImu(robot.Imu(imu / 400.0));
      last = wpi::json::parse(live.Process(
          Ns(t), robot.rig.Render(robot.room, robot.path.At(t), false),
          robot.rig.Render(robot.room, robot.path.At(t), true)));
    }
    return last;
  };
  EXPECT_FALSE(run().contains("tightResults"));
  config["tight"] = true;
  const wpi::json tight = run();
  EXPECT_GT(tight.at("tightResults").get<int>(), 5);
  EXPECT_TRUE(tight.at("tightActive").get<bool>());
  // It starts in motion: while the filter still finds its tilt, one may differ
  EXPECT_LE(tight.at("tightRefused").get<int>(), 1);
  EXPECT_EQ(tight.at("restarts").get<int>(), 0);
}

TEST(LiveVioTest, LearnsWhichWayIsUp) {
  const Robot robot;
  const Vec3 truth = robot.T_robot_imu.linear().transpose() * Vec3::UnitZ();
  wpi::json config = robot.Config("vio");
  config["learn_level"] = true;
  LiveVio learn(config.dump());
  Pose stand = Pose::Identity();
  stand.translation() = Vec3(0, 0, 0.6);
  const cv::Mat left = robot.rig.Render(robot.room, stand, false);
  const cv::Mat right = robot.rig.Render(robot.room, stand, true);
  ImuSample s;
  s.has_gyro = s.has_accel = true;
  s.accel = SpecificForce(robot.T_robot_imu.linear(), Vec3::Zero());
  int imu = 0;
  wpi::json level;
  for (int k = 0; k < 100; ++k) {
    const double t = 0.3 + k / kFps;
    for (; imu / 400.0 <= t; ++imu) {
      s.timestamp_ns = Ns(imu / 400.0);
      learn.AddImu(s);
    }
    level = wpi::json::parse(learn.Process(Ns(t), left, right)).at("level");
    if (k == 30) {
      EXPECT_FALSE(level.at("ok").get<bool>());
    }
  }
  ASSERT_TRUE(level.at("ok").get<bool>()) << level.dump();
  EXPECT_TRUE(level.at("atRest").get<bool>());
  EXPECT_LT(level.at("mountingDeg").get<double>(), 0.2);
  const auto up = level.at("up").get<std::vector<double>>();
  EXPECT_LT((Vec3(up[0], up[1], up[2]) - truth).norm(), 0.003);

  config = robot.Config("vio");
  config["level_up"] = level.at("up");
  LiveVio live(config.dump());
  imu = 0;
  wpi::json last;
  for (int k = 0; k < 10; ++k) {
    const double t = 0.3 + k / kFps;
    for (; imu / 400.0 <= t; ++imu) live.AddImu(robot.Imu(imu / 400.0));
    last = wpi::json::parse(live.Process(
        Ns(t), robot.rig.Render(robot.room, robot.path.At(t), false),
        robot.rig.Render(robot.room, robot.path.At(t), true)));
  }
  EXPECT_FALSE(last.contains("level"));
  const Vec3 seen = PoseOf(last).linear().transpose() * Vec3::UnitZ();
  const Vec3 is =
      robot.path.At(0.3 + 9 / kFps).linear().transpose() * Vec3::UnitZ();
  EXPECT_LT((seen - is).norm(), 0.04);

  config["level_up"] = std::vector<double>{0, 0, 0};
  EXPECT_THROW(LiveVio(config.dump()), std::exception);
}

TEST(LiveVioTest, RefusesWhatCannotWork) {
  const Robot robot;
  wpi::json config = robot.Config("vio");
  auto refused = [](const wpi::json& c) {
    EXPECT_THROW(LiveVio(c.dump()), std::exception);
  };
  wpi::json bad = config;
  bad["imu_preset"]["outputs"]["raw_accel"] = false;
  refused(bad);
  bad = config;
  bad["left_from_right"][3] = -0.12;  // left and right swapped
  refused(bad);
  bad = config;
  bad["robot_from_camera"][0] = 2.0;
  refused(bad);
  bad = config;
  bad["right"]["width"] = 640;
  refused(bad);
  LiveVio live(config.dump());
  const cv::Mat small(10, 10, CV_8UC1);
  EXPECT_THROW(live.Process(Ns(0), small, small), std::exception);
}

TEST(LiveImuCalibrationTest, ReportsAsJson) {
  const Robot robot;
  LiveImuCalibration live(robot.Config("vo").dump());
  live.Process(Ns(0), robot.rig.Render(robot.room, robot.path.At(0), false),
               robot.rig.Render(robot.room, robot.path.At(0), true));
  const wpi::json r = wpi::json::parse(live.Solve());
  EXPECT_FALSE(r.at("ok").get<bool>());
  EXPECT_FALSE(r.at("problem").get<std::string>().empty());
}

}  // namespace
}  // namespace vio
