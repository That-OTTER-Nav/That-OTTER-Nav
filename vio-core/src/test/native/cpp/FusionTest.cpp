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

#include "vio/fusion/Fusion.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>

#include "SyntheticWorld.h"
#include "vio/Frames.h"
#include "vio/imu/Imu.h"

namespace vio {
namespace {

const std::string kPresets = std::string(VIO_CORE_DIR) + "/imu-presets.json";

constexpr double kFrameRate = 30.0;
// VO noise per frame, about what the stereo front end gives on a real robot
// camera: worse than on the rendered room
constexpr double kVoRotSigma = 0.002;    // rad
constexpr double kVoTransSigma = 0.004;  // m

Vec3 Velocity(const test::Path& path, double t) {
  constexpr double h = 1e-4;
  return (path.At(t + h).translation() - path.At(t - h).translation()) /
         (2.0 * h);
}

Mat6 Diag6(double rot_sigma, double trans_sigma) {
  Mat6 c = Mat6::Zero();
  c.diagonal() << Vec3::Constant(rot_sigma * rot_sigma),
      Vec3::Constant(trans_sigma * trans_sigma);
  return c;
}

Pose Perturb(const Pose& T, double rot_sigma, double trans_sigma, Rng& rng) {
  Vec6 n;
  n << rot_sigma * rng.Normal3(), trans_sigma * rng.Normal3();
  return T * ExpSE3(n);
}

int64_t Ns(double t) { return static_cast<int64_t>(std::llround(t * 1e9)); }

// A still IMU reading for body attitude R, with a gyro bias
ImuSample StillSample(int64_t t_ns, const Mat3& R, const Vec3& gyro_bias) {
  ImuSample s;
  s.timestamp_ns = t_ns;
  s.has_gyro = s.has_accel = true;
  s.gyro = gyro_bias;
  s.accel = R.transpose() * Vec3(0.0, 0.0, kGravity);
  return s;
}

struct Errors {
  double position = 0.0;  // m
  double yaw = 0.0;       // rad
};

Errors Compare(const Pose& estimate, const Pose& truth) {
  return {(estimate.translation() - truth.translation()).norm(),
          std::abs(WrapAngle(Yaw(estimate.linear()) - Yaw(truth.linear())))};
}

// Drives mode a (PoseFilter on VO) and mode b (Eskf on IMU + VO) through the
// same path with the same VO noise. tag_at(t) says whether a field pose
// arrives at frame time t.
struct Scenario {
  std::string preset = "systemcore";
  uint64_t seed = 1;
  double seconds = 60.0;
  std::function<bool(double)> tag_at = [](double) { return false; };
  // Frames where the VO loses track (blur, a bump, a bare wall). Mode a then
  // coasts at constant velocity with 100x covariance, as StereoOdometry does;
  // mode b coasts on the IMU.
  std::function<bool(double)> vo_lost = [](double) { return false; };
  double tag_rot_sigma = 0.01, tag_trans_sigma = 0.05;
  // Seconds the robot sits still before it moves (disabled before a match):
  // mode b takes stationary updates then, which learn the gyro bias
  double still_s = 0.0;
  // Called after each frame with the time and both estimates
  std::function<void(double, const PoseFilter&, const Eskf&)> on_frame;
  // Edits the preset the simulated device is drawn from (not the filter's)
  std::function<void(ImuPreset&)> tweak_device;

  Errors vo, vio;  // RMS over the run (ATE, no alignment: same start)
  double mean_nees = 0.0;

  void Go() {
    const test::Path path;
    const ImuPreset p = ImuPreset::Load(kPresets, preset);
    ImuPreset device = p;
    if (tweak_device) tweak_device(device);
    ImuSimulator imu(device, seed);
    Rng rng(seed * 7919 + 1);

    const Pose start = path.At(0.0);
    PoseFilter vo_filter;
    vo_filter.Reset(start, Mat6::Identity() * 1e-8);
    Eskf eskf(Eskf::Options::FromPreset(p));
    // Clock: the still lead-in runs from 0 to still_s, then the path's t = 0
    const int64_t t0 = Ns(still_s);
    auto at = [&](double t) { return t0 + Ns(t); };
    eskf.Initialize(0, start,
                    still_s > 0.0 ? Vec3::Zero() : Velocity(path, 0.0),
                    Mat6::Identity() * 1e-8);

    const Mat6 vo_cov = Diag6(kVoRotSigma, kVoTransSigma);
    const Mat6 tag_cov = Diag6(tag_rot_sigma, tag_trans_sigma);
    const double imu_dt = 1.0 / p.model.rate_hz;
    if (still_s > 0.0) {
      StationaryDetector still;
      const Vec3 at_rest = SpecificForce(start.linear(), Vec3::Zero());
      int64_t next_frame = Ns(1.0 / kFrameRate);
      for (int i = 0; i * imu_dt < still_s; ++i) {
        const int64_t t = Ns(i * imu_dt);
        const ImuSample s =
            imu.Sample(t, Vec3::Zero(), at_rest, Yaw(start.linear()));
        still.Add(s);
        eskf.Propagate(s);
        if (t >= next_frame) {
          if (still.IsStationary()) eskf.UpdateStationary(still.meanGyro());
          next_frame += Ns(1.0 / kFrameRate);
        }
      }
      // The path starts moving: reset to its start, keeping the biases
      eskf.ResetPose(t0, start, Velocity(path, 0.0), Mat6::Identity() * 1e-8);
    }
    int imu_i = 0, frames = 0;
    double nees_sum = 0.0;
    Errors vo_sq, vio_sq;
    Pose last_frame = start;
    Pose last_motion = Pose::Identity();
    for (int k = 1; k / kFrameRate <= seconds; ++k) {
      const double tf = k / kFrameRate;
      for (; imu_i * imu_dt <= tf; ++imu_i) {
        const double t = imu_i * imu_dt;
        const Pose T = path.At(t);
        eskf.Propagate(
            imu.Sample(at(t), path.AngularVelocityBody(t),
                       SpecificForce(T.linear(), path.AccelerationWorld(t)),
                       Yaw(T.linear())));
      }
      eskf.PropagateTo(at(tf));
      const Pose truth = path.At(tf);
      const Pose motion = Perturb(last_frame.inverse() * truth, kVoRotSigma,
                                  kVoTransSigma, rng);
      last_frame = truth;
      if (vo_lost(tf)) {
        vo_filter.Predict(at(tf), last_motion, vo_cov * 100.0);
        eskf.ClonePose();
      } else {
        vo_filter.Predict(at(tf), motion, vo_cov);
        eskf.UpdateRelativePose(motion, vo_cov);
        last_motion = motion;
      }
      if (tag_at(tf)) {
        PoseMeasurement m{at(tf),
                          Perturb(truth, tag_rot_sigma, tag_trans_sigma, rng),
                          tag_cov};
        vo_filter.UpdateFieldPose(m);
        eskf.UpdateFieldPose(m);
      }
      const Errors a = Compare(vo_filter.pose(), truth);
      const Errors b = Compare(eskf.pose(), truth);
      vo_sq.position += a.position * a.position;
      vo_sq.yaw += a.yaw * a.yaw;
      vio_sq.position += b.position * b.position;
      vio_sq.yaw += b.yaw * b.yaw;
      const Vec6 e = LogSE3(eskf.pose().inverse() * truth);
      nees_sum += e.dot(eskf.poseCovariance().ldlt().solve(e));
      ++frames;
      if (on_frame) on_frame(tf, vo_filter, eskf);
    }
    vo = {std::sqrt(vo_sq.position / frames), std::sqrt(vo_sq.yaw / frames)};
    vio = {std::sqrt(vio_sq.position / frames), std::sqrt(vio_sq.yaw / frames)};
    mean_nees = nees_sum / frames;
  }
};

TEST(EskfTest, ImuFusionBeatsVoAlone) {
  // Exit criterion: mode b beats mode a. RMS over 60 s, averaged over seeds.
  //
  // Heading: the gyro beats summed VO rotation noise outright. Position:
  // with VO that never fails and independent noise per frame, the IMU cannot
  // beat the random walk of summed VO translations (it observes no absolute
  // velocity, so long-run displacement still comes only from the VO), and
  // the two come out about equal. Where it wins is when the VO loses track:
  // here 0.5 s blackouts every 6 s.
  //
  // The robot first sits still for 5 s, as it does disabled before a match:
  // stationary updates learn the gyro bias (SystemCore's LSM6DSV32X: +/-1
  // dps zero-rate level, which VO alone takes most of a minute to learn).
  auto blackout = [](double t) { return std::fmod(t, 6.0) > 5.5; };
  for (const char* preset : {"systemcore", "pigeon2", "navx2-mxp"}) {
    for (bool dropouts : {false, true}) {
      Errors vo, vio;
      constexpr int seeds = 6;
      for (int seed = 1; seed <= seeds; ++seed) {
        Scenario run;
        run.preset = preset;
        run.seed = seed;
        run.still_s = 5.0;  // disabled before the match
        if (dropouts) run.vo_lost = blackout;
        run.Go();
        vo.position += run.vo.position / seeds;
        vio.position += run.vio.position / seeds;
        vo.yaw += run.vo.yaw / seeds;
        vio.yaw += run.vio.yaw / seeds;
      }
      std::printf(
          "%-10s %s RMS over 60 s: VO only %.3f m / %.2f deg, VIO %.3f m / "
          "%.2f deg\n",
          preset, dropouts ? "VO dropouts" : "VO steady ", vo.position,
          vo.yaw * 180 / 3.14159265, vio.position, vio.yaw * 180 / 3.14159265);
      EXPECT_LT(vio.yaw, 0.5 * vo.yaw) << preset;
      if (dropouts) {
        EXPECT_LT(vio.position, 0.7 * vo.position) << preset;
      } else {
        EXPECT_LT(vio.position, 1.25 * vo.position) << preset;
      }
    }
  }
}

TEST(EskfTest, CovarianceIsConsistent) {
  double nees = 0.0;
  constexpr int seeds = 4;
  for (int seed = 1; seed <= seeds; ++seed) {
    Scenario run;
    run.seed = seed;
    run.seconds = 30.0;
    run.Go();
    nees += run.mean_nees / seeds;
  }
  std::printf("ESKF pose NEES: mean %.2f (6 = consistent)\n", nees);
  EXPECT_GT(nees, 1.5);
  EXPECT_LT(nees, 18.0);
}

TEST(EskfTest, LevelsFromGravityAndMovesIntoTheFieldFrame) {
  const ImuPreset p = ImuPreset::Load(kPresets, "systemcore");
  // A robot standing still at a field pose, tilted a little
  Pose field = Pose::Identity();
  field.linear() = (Eigen::AngleAxisd(1.0, Vec3::UnitZ()) *
                    Eigen::AngleAxisd(0.05, Vec3::UnitY()) *
                    Eigen::AngleAxisd(-0.03, Vec3::UnitX()))
                       .toRotationMatrix();
  field.translation() = Vec3(3.0, 2.0, 0.0);
  const Vec3 still = SpecificForce(field.linear(), Vec3::Zero());

  Eskf eskf(Eskf::Options::FromPreset(p));
  eskf.InitializeFromGravity(0, still);
  // Roll and pitch come from gravity; yaw is zero until a tag
  const Mat3 R = eskf.pose().linear();
  EXPECT_NEAR((R.transpose() * Vec3::UnitZ() -
               field.linear().transpose() * Vec3::UnitZ())
                  .norm(),
              0.0, 1e-9);
  EXPECT_NEAR(Yaw(R), 0.0, 1e-9);

  ImuSimulator imu(p, 2);
  Rng rng(3);
  const Mat6 tag_cov = Diag6(0.01, 0.05);
  for (int i = 1; i <= 400; ++i) {
    eskf.Propagate(imu.Sample(Ns(i / 400.0), Vec3::Zero(), still, 1.0));
  }
  EXPECT_FALSE(eskf.localized());
  EXPECT_EQ(eskf.UpdateFieldPose({Ns(1.0), field, tag_cov}),
            UpdateResult::kRelocalized);
  EXPECT_TRUE(eskf.localized());
  const Errors e = Compare(eskf.pose(), field);
  EXPECT_LT(e.position, 0.01);
  EXPECT_LT(e.yaw, 0.01);

  // A wrong tag pose (a misidentified tag) is gated out...
  Pose wrong = field;
  wrong.translation() += Vec3(2.0, 0.0, 0.0);
  EXPECT_EQ(eskf.UpdateFieldPose({Ns(1.0), wrong, tag_cov}),
            UpdateResult::kRejected);
  EXPECT_LT(Compare(eskf.pose(), field).position, 0.01);
  // ...until it keeps coming: then the filter re-anchors on it
  UpdateResult last = UpdateResult::kApplied;
  for (int i = 0; i < 4; ++i) {
    last = eskf.UpdateFieldPose({Ns(1.0), wrong, tag_cov});
  }
  EXPECT_EQ(last, UpdateResult::kRelocalized);
  EXPECT_LT(Compare(eskf.pose(), wrong).position, 0.05);
}

// Started while driving at a steady speed, which the accelerometer cannot see:
// the first VO motions are believed, not gated out
TEST(EskfTest, StartsOnAMovingRobot) {
  const Vec3 v(2.5, 0.0, 0.0);
  Eskf eskf{Eskf::Options{}};
  eskf.InitializeFromGravity(0, SpecificForce(Mat3::Identity(), Vec3::Zero()));
  Pose step = Pose::Identity();
  step.translation() = v * 0.05;
  int64_t t = 0;
  for (int k = 0; k < 20; ++k) {
    for (int i = 0; i < 10; ++i) {
      t += 5'000'000;
      eskf.Propagate(StillSample(t, Mat3::Identity(), Vec3::Zero()));
    }
    EXPECT_EQ(eskf.UpdateRelativePose(step, Diag6(1e-3, 2e-3)),
              UpdateResult::kApplied)
        << k;
  }
  EXPECT_LT((eskf.velocity() - v).norm(), 0.05);
  EXPECT_LT((eskf.pose().translation() - v * 1.0).norm(), 0.05);

  // Shaking says less about which way is up than standing does
  Eskf calm{Eskf::Options{}}, shaken{Eskf::Options{}};
  calm.InitializeFromGravity(0, Vec3(0, 0, 9.81), 0.05);
  shaken.InitializeFromGravity(0, Vec3(0, 0, 9.81), 2.0);
  EXPECT_GT(shaken.poseCovariance()(0, 0), 10.0 * calm.poseCovariance()(0, 0));
}

// Started while speeding up: the accelerometer's "up" is 11 deg off, and too
// steady to give that away. Told that it moved, the filter finds the tilt from
// the VO motions; otherwise it blames the accelerometer's bias.
TEST(EskfTest, FindsTheTiltOfAStartInMotion) {
  const Vec3 a(2.0, 0.0, 0.0), v0(1.0, 0.0, 0.0);
  auto tilt_after = [&](bool widen) {
    Eskf eskf{Eskf::Options{}};
    ImuSample s;
    s.has_gyro = s.has_accel = true;
    s.accel = SpecificForce(Mat3::Identity(), a);
    eskf.InitializeFromGravity(0, s.accel);
    EXPECT_NEAR(LogSO3(eskf.pose().linear()).norm(), 0.2, 0.01);
    for (int k = 0; k < 30; ++k) {
      for (int i = 0; i < 10; ++i) {
        s.timestamp_ns += 5'000'000;
        eskf.Propagate(s);
      }
      Pose step = Pose::Identity();
      const double t = k * 0.05;
      step.translation() = v0 * 0.05 + a * (0.05 * t + 0.5 * 0.05 * 0.05);
      eskf.UpdateRelativePose(step, Diag6(1e-3, 2e-3));
      if (k == 0 && widen) {
        const double before = eskf.tiltSigma();
        eskf.WidenTilt(0.2);
        EXPECT_NEAR(eskf.tiltSigma(), std::hypot(before, 0.2), 0.01);
      }
    }
    const Vec3 up = eskf.pose().linear() * Vec3::UnitZ();
    return std::acos(std::fmin(up.z(), 1.0));
  };
  EXPECT_LT(tilt_after(true), 0.02);
  EXPECT_GT(tilt_after(false), 0.05);
}

// A robot drives about level: its "up" replaces the accelerometer's. What the
// tilt has no say in stays: position, the velocity the body feels, and whether
// the filter has its place on the field.
TEST(EskfTest, StandsUprightWhenTold) {
  const Vec3 up = Vec3(0.1, -0.2, 1.0).normalized();  // a tilted mount
  for (const bool placed : {false, true}) {
    Eskf eskf{Eskf::Options{}};
    Pose start = Pose::Identity();
    start.linear() = ExpSO3(Vec3(0.3, 0.1, 0.8));
    start.translation() = Vec3(1.0, 2.0, 0.5);
    eskf.Initialize(Ns(1.0), start, Vec3(1.0, 0.5, 0.0), Diag6(0.01, 0.1));
    if (placed) eskf.MarkLocalized();
    const Vec3 felt = eskf.pose().linear().transpose() * eskf.velocity();
    eskf.SetUp(up, 0.05);
    EXPECT_LT((eskf.pose().linear() * up - Vec3::UnitZ()).norm(), 1e-9);
    EXPECT_LT(
        (eskf.pose().linear().transpose() * eskf.velocity() - felt).norm(),
        1e-9);
    EXPECT_LT((eskf.pose().translation() - start.translation()).norm(), 1e-12);
    EXPECT_NEAR(eskf.tiltSigma(), 0.05, 0.002);
    EXPECT_EQ(eskf.localized(), placed);
    EXPECT_EQ(eskf.timestamp_ns(), Ns(1.0));
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eskf::Cov>(eskf.covariance())
                  .eigenvalues()
                  .minCoeff(),
              -1e-9);
  }
}

// On a slope, or with the IMU mounted askew or on its side: only the tilt is
// uncertain. Taken along the IMU's own axes instead, part of it was yaw, which
// then turned by up to 10 deg.
TEST(EskfTest, AnUncertainTiltLeavesTheYawAlone) {
  for (const Vec3& tilted : {Vec3(0, 0, 0), Vec3(0, 0.26, 0),
                             Vec3(-0.26, 0.1, 0), Vec3(0, 1.57, 0)}) {
    const Mat3 R = ExpSO3(tilted);
    const Vec3 up = R.transpose() * Vec3::UnitZ();
    Eskf eskf{Eskf::Options{}};
    // The accelerometer varies by 2 m/s^2: a tilt known to about 0.2 rad
    eskf.InitializeFromGravity(0, SpecificForce(R, Vec3::Zero()), 2.0);
    auto yaw_sigma = [&](const Vec3& about) {
      return std::sqrt(
          about.dot(eskf.poseCovariance().topLeftCorner<3, 3>() * about));
    };
    EXPECT_NEAR(eskf.tiltSigma(), 0.21, 0.01);
    EXPECT_NEAR(yaw_sigma(up), 1e-4, 1e-6);
    // Both directions of the tilt are as uncertain
    EXPECT_NEAR(yaw_sigma(up.unitOrthogonal()), 0.21, 0.01);
    EXPECT_NEAR(yaw_sigma(up.cross(up.unitOrthogonal())), 0.21, 0.01);
    // Told what is up after all, it still knows the yaw
    const Vec3 level =
        R.transpose() * ExpSO3(Vec3(0.2, 0.1, 0)) * Vec3::UnitZ();
    eskf.SetUp(level, 0.05);
    EXPECT_NEAR(yaw_sigma(level), 1e-4, 1e-6);
    EXPECT_NEAR(eskf.tiltSigma(), 0.05, 0.001);
  }
}

TEST(EskfTest, FieldPositionCorrectsThePositionAndKeepsTheYaw) {
  Eskf eskf{Eskf::Options{}};
  Mat6 cov = Mat6::Identity() * 1e-4;
  cov.bottomRightCorner<3, 3>() = Mat3::Identity() * 0.04;  // 0.2 m
  Pose start = Pose::Identity();
  start.linear() = ExpSO3(Vec3(0, 0, 0.7));
  eskf.Initialize(Ns(1.0), start, Vec3::Zero(), cov);

  PositionMeasurement m;
  m.timestamp_ns = Ns(1.0);
  m.p_world_body = Vec3(0.3, -0.2, 0.1);
  m.covariance = Mat3::Identity() * 1e-4;
  // No field frame yet: a position without a yaw cannot place the filter
  EXPECT_EQ(eskf.UpdateFieldPosition(m), UpdateResult::kRejected);
  EXPECT_LT(eskf.pose().translation().norm(), 1e-12);

  eskf.MarkLocalized();
  EXPECT_EQ(eskf.UpdateFieldPosition(m), UpdateResult::kApplied);
  EXPECT_LT((eskf.pose().translation() - m.p_world_body).norm(), 2e-3);
  EXPECT_LT(LogSO3(start.linear().transpose() * eskf.pose().linear()).norm(),
            1e-9);

  // Far outside the uncertainty: gated, however often it repeats
  m.p_world_body = Vec3(3.0, 0, 0);
  const Vec3 before = eskf.pose().translation();
  for (int i = 0; i < 20; ++i) {
    EXPECT_EQ(eskf.UpdateFieldPosition(m), UpdateResult::kRejected);
  }
  EXPECT_LT((eskf.pose().translation() - before).norm(), 1e-12);
}

TEST(EskfTest, FieldPositionAllowsForTheRotationItWasSolvedWith) {
  // 5 m from the tag, a 1 deg attitude error moves the solved position by
  // 9 cm. Told so, the filter puts a 5 cm offset down to its rotation; not
  // told, it moves by all of it.
  auto corrected_y = [](const Mat3& d_rotation) {
    Eskf eskf{Eskf::Options{}};
    Mat6 cov = Mat6::Identity() * 3e-4;  // 1 deg, 1.7 cm
    eskf.Initialize(Ns(1.0), Pose::Identity(), Vec3::Zero(), cov);
    eskf.MarkLocalized();
    PositionMeasurement m;
    m.timestamp_ns = Ns(1.0);
    m.p_world_body = Vec3(0, 0.05, 0);
    m.covariance = Mat3::Identity() * 1e-6;
    m.d_rotation = d_rotation;
    EXPECT_EQ(eskf.UpdateFieldPosition(m), UpdateResult::kApplied);
    return eskf.pose().translation().y();
  };
  Mat3 lever = Mat3::Zero();
  lever(1, 2) = 5.0;
  EXPECT_GT(corrected_y(Mat3::Zero()), 0.045);
  EXPECT_LT(corrected_y(lever), 0.01);
}

// Images stamped 15 ms late: the filter finds it from the motion alone (no
// tags), and says how well it knows it. When the images then come 60 ms later
// still, the motions stop fitting, and it learns the offset again.
TEST(EskfTest, LearnsTheCameraTimeOffset) {
  const ImuPreset preset = ImuPreset::Load(kPresets, "systemcore");
  constexpr double kDelay = 0.015;
  const Mat6 vo_cov = Diag6(kVoRotSigma, kVoTransSigma);
  for (const auto& [sigma, later] :
       {std::pair{0.0, 0.0}, std::pair{0.02, 0.0}, std::pair{0.02, 0.06}}) {
    const test::Path path;
    ImuSimulator imu(preset, 5);
    Rng rng(6);
    Eskf::Options o = Eskf::Options::FromPreset(preset);
    o.time_offset_sigma = sigma;
    Eskf eskf(o);
    eskf.Initialize(0, path.At(0.0), Velocity(path, 0.0),
                    Mat6::Identity() * 1e-6);
    const double dt = 1.0 / preset.model.rate_hz;
    int i = 0;
    auto propagate = [&](int64_t until) {
      for (; Ns(i * dt) <= until; ++i) {
        const double t = i * dt;
        const Pose T = path.At(t);
        eskf.Propagate(
            imu.Sample(Ns(t), path.AngularVelocityBody(t),
                       SpecificForce(T.linear(), path.AccelerationWorld(t)),
                       Yaw(T.linear())));
      }
    };
    Pose last = Pose::Identity();
    for (int k = 0; k < 60 * kFrameRate; ++k) {
      const double taken = 0.1 + k / kFrameRate;
      const double delay = kDelay + (k > 20 * kFrameRate ? later : 0.0);
      const int64_t stamp = Ns(taken + delay);
      propagate(eskf.ImageTime(stamp));
      eskf.PropagateToImage(stamp);
      const Pose truth = path.At(taken);
      if (k == 0) {
        eskf.ClonePose();
      } else {
        eskf.UpdateRelativePose(
            Perturb(last.inverse() * truth, kVoRotSigma, kVoTransSigma, rng),
            vo_cov);
      }
      last = truth;
    }
    if (later > 0.0) {
      // Most of the way back in 40 s of gentle motion
      EXPECT_NEAR(eskf.timeOffset(), -(kDelay + later), 0.4 * later);
    } else if (sigma > 0.0) {
      EXPECT_NEAR(eskf.timeOffset(), -kDelay, 0.002);
      EXPECT_LT(eskf.timeOffsetSigma(), 0.002);
      EXPECT_LT(std::abs(eskf.timeOffset() + kDelay),
                5.0 * eskf.timeOffsetSigma());
    } else {
      EXPECT_EQ(eskf.timeOffset(), 0.0);
    }
  }
}

// Standing on a shaking robot, the images say nothing about the time offset:
// the filter must not grow sure of one (it did, from vibration in the gyro,
// and then threw away the motions that would have corrected it)
TEST(EskfTest, StandingStillTeachesNoTimeOffset) {
  Eskf::Options o;
  o.gyro_noise_density = 1.7e-3;
  Eskf eskf(o);
  eskf.Initialize(0, Pose::Identity(), Vec3::Zero(), Mat6::Identity() * 1e-6);
  Rng rng(12);
  int64_t t = 0;
  for (int k = 0; k < 200; ++k) {
    for (int i = 0; i < 10; ++i) {
      t += 5'000'000;
      ImuSample s = StillSample(t, Mat3::Identity(), Vec3::Zero());
      s.gyro += 0.04 * rng.Normal3();
      eskf.Propagate(s);
    }
    eskf.PropagateToImage(t);
    if (k == 0) {
      eskf.ClonePose();
    } else {
      eskf.UpdateRelativePose(Pose::Identity(), Diag6(1e-3, 1e-3));
    }
  }
  EXPECT_LT(std::abs(eskf.timeOffset()), 0.002);
  EXPECT_GT(eskf.timeOffsetSigma(), 0.9 * o.time_offset_sigma);
}

// A robot told the wrong starting pose, tilt included: tags that agree with
// each other put it right
TEST(EskfTest, ConsistentTagsCorrectABadStart) {
  Eskf::Options o;
  o.consistent_relocalize = true;
  Eskf eskf(o);
  Pose wrong = Pose::Identity();
  wrong.linear() = ExpSO3(Vec3(0.35, 0.0, 1.5));  // 20 deg of tilt
  wrong.translation() = Vec3(4.0, -2.0, 0.0);
  eskf.Initialize(0, wrong, Vec3::Zero(), Mat6::Identity() * 1e-6);
  eskf.MarkLocalized();
  const Mat6 tag_cov = Diag6(0.01, 0.03);
  Rng rng(7);
  int64_t t = 0;
  for (int k = 0; k < 60; ++k) {
    for (int i = 0; i < 10; ++i) {
      t += 5'000'000;
      eskf.Propagate(StillSample(t, Mat3::Identity(), Vec3::Zero()));
    }
    eskf.UpdateRelativePose(Pose::Identity(), Diag6(1e-3, 2e-3));
    eskf.UpdateFieldPose(
        {t, Perturb(Pose::Identity(), 0.01, 0.03, rng), tag_cov});
  }
  EXPECT_LT(eskf.pose().translation().norm(), 0.05);
  EXPECT_LT(LogSO3(eskf.pose().linear()).norm(), 0.03);
  EXPECT_LT(eskf.velocity().norm(), 0.1);
}

// The first tag turns the start-up frame into the field's. The covariance has
// to stay one through that turn (it did not, and later updates then moved the
// biases by nonsense), whatever the angle.
TEST(EskfTest, CovarianceSurvivesMovingIntoTheFieldFrame) {
  for (const double yaw : {0.0, 0.7, 2.5, -1.6}) {
    const ImuPreset preset = ImuPreset::Load(kPresets, "systemcore");
    const test::Path path;
    ImuSimulator imu(preset, 8);
    Rng rng(9);
    Eskf::Options o = Eskf::Options::FromPreset(preset);
    o.accel_initial_bias = 0.2;  // unknown, so tied to tilt and velocity
    o.gyro_initial_bias = 0.1;
    Eskf eskf(o);
    eskf.Initialize(0, path.At(0.0), Velocity(path, 0.0), Diag6(0.02, 1e-4));
    Pose field = Pose::Identity();
    field.linear() = ExpSO3(Vec3(0, 0, yaw));
    const double dt = 1.0 / preset.model.rate_hz;
    Pose last = path.At(0.0);
    double next = 1.0 / kFrameRate;
    for (int i = 1; i * dt < 3.0; ++i) {
      const double t = i * dt;
      const Pose T = path.At(t);
      eskf.Propagate(
          imu.Sample(Ns(t), path.AngularVelocityBody(t),
                     SpecificForce(T.linear(), path.AccelerationWorld(t)),
                     Yaw(T.linear())));
      if (t < next) continue;
      next += 1.0 / kFrameRate;
      const UpdateResult r = eskf.UpdateRelativePose(
          Perturb(last.inverse() * T, kVoRotSigma, kVoTransSigma, rng),
          Diag6(kVoRotSigma, kVoTransSigma));
      EXPECT_EQ(r, UpdateResult::kApplied) << "yaw " << yaw << " at " << t;
      last = T;
      if (t > 1.0 && !eskf.localized()) {
        eskf.UpdateFieldPose({Ns(t), field * T, Diag6(0.03, 0.1)});
        EXPECT_TRUE(eskf.localized());
      }
      const Eigen::SelfAdjointEigenSolver<Eskf::Cov> eig(eskf.covariance());
      ASSERT_GT(eig.eigenvalues().minCoeff(), -1e-9) << "yaw " << yaw;
    }
    EXPECT_LT(eskf.gyroBias().norm(), 0.05);
    EXPECT_LT(eskf.accelBias().norm(), 0.5);
  }
}

// Misread tags that put the robot somewhere else each time never move it
TEST(EskfTest, ScatteredTagsDoNotMoveTheFilter) {
  for (const bool consistent : {false, true}) {
    Eskf::Options o;
    o.consistent_relocalize = consistent;
    Eskf eskf(o);
    eskf.Initialize(0, Pose::Identity(), Vec3::Zero(), Mat6::Identity() * 1e-6);
    eskf.MarkLocalized();
    bool moved = false;
    for (int k = 0; k < 20; ++k) {
      Pose wrong = Pose::Identity();
      wrong.translation() = Vec3(k % 2 ? 3.0 : -3.0, 1.0 + k, 0.0);
      moved |= eskf.UpdateFieldPose({0, wrong, Diag6(0.01, 0.03)}) !=
               UpdateResult::kRejected;
    }
    EXPECT_EQ(moved, !consistent);
  }
}

TEST(EskfTest, RefusesHeadingOnlyDevices) {
  EXPECT_THROW(Eskf::Options::FromPreset(ImuPreset::Load(kPresets, "pinpoint")),
               std::invalid_argument);
  EXPECT_THROW(Eskf::Options::FromPreset(ImuPreset::Load(kPresets, "adxrs450")),
               std::invalid_argument);
}

TEST(EskfTest, DegradesGracefullyWhenTagsAreOccluded) {
  // Exit criterion: tags every 0.5 s, hidden from 20 s to 40 s, then back
  auto visible = [](double t) { return t < 20.0 || t >= 40.0; };
  double worst_hidden = 0.0, worst_after = 0.0, at_occlusion = 0.0;
  Scenario run;
  run.tag_at = [&](double t) {
    return visible(t) && std::fmod(t + 1e-9, 0.5) < 1.0 / kFrameRate;
  };
  const test::Path path;
  run.on_frame = [&](double t, const PoseFilter&, const Eskf& eskf) {
    const double e = Compare(eskf.pose(), path.At(t)).position;
    if (t > 19.9 && t < 20.0) at_occlusion = e;
    if (!visible(t)) worst_hidden = std::fmax(worst_hidden, e);
    if (t > 42.0) worst_after = std::fmax(worst_after, e);
  };
  run.Go();
  std::printf(
      "Tag occlusion: %.3f m before, worst %.3f m over 20 s hidden, worst "
      "%.3f m after reacquiring\n",
      at_occlusion, worst_hidden, worst_after);
  EXPECT_LT(at_occlusion, 0.15);
  EXPECT_LT(worst_hidden, 1.0);  // drifts, but stays usable
  EXPECT_LT(worst_after, 0.15);  // and recovers
}

// The filter believes it is moving at 0.6 m/s, confidently, while VO says it is
// still. Each VO motion fails the gate; after relocalize_after_rejections of
// them the filter recovers its velocity from VO and accepts motions again.
// (It used to keep rejecting them for good, coasting on the IMU: EuRoC
// V1_02, V1_03, V2_03 drifted hundreds of metres.)
TEST(EskfTest, RecoversWhenVoKeepsFailingTheGate) {
  Eskf::Options o;
  Eskf eskf(o);
  eskf.Initialize(0, Pose::Identity(), Vec3(0.6, 0.0, 0.0),
                  Mat6::Identity() * 1e-6);
  const Mat6 vo_cov = Diag6(1e-3, 2e-3);
  std::vector<UpdateResult> results;
  int64_t t = 0;
  for (int frame = 1; frame <= 40; ++frame) {
    for (int i = 0; i < 10; ++i) {  // 200 Hz IMU, 20 Hz frames
      t += 5'000'000;
      eskf.Propagate(StillSample(t, Mat3::Identity(), Vec3::Zero()));
    }
    eskf.PropagateTo(t);
    results.push_back(eskf.UpdateRelativePose(Pose::Identity(), vo_cov));
  }
  for (int i = 0; i < o.relocalize_after_rejections - 1; ++i) {
    EXPECT_EQ(results[i], UpdateResult::kRejected) << "frame " << i + 1;
  }
  EXPECT_EQ(results[o.relocalize_after_rejections - 1],
            UpdateResult::kRelocalized);
  for (size_t i = o.relocalize_after_rejections; i < results.size(); ++i) {
    EXPECT_EQ(results[i], UpdateResult::kApplied) << "frame " << i + 1;
  }
  EXPECT_LT(eskf.velocity().norm(), 0.02);
  // The position kept what the bad velocity had already done (0.25 s at
  // 0.6 m/s) but stopped growing
  EXPECT_LT(eskf.pose().translation().norm(), 0.25);
}

// VO motions of a robot at rest that sees something else move by: `seen(i)`
// is what VO makes of frame i, `readings` (200 Hz) after the one before.
// Returns the filter afterwards, and counts the recoveries.
Eskf WatchPassingRobot(int frames, const std::function<Pose(int)>& seen,
                       int* recoveries, const Eskf::Options& o = {},
                       int readings = 10) {
  Eskf eskf(o);
  eskf.Initialize(0, Pose::Identity(), Vec3::Zero(), Mat6::Identity() * 1e-6);
  const Mat6 vo_cov = Diag6(1e-3, 2e-3);
  *recoveries = 0;
  int64_t t = 0;
  for (int frame = -20; frame < frames; ++frame) {
    for (int i = 0; i < readings; ++i) {
      t += 5'000'000;
      eskf.Propagate(StillSample(t, Mat3::Identity(), Vec3::Zero()));
    }
    eskf.PropagateTo(t);
    const Pose motion = frame < 0 ? Pose::Identity() : seen(frame);
    if (eskf.UpdateRelativePose(motion, vo_cov) == UpdateResult::kRelocalized) {
      ++*recoveries;
    }
  }
  return eskf;
}

// Another robot fills the view: first turning, then driving straight on at
// 2 m/s. Neither may become this robot's speed.
TEST(EskfTest, DoesNotFollowAnotherRobot) {
  const auto turning = [](int i) {
    Pose m = Pose::Identity();
    m.linear() = ExpSO3(Vec3(0.0, 0.0, 0.03));
    m.translation() = Vec3(0.1, 0.0, 0.0) * std::cos(0.2 * i);
    return m;
  };
  const auto braking = [](int i) {
    Pose m = Pose::Identity();
    m.translation() = Vec3(0.0, 0.15 - 0.02 * i, 0.0);  // 8 m/s^2
    return m;
  };
  const auto straight = [](int) {
    Pose m = Pose::Identity();
    m.translation() = Vec3(0.1, 0.0, 0.0);
    return m;
  };
  int recoveries = 0;
  for (const auto& seen :
       std::vector<std::function<Pose(int)>>{turning, braking, straight}) {
    const Eskf eskf = WatchPassingRobot(12, seen, &recoveries);
    EXPECT_EQ(recoveries, 0);
    // Braking, it is nearly still for a frame, which passes the gate
    EXPECT_LT(eskf.velocity().norm(), 0.1);
    EXPECT_LT(eskf.pose().translation().norm(), 0.05);
  }
  // What it did before
  Eskf::Options old;
  old.recovery_check = false;
  WatchPassingRobot(12, straight, &recoveries, old);
  EXPECT_GE(recoveries, 1);
  // Not forever: in the end the cameras are right
  const Eskf eskf = WatchPassingRobot(30, straight, &recoveries);
  EXPECT_EQ(recoveries, 1);
  EXPECT_NEAR(eskf.velocity().x(), 2.0, 0.1);
}

// How long the cameras must disagree before the filter believes them is a time,
// whatever their frame rate. (It was a number of frames, chosen at 20 a second:
// at 60, a third of a second of wrong motion became the robot's speed.)
TEST(EskfTest, RecoveryTakesAsLongAtAnyFrameRate) {
  const Vec3 wrong(2.0, 0.0, 0.0);
  const auto straight = [&](double dt) {
    return [&wrong, dt](int) {
      Pose m = Pose::Identity();
      m.translation() = wrong * dt;
      return m;
    };
  };
  // Wrong in the rotation too: nothing about it looks like a lost speed
  const auto turning = [&](double dt) {
    return [&wrong, dt](int i) {
      Pose m = Pose::Identity();
      m.linear() = ExpSO3(Vec3(0.0, 0.0, 0.03));
      m.translation() = wrong * dt * std::cos(0.2 * i);
      return m;
    };
  };
  for (const int readings : {10, 4, 2}) {  // 20, 50 and 100 frames a second
    const double dt = readings * 0.005;
    const auto frames = [&](double s) {
      return static_cast<int>(std::lround(s / dt));
    };
    int recoveries = 0;
    const Eskf eskf =
        WatchPassingRobot(frames(0.9), straight(dt), &recoveries, {}, readings);
    EXPECT_EQ(recoveries, 0) << dt;
    EXPECT_LT(eskf.velocity().norm(), 0.1) << dt;
    WatchPassingRobot(frames(1.1), straight(dt), &recoveries, {}, readings);
    EXPECT_EQ(recoveries, 1) << dt;
    WatchPassingRobot(frames(2.3), turning(dt), &recoveries, {}, readings);
    EXPECT_EQ(recoveries, 0) << dt;
    WatchPassingRobot(frames(2.6), turning(dt), &recoveries, {}, readings);
    EXPECT_GE(recoveries, 1) << dt;
  }
}

// The readings stop while the robot turns, and so does the robot. VO sees it
// stand still; the last reading says that it goes on turning.
TEST(EskfTest, BelievesTheCamerasWhenReadingsStop) {
  auto yaw_after_gap = [](const Eskf::Options& o) {
    Eskf eskf(o);
    eskf.Initialize(0, Pose::Identity(), Vec3::Zero(), Mat6::Identity() * 1e-6);
    const Mat6 vo_cov = Diag6(1e-3, 2e-3);
    const Vec3 turn(0.0, 0.0, 3.0);
    int64_t t = 0;
    for (int frame = 0; frame < 10; ++frame) {
      for (int i = 0; i < 10; ++i) {
        t += 5'000'000;
        ImuSample s = StillSample(t, Mat3::Identity(), Vec3::Zero());
        s.gyro = turn;
        eskf.Propagate(s);
      }
      Pose motion = Pose::Identity();
      motion.linear() = ExpSO3(turn * 0.05);
      eskf.UpdateRelativePose(motion, vo_cov);
    }
    const Mat3 before = eskf.pose().linear();
    for (int frame = 0; frame < 8; ++frame) {
      t += 50'000'000;
      eskf.PropagateTo(t);
      eskf.UpdateRelativePose(Pose::Identity(), vo_cov);
    }
    return LogSO3(before.transpose() * eskf.pose().linear()).norm();
  };
  Eskf::Options o;
  EXPECT_LT(yaw_after_gap(o), 0.2);
  o.stale_gyro = o.stale_accel = 0.0;
  EXPECT_GT(yaw_after_gap(o), 0.5);
}

// A blow between two readings, and an image in between: wherever the image
// falls, and whether or not the next reading is there yet, the speed and the
// angle afterwards are those without the image
TEST(EskfTest, ImagesDoNotChangeWhatTheImuAddsUpTo) {
  constexpr int64_t kSpacing = 10'000'000;
  enum class Next { kNoImage, kThere, kMissing, kLate };
  auto after_blow = [](Next next, int64_t image_after) {
    Eskf eskf{Eskf::Options{}};
    eskf.Initialize(0, Pose::Identity(), Vec3::Zero(), Mat6::Identity() * 1e-6);
    std::vector<ImuSample> readings;
    for (int i = 0; i <= 5; ++i) {
      ImuSample s = StillSample(i * kSpacing, Mat3::Identity(), Vec3::Zero());
      if (i == 3) {
        s.accel.x() += 100.0;
        s.gyro.z() += 2.0;
      }
      readings.push_back(s);
    }
    for (size_t i = 0; i < readings.size(); ++i) {
      // The blow's reading comes after an image that was taken after it
      if (next == Next::kLate && i == 3) {
        eskf.PropagateToImage(readings[i].timestamp_ns + image_after, nullptr);
      }
      eskf.Propagate(readings[i]);
      // An image before the blow's reading and one after it
      if ((next == Next::kThere || next == Next::kMissing) &&
          (i == 2 || i == 3)) {
        eskf.PropagateToImage(
            readings[i].timestamp_ns + image_after,
            next == Next::kThere ? &readings[i + 1] : nullptr);
      }
    }
    return eskf;
  };
  const Eskf plain = after_blow(Next::kNoImage, 0);
  EXPECT_NEAR(plain.velocity().x(), 1.0, 0.01);
  for (const Next next : {Next::kThere, Next::kMissing, Next::kLate}) {
    // Made up for late, the blow points where the robot has turned to since
    const double limit = next == Next::kLate ? 0.025 : 0.01;
    for (const int64_t image_after : {300'000, 5'000'000, 9'700'000}) {
      const Eskf eskf = after_blow(next, image_after);
      EXPECT_LT((eskf.velocity() - plain.velocity()).norm(), limit)
          << image_after;
      EXPECT_LT(LogSO3(plain.pose().linear().transpose() * eskf.pose().linear())
                    .norm(),
                1e-4)
          << image_after;
    }
  }
}

// The recovery resets only velocity and position. A run of VO motions with
// a 10 deg turn per frame (a VO glitch; the gyro reads still) must leave the
// gyro's attitude and the gyro bias alone. (Reopening the biases on recovery
// let PennCOSYVIO "as" pick up a 1.5 deg/s bias error and keep a 12 deg
// heading error.)
TEST(EskfTest, RecoveryKeepsAttitudeAndBiases) {
  Eskf::Options o;
  Eskf eskf(o);
  eskf.Initialize(0, Pose::Identity(), Vec3(2.0, 0.0, 0.0),
                  Mat6::Identity() * 1e-6);
  const Mat6 vo_cov = Diag6(1e-3, 2e-3);
  Pose glitch = Pose::Identity();
  glitch.linear() = ExpSO3(Vec3(0.0, 0.0, 0.1745));
  int recoveries = 0;
  int64_t t = 0;
  for (int frame = 1; frame <= 60; ++frame) {
    for (int i = 0; i < 10; ++i) {
      t += 5'000'000;
      eskf.Propagate(StillSample(t, Mat3::Identity(), Vec3::Zero()));
    }
    eskf.PropagateTo(t);
    if (eskf.UpdateRelativePose(glitch, vo_cov) == UpdateResult::kRelocalized) {
      ++recoveries;
    }
  }
  EXPECT_GE(recoveries, 1);
  EXPECT_LT(LogSO3(eskf.pose().linear()).norm(), 0.005);
  EXPECT_LT(eskf.gyroBias().norm(), 1e-3);
  EXPECT_LT(eskf.velocity().norm(), 0.05);  // velocity did come from VO
}

// At rest, stationary updates hold the velocity at zero and learn the gyro
// bias; without them the same IMU drifts.
TEST(EskfTest, StationaryUpdatesLearnTheGyroBias) {
  const Vec3 bias(0.02, -0.01, 0.05);
  const Mat3 R = ExpSO3(Vec3(0.1, -0.2, 0.3));  // tilted
  Rng rng(5);
  auto run = [&](bool stationary_updates) {
    Eskf::Options o;
    o.gyro_initial_bias = 0.1;
    Eskf eskf(o);
    Pose start = Pose::Identity();
    start.linear() = R;
    eskf.Initialize(0, start, Vec3::Zero(), Mat6::Identity() * 1e-6);
    StationaryDetector still;
    int64_t t = 0;
    for (int frame = 1; frame <= 200; ++frame) {  // 10 s
      for (int i = 0; i < 10; ++i) {
        t += 5'000'000;
        ImuSample s = StillSample(t, R, bias);
        s.gyro += 1e-3 * rng.Normal3();
        s.accel += 1e-2 * rng.Normal3();
        still.Add(s);
        eskf.Propagate(s);
      }
      if (stationary_updates && still.IsStationary()) {
        eskf.UpdateStationary(still.meanGyro());
      }
    }
    return std::make_pair(eskf.gyroBias(), eskf.pose().translation().norm());
  };
  const auto [learned, drift] = run(true);
  const auto [unlearned, free_drift] = run(false);
  std::printf("gyro bias error %.5f rad/s, drift %.4f m (without: %.3f m)\n",
              (learned - bias).norm(), drift, free_drift);
  EXPECT_LT((learned - bias).norm(), 1e-3);
  EXPECT_LT(drift, 0.01);
  EXPECT_GT(free_drift, 1.0);
}

// The gyro's bias alone: learned at rest, and never held surer than told, so
// that it can still change later. Off by default.
TEST(EskfTest, RestShowsTheGyroBias) {
  const Vec3 bias(0.02, -0.01, 0.05);
  for (const double sigma : {0.0, 5e-4}) {
    Eskf::Options o;
    o.gyro_initial_bias = 0.1;
    o.rest_gyro_sigma = sigma;
    Eskf eskf(o);
    eskf.Initialize(0, Pose::Identity(), Vec3::Zero(), Mat6::Identity() * 1e-6);
    for (int i = 0; i < 100; ++i) eskf.UpdateGyroBias(bias);
    if (sigma == 0.0) {
      EXPECT_EQ(eskf.gyroBias().norm(), 0.0);
      continue;
    }
    EXPECT_LT((eskf.gyroBias() - bias).norm(), 1e-4);
    const double s =
        std::sqrt(eskf.covariance().block<3, 3>(9, 9).diagonal().maxCoeff());
    EXPECT_LT(s, sigma);
    EXPECT_GT(s, sigma / 2.0);
  }
}

// The detector: quiet readings are still; a vibrating or turning body, or
// less than a window of data, is not.
TEST(StationaryDetectorTest, TellsStillFromMoving) {
  Rng rng(9);
  auto feed = [&](double accel_noise, double turn_rate, int samples) {
    StationaryDetector d;
    for (int i = 1; i <= samples; ++i) {
      ImuSample s =
          StillSample(i * 5'000'000LL, Mat3::Identity(), Vec3::Zero());
      s.gyro +=
          1e-3 * rng.Normal3() + Vec3(0.0, 0.0, turn_rate * std::sin(0.05 * i));
      s.accel += accel_noise * rng.Normal3();
      d.Add(s);
    }
    return d.IsStationary();
  };
  EXPECT_TRUE(feed(0.01, 0.0, 200));
  EXPECT_FALSE(feed(0.3, 0.0, 200));   // rotors spinning on the floor
  EXPECT_FALSE(feed(0.01, 0.5, 200));  // turning
  EXPECT_FALSE(feed(0.01, 0.0, 40));   // 0.2 s: not a full window yet
}

TEST(PoseFilterTest, FusedYawBoundsTheHeadingError) {
  // The heading-only path: a Pinpoint or Pigeon 1 gives only fused yaw
  const test::Path path;
  for (const char* preset : {"pinpoint", "pigeon2"}) {
    const ImuPreset p = ImuPreset::Load(kPresets, preset);
    double with_yaw = 0.0, without = 0.0;
    constexpr int seeds = 6;
    for (int seed = 1; seed <= seeds; ++seed) {
      ImuSimulator imu(p, seed);
      Rng rng(seed);
      PoseFilter::Options options;
      options.yaw_drift = p.model.yaw_drift;
      options.yaw_noise = std::fmax(p.model.yaw_noise, 1e-4);
      PoseFilter fused(options), vo_only;
      fused.Reset(path.At(0.0), Mat6::Identity() * 1e-8);
      vo_only.Reset(path.At(0.0), Mat6::Identity() * 1e-8);
      const Mat6 vo_cov = Diag6(kVoRotSigma, kVoTransSigma);
      Pose last = path.At(0.0);
      fused.UpdateYaw(
          0, imu.Sample(0, Vec3::Zero(), Vec3::Zero(), Yaw(last.linear())).yaw);
      for (int k = 1; k <= 60 * 30; ++k) {
        const double t = k / kFrameRate;
        const Pose truth = path.At(t);
        const Pose motion =
            Perturb(last.inverse() * truth, kVoRotSigma, kVoTransSigma, rng);
        last = truth;
        fused.Predict(Ns(t), motion, vo_cov);
        vo_only.Predict(Ns(t), motion, vo_cov);
        const ImuSample s =
            imu.Sample(Ns(t), Vec3::Zero(), Vec3::Zero(), Yaw(truth.linear()));
        fused.UpdateYaw(s.timestamp_ns, s.yaw);
      }
      with_yaw += Compare(fused.pose(), last).yaw / seeds;
      without += Compare(vo_only.pose(), last).yaw / seeds;
    }
    std::printf(
        "%-9s heading after 60 s: VO only %.2f deg, with fused yaw %.2f deg\n",
        preset, without * 180 / 3.14159265, with_yaw * 180 / 3.14159265);
    EXPECT_LT(with_yaw, 0.5 * without) << preset;
  }
}

TEST(PoseFilterTest, FirstFieldPoseAnchorsAndOutliersAreGated) {
  PoseFilter filter;
  Pose field = Pose::Identity();
  field.translation() = Vec3(5.0, 1.0, 0.0);
  const Mat6 cov = Diag6(0.01, 0.05);
  EXPECT_EQ(filter.UpdateFieldPose({0, field, cov}),
            UpdateResult::kRelocalized);
  EXPECT_TRUE(filter.localized());
  EXPECT_LT((filter.pose().translation() - field.translation()).norm(), 1e-9);
  Pose wrong = field;
  wrong.translation().x() += 3.0;
  EXPECT_EQ(filter.UpdateFieldPose({0, wrong, cov}), UpdateResult::kRejected);
  EXPECT_EQ(filter.UpdateFieldPose({0, field, cov}), UpdateResult::kApplied);
}

}  // namespace
}  // namespace vio
