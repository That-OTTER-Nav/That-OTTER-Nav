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

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include "vio/Frames.h"
#include "vio/fusion/Fusion.h"

// Error-state Kalman filter after J. Sola, "Quaternion kinematics for the
// error-state Kalman filter" (2017), with local attitude errors, plus a
// cloned pose for relative (VO) updates as in S. Roumeliotis and J. Burdick,
// "Stochastic cloning" (ICRA 2002).
namespace vio {

namespace {
constexpr int P = 0, V = 3, TH = 6, BG = 9, BA = 12, PC = 15, THC = 18, TD = 21;
const Vec3 kGravityWorld(0.0, 0.0, -kGravity);
// A gap in the IMU stream longer than this is not integrated across
constexpr double kMaxImuGap = 0.5;  // s
// Readings further apart than this come with noise that lets the cameras
// correct what was held meanwhile: making up for it would correct it twice
constexpr double kMaxMakeUp = 0.025;    // s
constexpr double kMaxTimeOffset = 0.1;  // s
// The time offset shows only in motion. Below both of these the robot counts as
// not moving, and images say nothing about it: what the gyro still reads is
// vibration, and taking that for motion makes the filter sure of a wrong
// offset.
constexpr double kOffsetMinRate = 0.1;   // rad/s
constexpr double kOffsetMinSpeed = 0.1;  // m/s
// The turn rate the offset is multiplied by is averaged over about this long,
// for the same reason
constexpr double kRateFilter = 0.02;  // s
// However old a reading is, a robot turns and accelerates no more than this
// away from it, 1 sigma
constexpr double kStaleMaxRate = 6.0;    // rad/s
constexpr double kStaleMaxAccel = 10.0;  // m/s^2
}  // namespace

Eskf::Options Eskf::Options::FromPreset(const ImuPreset& preset) {
  if (!preset.outputs.raw_gyro || !preset.outputs.raw_accel ||
      preset.outputs.gyro_z_only) {
    throw std::invalid_argument(
        "IMU preset " + preset.name +
        " has no 3-axis gyro and accelerometer: use the heading-only path");
  }
  Options o;
  const ImuModel& m = preset.model;
  // Quantization adds white noise of lsb / sqrt(12) per sample
  auto with_lsb = [&m](double density, double lsb) {
    const double q = lsb / std::sqrt(12.0) / std::sqrt(m.rate_hz);
    return std::sqrt(density * density + q * q);
  };
  o.gyro_noise_density =
      std::fmax(with_lsb(m.gyro_noise_density, m.gyro_lsb), 1e-6);
  o.accel_noise_density =
      std::fmax(with_lsb(m.accel_noise_density, m.accel_lsb), 1e-5);
  o.gyro_bias_random_walk = std::fmax(m.gyro_bias_random_walk, 1e-7);
  o.accel_bias_random_walk = std::fmax(m.accel_bias_random_walk, 1e-6);
  o.gyro_initial_bias = std::fmax(m.gyro_initial_bias, 1e-5);
  o.accel_initial_bias = std::fmax(m.accel_initial_bias, 1e-3);
  o.gyro_scale_error = m.gyro_scale_error;
  o.gyro_misalignment = m.gyro_misalignment;
  return o;
}

Eskf::Eskf(const Options& options) : options_(options) {}

void Eskf::InitializeFromGravity(int64_t timestamp_ns, const Vec3& mean_accel,
                                 double accel_std) {
  // Rotate the measured "up" onto world +z, then remove the yaw
  Mat3 R =
      Eigen::Quaterniond::FromTwoVectors(mean_accel.normalized(), Vec3::UnitZ())
          .toRotationMatrix();
  R = Eigen::AngleAxisd(-Yaw(R), Vec3::UnitZ()).toRotationMatrix() * R;
  // What the readings show beyond gravity could as well tilt the mean
  const double excess = std::hypot(accel_std, mean_accel.norm() - kGravity);
  const bool still = excess < 0.3;
  const double tilt = still ? 0.01 : std::fmin(0.01 + excess / kGravity, 0.5);
  // About the axes across "up", wherever that is in the body: the body may
  // stand on a slope, or the IMU sit askew. The yaw is zero by definition.
  const Vec3 up = mean_accel.normalized();
  Mat6 cov = Mat6::Identity() * 1e-8;
  cov.topLeftCorner<3, 3>() +=
      tilt * tilt * (Mat3::Identity() - up * up.transpose());
  Pose T = Pose::Identity();
  T.linear() = R;
  Initialize(timestamp_ns, T, Vec3::Zero(), cov);
  // An accelerometer cannot tell standing from moving steadily: the speed
  // stays open (2 m/s) until the first VO motion measures it
  P_.block<3, 3>(V, V) = Mat3::Identity() * 4.0;
  ClonePose();
}

void Eskf::Initialize(int64_t timestamp_ns, const Pose& T_world_body,
                      const Vec3& velocity, const Mat6& pose_covariance) {
  timestamp_ns_ = speed_known_ns_ = timestamp_ns;
  held_from_ns_.reset();
  R_ = ClosestRotation(T_world_body.linear());
  p_ = T_world_body.translation();
  v_ = velocity;
  bg_.setZero();
  ba_.setZero();
  P_.setZero();
  P_.block<3, 3>(TH, TH) = pose_covariance.topLeftCorner<3, 3>();
  P_.block<3, 3>(P, P) =
      R_ * pose_covariance.bottomRightCorner<3, 3>() * R_.transpose();
  P_.block<3, 3>(V, V) = Mat3::Identity() * 0.01;
  P_.block<3, 3>(BG, BG) = Mat3::Identity() * options_.gyro_initial_bias *
                           options_.gyro_initial_bias;
  P_.block<3, 3>(BA, BA) = Mat3::Identity() * options_.accel_initial_bias *
                           options_.accel_initial_bias;
  td_ = options_.time_offset_initial;
  P_(TD, TD) = options_.time_offset_sigma * options_.time_offset_sigma;
  has_image_ = false;
  has_field_ = false;
  initialized_ = true;
  localized_ = false;
  rejections_ = 0;
  ClonePose();
}

void Eskf::ResetPose(int64_t timestamp_ns, const Pose& T_world_body,
                     const Vec3& velocity, const Mat6& pose_covariance) {
  if (!initialized_) {
    Initialize(timestamp_ns, T_world_body, velocity, pose_covariance);
    return;
  }
  const Vec3 bg = bg_, ba = ba_;
  const double td = td_, P_td = P_(TD, TD);
  const Mat3 P_bg = P_.block<3, 3>(BG, BG), P_ba = P_.block<3, 3>(BA, BA);
  Initialize(timestamp_ns, T_world_body, velocity, pose_covariance);
  bg_ = bg;
  ba_ = ba;
  td_ = td;
  P_(TD, TD) = P_td;
  P_.block<3, 3>(BG, BG) = P_bg;
  P_.block<3, 3>(BA, BA) = P_ba;
}

void Eskf::Place(const Pose& T_world_body, const Mat6& pose_covariance) {
  const Mat3 turn = ClosestRotation(T_world_body.linear()) * R_.transpose();
  const Mat3 P_v = turn * P_.block<3, 3>(V, V) * turn.transpose();
  ResetPose(timestamp_ns_, T_world_body, turn * v_, pose_covariance);
  P_.block<3, 3>(V, V) = P_v;
  ClonePose();
  MarkLocalized();
}

void Eskf::WidenTilt(double sigma) {
  const Vec3 up = R_.transpose() * Vec3::UnitZ();
  P_.block<3, 3>(TH, TH) +=
      sigma * sigma * (Mat3::Identity() - up * up.transpose());
  ClonePose();
}

void Eskf::SetUp(const Vec3& up, double sigma) {
  const Mat3 turn =
      Eigen::Quaterniond::FromTwoVectors(R_ * up.normalized(), Vec3::UnitZ())
          .toRotationMatrix();
  const Mat3 P_v = turn * P_.block<3, 3>(V, V) * turn.transpose();
  Mat6 cov = poseCovariance();
  // The yaw stays as uncertain as it was, about what was up until now
  const Vec3 u = up.normalized(), was = R_.transpose() * Vec3::UnitZ();
  cov.topLeftCorner<3, 3>() =
      sigma * sigma * (Mat3::Identity() - u * u.transpose()) +
      was.dot(cov.topLeftCorner<3, 3>() * was) * u * u.transpose();
  cov.topRightCorner<3, 3>().setZero();
  cov.bottomLeftCorner<3, 3>().setZero();
  Pose T = Pose::Identity();
  T.linear() = turn * R_;
  T.translation() = p_;
  const bool localized = localized_;
  ResetPose(timestamp_ns_, T, turn * v_, cov);
  localized_ = localized;
  P_.block<3, 3>(V, V) = P_v;
  ClonePose();
}

double Eskf::tiltSigma() const {
  const Vec3 up = R_.transpose() * Vec3::UnitZ();
  const Mat3 level = Mat3::Identity() - up * up.transpose();
  const Mat3 cov = level * P_.block<3, 3>(TH, TH) * level;
  return std::sqrt(
      Eigen::SelfAdjointEigenSolver<Mat3>(cov).eigenvalues().maxCoeff());
}

ImuSample Eskf::Between(const ImuSample& a, const ImuSample& b,
                        int64_t timestamp_ns) {
  const double span = static_cast<double>(b.timestamp_ns - a.timestamp_ns);
  const double u =
      span > 0.0 ? std::clamp((timestamp_ns - a.timestamp_ns) / span, 0.0, 1.0)
                 : 1.0;
  ImuSample out = b;
  out.timestamp_ns = timestamp_ns;
  out.gyro = a.gyro + u * (b.gyro - a.gyro);
  out.accel = a.accel + u * (b.accel - a.accel);
  return out;
}

void Eskf::Propagate(const ImuSample& s) {
  if (!initialized_ || !s.has_gyro || !s.has_accel) return;
  // The readings are samples, not averages: over the interval between two of
  // them, take the straight line from one to the other. Holding the later one
  // would put the IMU half an interval ahead of the camera.
  const bool between =
      has_sample_ && s.timestamp_ns > last_sample_.timestamp_ns &&
      (s.timestamp_ns - last_sample_.timestamp_ns) * 1e-9 <= kMaxImuGap;
  // A line between two readings is off by the most halfway between them, and
  // by far less than one reading held that long
  const double spacing =
      has_sample_
          ? static_cast<double>(s.timestamp_ns - last_sample_.timestamp_ns) *
                1e-9
          : 0.0;
  const double age = (between ? 0.25 : 1.0) * (spacing - options_.stale_after);
  const ImuSample last = last_sample_;
  const std::optional<int64_t> held_from = std::exchange(held_from_ns_, {});
  last_sample_ = s;
  has_sample_ = true;
  if (between && held_from) MakeUp(last, *held_from);
  if (s.timestamp_ns <= timestamp_ns_) return;  // out of order or repeated
  if (!between) {
    Step(s.timestamp_ns, s.gyro, s.accel, age);
    return;
  }
  const ImuSample from = Between(last, s, timestamp_ns_);
  Step(s.timestamp_ns, 0.5 * (from.gyro + s.gyro), 0.5 * (from.accel + s.accel),
       age);
}

void Eskf::MakeUp(const ImuSample& last, int64_t held_from_ns) {
  // An image came before this reading, and the last one was held up to it. How
  // far the readings had moved on by then is, in a collision, up to 0.5 m/s.
  const ImuSample& s = last_sample_;
  auto since_last = [&](int64_t t) {
    return static_cast<double>(t - last.timestamp_ns) * 1e-9;
  };
  const double spacing = since_last(s.timestamp_ns);
  const double from = std::fmax(since_last(held_from_ns), 0.0);
  const double to = since_last(timestamp_ns_);
  // This reading was taken before the image, and only came late: from it on,
  // it is the one held
  if (to > spacing) held_from_ns_ = std::max(held_from_ns, s.timestamp_ns);
  if (spacing > kMaxMakeUp || to > kMaxMakeUp) return;
  const double u = std::fmin(to, spacing);
  // Of the whole difference between the two readings, for this long (s)
  double missed = std::fmax(to - std::fmax(from, spacing), 0.0);
  if (u > from) missed += 0.5 * (u * u - from * from) / spacing;
  v_ += R_ * (s.accel - last.accel) * missed;
  R_ = ClosestRotation(R_ * ExpSO3((s.gyro - last.gyro) * missed));
}

void Eskf::Step(int64_t until_ns, const Vec3& gyro, const Vec3& accel,
                double age) {
  const double dt = static_cast<double>(until_ns - timestamp_ns_) * 1e-9;
  timestamp_ns_ = until_ns;
  if (dt > kMaxImuGap) {  // a dropout: do not integrate across it
    rate_ = gyro;
    return;
  }
  rate_ += (gyro - rate_) * (1.0 - std::exp(-dt / kRateFilter));

  const Vec3 w = gyro - bg_;
  const Vec3 a = accel - ba_;
  const Mat3 R0 = R_;
  const Vec3 acc_world = R0 * a + kGravityWorld;
  p_ += v_ * dt + 0.5 * acc_world * dt * dt;
  v_ += acc_world * dt;
  const Mat3 dR = ExpSO3(w * dt);
  R_ = ClosestRotation(R0 * dR);

  Cov F = Cov::Identity();
  F.block<3, 3>(P, V) = Mat3::Identity() * dt;
  F.block<3, 3>(V, TH) = -R0 * Hat(a) * dt;
  F.block<3, 3>(V, BA) = -R0 * dt;
  F.block<3, 3>(TH, TH) = dR.transpose();
  F.block<3, 3>(TH, BG) = -Mat3::Identity() * dt;

  const double k = options_.noise_inflation * options_.noise_inflation;
  Cov Q = Cov::Zero();
  Q.block<3, 3>(V, V) = Mat3::Identity() * k * options_.accel_inflation *
                        options_.accel_inflation *
                        options_.accel_noise_density *
                        options_.accel_noise_density * dt;
  const double s2 = options_.gyro_scale_error * options_.gyro_scale_error;
  const double m2 = options_.gyro_misalignment * options_.gyro_misalignment;
  const Mat3 rate_error =
      s2 * w.cwiseProduct(w).asDiagonal().toDenseMatrix() +
      m2 * (w.squaredNorm() * Mat3::Identity() - w * w.transpose());
  Q.block<3, 3>(TH, TH) = (Mat3::Identity() * k * options_.gyro_noise_density *
                               options_.gyro_noise_density +
                           rate_error * options_.gyro_scale_correlation_s) *
                          dt;
  Q.block<3, 3>(BG, BG) = Mat3::Identity() * options_.gyro_bias_random_walk *
                          options_.gyro_bias_random_walk * dt;
  Q.block<3, 3>(BA, BA) = Mat3::Identity() * options_.accel_bias_random_walk *
                          options_.accel_bias_random_walk * dt;
  if (options_.time_offset_sigma > 0.0) {
    Q(TD, TD) = options_.time_offset_walk * options_.time_offset_walk * dt;
  }
  AddStaleNoise(age, dt, &Q);
  P_ = F * P_ * F.transpose() + Q;
  P_ = 0.5 * (P_ + P_.transpose()).eval();
}

void Eskf::AddStaleNoise(double age, double dt, Cov* Q) const {
  if (age <= 0.0) return;
  // Off by the same all through the step, so its angle and speed grow with dt,
  // not with its root, and the position with them
  const double rate = std::fmin(options_.stale_gyro * age, kStaleMaxRate);
  const double accel = std::fmin(options_.stale_accel * age, kStaleMaxAccel);
  const double angle = rate * dt, speed = accel * dt, way = 0.5 * speed * dt;
  Q->block<3, 3>(TH, TH).diagonal().array() += angle * angle;
  Q->block<3, 3>(V, V).diagonal().array() += speed * speed;
  Q->block<3, 3>(P, P).diagonal().array() += way * way;
  Q->block<3, 3>(P, V).diagonal().array() += way * speed;
  Q->block<3, 3>(V, P).diagonal().array() += way * speed;
}

int64_t Eskf::ImageTime(int64_t stamp_ns) const {
  return stamp_ns + static_cast<int64_t>(std::llround(td_ * 1e9));
}

bool Eskf::OffsetShows() const {
  return has_image_ && options_.time_offset_sigma > 0.0 &&
         ((rate_ - bg_).norm() > kOffsetMinRate || v_.norm() > kOffsetMinSpeed);
}

double Eskf::timeOffsetSigma() const { return std::sqrt(P_(TD, TD)); }

void Eskf::PropagateToImage(int64_t stamp_ns, const ImuSample* next) {
  image_stamp_ns_ = stamp_ns;
  has_image_ = true;
  PropagateTo(ImageTime(stamp_ns), next);
}

void Eskf::ImagePose(Vec3* p, Mat3* R) const {
  *p = p_;
  *R = R_;
  if (!has_image_ || options_.time_offset_sigma <= 0.0) return;
  // An update that moved the time offset moved the image's time with it
  const double lag =
      static_cast<double>(ImageTime(image_stamp_ns_) - timestamp_ns_) * 1e-9;
  *p += v_ * lag;
  *R = ClosestRotation(R_ * ExpSO3((rate_ - bg_) * lag));
}

void Eskf::PropagateTo(int64_t timestamp_ns, const ImuSample* next) {
  if (!initialized_ || !has_sample_ || timestamp_ns <= timestamp_ns_) return;
  const ImuSample& last = last_sample_;
  if (next && next->has_gyro && next->has_accel &&
      next->timestamp_ns >= timestamp_ns &&
      next->timestamp_ns > last.timestamp_ns && !held_from_ns_) {
    const double spacing =
        static_cast<double>(next->timestamp_ns - last.timestamp_ns) * 1e-9;
    if (spacing <= kMaxImuGap) {
      const ImuSample from = Between(last, *next, timestamp_ns_);
      const ImuSample to = Between(last, *next, timestamp_ns);
      Step(timestamp_ns, 0.5 * (from.gyro + to.gyro),
           0.5 * (from.accel + to.accel),
           0.25 * (spacing - options_.stale_after));
      return;
    }
  }
  // The next reading isn't here yet: hold the last one
  if (!held_from_ns_) held_from_ns_ = timestamp_ns_;
  const double to =
      static_cast<double>(timestamp_ns - last.timestamp_ns) * 1e-9;
  Step(timestamp_ns, last.gyro, last.accel, to - options_.stale_after);
}

void Eskf::Follow(const Pose& T_world_body) {
  R_ = ClosestRotation(T_world_body.linear());
  p_ = T_world_body.translation();
  ClonePose();
}

void Eskf::ClonePose() {
  ImagePose(&p_clone_, &R_clone_);
  clone_timestamp_ns_ = timestamp_ns_;
  // P' = J P J^T: the clone's error is a copy of the pose's error
  Cov J = Cov::Zero();
  J.topLeftCorner<15, 15>().setIdentity();
  J.block<3, 3>(PC, P).setIdentity();
  J.block<3, 3>(THC, TH).setIdentity();
  // ... taken at a time that is itself uncertain (Li and Mourikis, "Online
  // temporal calibration for camera-IMU systems", IJRR 2014)
  J(TD, TD) = 1.0;
  if (OffsetShows()) {
    J.block<3, 1>(PC, TD) = v_;
    J.block<3, 1>(THC, TD) = rate_ - bg_;
  }
  P_ = J * P_ * J.transpose();
}

template <int M>
UpdateResult Eskf::Update(const Eigen::Matrix<double, M, 1>& r,
                          const Eigen::Matrix<double, M, kN>& H,
                          const Eigen::Matrix<double, M, M>& R, double gate,
                          double soft_gate) {
  using MatM = Eigen::Matrix<double, M, M>;
  const MatM HPH = H * P_ * H.transpose();
  MatM Rm = R;
  auto ldlt = MatM(HPH + Rm).ldlt();
  double d2 = r.dot(ldlt.solve(r));
  last_nis_ = d2;
  if (!std::isfinite(d2) || d2 < 0.0 || d2 > gate * soft_gate) {
    return UpdateResult::kRejected;
  }
  // Past the gate but not far: raise the covariance until it passes
  for (int i = 0; i < 20 && d2 > gate; ++i) {
    Rm *= std::fmax(d2 / gate, 1.05);
    ldlt = MatM(HPH + Rm).ldlt();
    d2 = r.dot(ldlt.solve(r));
  }
  if (d2 > gate) return UpdateResult::kRejected;
  const Eigen::Matrix<double, kN, M> K =
      P_ * H.transpose() * ldlt.solve(MatM::Identity());
  Inject(K * r);
  const Cov IKH = Cov::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * Rm * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
  return UpdateResult::kApplied;
}

void Eskf::Inject(const Eigen::Matrix<double, kN, 1>& dx) {
  p_ += dx.segment<3>(P);
  v_ += dx.segment<3>(V);
  R_ = ClosestRotation(R_ * ExpSO3(dx.segment<3>(TH)));
  bg_ += dx.segment<3>(BG);
  ba_ += dx.segment<3>(BA);
  p_clone_ += dx.segment<3>(PC);
  R_clone_ = ClosestRotation(R_clone_ * ExpSO3(dx.segment<3>(THC)));
  td_ = std::clamp(td_ + dx(TD), -kMaxTimeOffset, kMaxTimeOffset);
}

UpdateResult Eskf::UpdateRelativePose(const Pose& motion, const Mat6& cov) {
  // Predicted motion from the clone: Z = T_clone^-1 T
  Vec3 p;
  Mat3 R;
  ImagePose(&p, &R);
  const Mat3 Zr = R_clone_.transpose() * R;
  const Vec3 zt = R_clone_.transpose() * (p - p_clone_);
  Pose Z = Pose::Identity();
  Z.linear() = Zr;
  Z.translation() = zt;
  const Vec6 r = LogSE3(Z.inverse() * motion);

  Eigen::Matrix<double, 6, kN> H = Eigen::Matrix<double, 6, kN>::Zero();
  H.block<3, 3>(0, TH).setIdentity();
  H.block<3, 3>(0, THC) = -Zr.transpose();
  H.block<3, 3>(3, P) = R.transpose();
  H.block<3, 3>(3, PC) = -R.transpose();
  H.block<3, 3>(3, THC) = Zr.transpose() * Hat(zt);
  if (OffsetShows()) {
    H.block<3, 1>(0, TD) = rate_ - bg_;
    H.block<3, 1>(3, TD) = R.transpose() * v_;
  }
  UpdateResult result = Update<6>(r, H, cov, kChi2Gate6);
  if (result != UpdateResult::kRejected) {
    relative_rejections_ = consistent_rejections_ = 0;
    speed_known_ns_ = timestamp_ns_;
  } else if (timestamp_ns_ > clone_timestamp_ns_ &&
             ShouldRecover(R_clone_ * (motion.translation() - zt) /
                               ((timestamp_ns_ - clone_timestamp_ns_) * 1e-9),
                           r.head<3>().norm())) {
    // A wrong camera time offset looks just like this: every motion disagrees
    // with the IMU. Take it as unknown again and learn it anew.
    if (options_.time_offset_sigma > 0.0) {
      P_.row(TD).setZero();
      P_.col(TD).setZero();
      P_(TD, TD) = options_.time_offset_sigma * options_.time_offset_sigma;
    }
    // Recover. Velocity: the motion's mean over the interval, in the world.
    const double dt = (timestamp_ns_ - clone_timestamp_ns_) * 1e-9;
    v_ = R_clone_ * motion.translation() / dt;
    // Only the velocity is lost: with nothing to correct it, the filter
    // integrated the accelerometer on its own. Biases do not move without
    // updates and the attitude came from the gyro, so both are kept with
    // their uncertainty. (Reopening the biases here let the next few motions
    // drag them far off: PennCOSYVIO "as" gained a 1.5 deg/s gyro bias error
    // in a fast turn and kept a 12 deg heading error.)
    const Mat3 Rv = R_clone_ * cov.bottomRightCorner<3, 3>() *
                    R_clone_.transpose() / (dt * dt);
    P_.block<3, kN>(V, 0).setZero();
    P_.block<kN, 3>(0, V).setZero();
    P_.block<3, 3>(V, V) = Rv + Mat3::Identity() * 0.01;
    // The position is the clone moved by the measured translation; the
    // rotation stays the gyro's (one VO motion that kept failing the gate is
    // no better a guess)
    p_ = p_clone_ + R_clone_ * motion.translation();
    P_.block<3, kN>(P, 0) = P_.block<3, kN>(PC, 0);
    P_.block<kN, 3>(0, P) = P_.block<kN, 3>(0, PC);
    P_.block<3, 3>(P, P) +=
        R_clone_ * cov.bottomRightCorner<3, 3>() * R_clone_.transpose();
    relative_rejections_ = consistent_rejections_ = 0;
    speed_known_ns_ = timestamp_ns_;
    result = UpdateResult::kRelocalized;
  }
  ClonePose();
  return result;
}

bool Eskf::ShouldRecover(const Vec3& speed_error, double rotation_error) {
  const int needed = options_.relocalize_after_rejections;
  // Each motion starts at the clone
  if (relative_rejections_++ == 0) rejected_since_ns_ = clone_timestamp_ns_;
  if (!options_.recovery_check) return relative_rejections_ >= needed;
  auto lasted = [&](int64_t since_ns, double s) {
    return (timestamp_ns_ - since_ns) * 1e-9 >= s;
  };
  // Whatever it is, coasting for good is worse
  if (relative_rejections_ >= needed &&
      lasted(rejected_since_ns_, options_.recovery_at_last)) {
    return true;
  }
  if (rotation_error > options_.recovery_rotation) {
    consistent_rejections_ = 0;
    return false;
  }
  // As far as the IMU's own errors may have changed the speed since then
  auto drift = [&](int64_t since_ns) {
    return options_.recovery_speed +
           options_.recovery_accel * (timestamp_ns_ - since_ns) * 1e-9;
  };
  if (consistent_rejections_ > 0 &&
      (speed_error - first_speed_error_).norm() > drift(first_rejected_ns_)) {
    consistent_rejections_ = 0;
  }
  if (consistent_rejections_++ == 0) {
    first_speed_error_ = speed_error;
    first_rejected_ns_ = timestamp_ns_;
    consistent_since_ns_ = clone_timestamp_ns_;
  }
  const bool plausible = speed_error.norm() < drift(speed_known_ns_);
  return consistent_rejections_ >= needed &&
         (plausible || lasted(consistent_since_ns_, options_.recovery_after));
}

UpdateResult Eskf::UpdateStationary(const Vec3& mean_gyro) {
  // r = [0 - v; 0 - (mean_gyro - bg)]
  speed_known_ns_ = timestamp_ns_;
  Eigen::Matrix<double, 6, 1> r;
  r.head<3>() = -v_;
  r.tail<3>() = -(mean_gyro - bg_);
  Eigen::Matrix<double, 6, kN> H = Eigen::Matrix<double, 6, kN>::Zero();
  H.block<3, 3>(0, V).setIdentity();
  H.block<3, 3>(3, BG) = -Mat3::Identity();
  Eigen::Matrix<double, 6, 6> Rm = Eigen::Matrix<double, 6, 6>::Zero();
  Rm.topLeftCorner<3, 3>() =
      Mat3::Identity() * std::pow(options_.stationary_velocity_sigma, 2);
  Rm.bottomRightCorner<3, 3>() =
      Mat3::Identity() * std::pow(options_.stationary_rate_sigma, 2);
  // Not gated: being still is the detector's call, and a filter that has
  // drifted to a large velocity must still be pulled back
  return Update<6>(r, H, Rm, std::numeric_limits<double>::infinity());
}

void Eskf::UpdateGyroBias(const Vec3& mean_gyro) {
  const double s2 = options_.rest_gyro_sigma * options_.rest_gyro_sigma;
  if (s2 <= 0.0 || P_.block<3, 3>(BG, BG).diagonal().maxCoeff() <= s2) return;
  Eigen::Matrix<double, 3, kN> H = Eigen::Matrix<double, 3, kN>::Zero();
  H.block<3, 3>(0, BG).setIdentity();
  Update<3>(mean_gyro - bg_, H, Mat3::Identity() * s2,
            std::numeric_limits<double>::infinity());
}

void StationaryDetector::Add(const ImuSample& sample) {
  window_.push_back(sample);
  const int64_t span = static_cast<int64_t>(options_.window_s * 1e9);
  while (!window_.empty() &&
         window_.front().timestamp_ns < sample.timestamp_ns - span) {
    window_.pop_front();
  }
}

Vec3 StationaryDetector::meanGyro() const {
  Vec3 sum = Vec3::Zero();
  for (const auto& s : window_) sum += s.gyro;
  return window_.empty() ? sum : Vec3(sum / window_.size());
}

double StationaryDetector::Vibration() const {
  if (window_.size() < 2) return 0.0;
  double sum = 0.0;
  for (size_t i = 1; i < window_.size(); ++i) {
    sum += (window_[i].accel - window_[i - 1].accel).squaredNorm();
  }
  return std::sqrt(0.5 * sum / (window_.size() - 1));
}

bool StationaryDetector::IsStationary() const {
  // Need most of a window
  if (window_.size() < 10 ||
      (window_.back().timestamp_ns - window_.front().timestamp_ns) <
          0.8 * options_.window_s * 1e9) {
    return false;
  }
  Vec3 mg = Vec3::Zero(), ma = Vec3::Zero();
  for (const auto& s : window_) {
    mg += s.gyro;
    ma += s.accel;
  }
  mg /= window_.size();
  ma /= window_.size();
  Vec3 vg = Vec3::Zero(), va = Vec3::Zero();
  for (const auto& s : window_) {
    vg += (s.gyro - mg).cwiseAbs2();
    va += (s.accel - ma).cwiseAbs2();
  }
  vg /= window_.size();
  va /= window_.size();
  return vg.maxCoeff() < options_.gyro_std * options_.gyro_std &&
         va.maxCoeff() < options_.accel_std * options_.accel_std;
}

UpdateResult Eskf::UpdateFieldPose(const PoseMeasurement& m) {
  if (!localized_) {
    Relocalize(m);
    return UpdateResult::kRelocalized;
  }
  Pose T = Pose::Identity();
  {
    Vec3 p;
    Mat3 R;
    ImagePose(&p, &R);
    T.linear() = R;
    T.translation() = p;
  }
  const Vec6 r = LogSE3(T.inverse() * m.T_world_body);
  Eigen::Matrix<double, 6, kN> H = Eigen::Matrix<double, 6, kN>::Zero();
  H.block<3, 3>(0, TH).setIdentity();
  H.block<3, 3>(3, P) = T.linear().transpose();
  if (OffsetShows()) {
    H.block<3, 1>(0, TD) = rate_ - bg_;
    H.block<3, 1>(3, TD) = T.linear().transpose() * v_;
  }
  Mat6 cov = m.covariance;
  cov.diagonal().head<3>().array() += std::pow(options_.field_sigma_rad, 2);
  cov.diagonal().tail<3>().array() += std::pow(options_.field_sigma_m, 2);
  const UpdateResult result = Update<6>(r, H, cov / FieldWeight(), kChi2Gate6,
                                        options_.field_soft_gate);
  if (result == UpdateResult::kRejected) {
    if (options_.consistent_relocalize && rejections_ > 0 &&
        !AgreesWithRejected(m)) {
      rejections_ = 0;  // a different error than the last one: start over
    }
    last_rejected_ = m;
    pose_at_rejected_ = T;
    if (++rejections_ >= options_.relocalize_after_rejections) {
      Relocalize(m);
      return UpdateResult::kRelocalized;
    }
    return result;
  }
  rejections_ = 0;
  last_field_ns_ = timestamp_ns_;
  has_field_ = true;
  ClonePose();
  return result;
}

double Eskf::FieldWeight() const {
  if (options_.field_correlation_s <= 0.0 || !has_field_) return 1.0;
  const double dt = static_cast<double>(timestamp_ns_ - last_field_ns_) * 1e-9;
  return std::clamp(dt / options_.field_correlation_s, 1e-3, 1.0);
}

bool Eskf::AgreesWithRejected(const PoseMeasurement& m) const {
  // The motion between the two field poses against the filter's own motion.
  // Their errors are what tells them apart: 0.3 m and 5 deg is well past a
  // good pair's noise and far below what a misread tag does.
  const Pose measured = last_rejected_.T_world_body.inverse() * m.T_world_body;
  const Pose moved = pose_at_rejected_.inverse() * pose();
  const Vec6 e = LogSE3(measured.inverse() * moved);
  return e.head<3>().norm() < 0.09 && e.tail<3>().norm() < 0.3;
}

UpdateResult Eskf::UpdateFieldPosition(const PositionMeasurement& m) {
  if (!localized_) return UpdateResult::kRejected;
  // The measured position moves with the rotation it was solved with, so an
  // attitude error shows up in it: r = z(R) - p
  Vec3 p;
  Mat3 R;
  ImagePose(&p, &R);
  const Vec3 r = m.p_world_body - p;
  Eigen::Matrix<double, 3, kN> H = Eigen::Matrix<double, 3, kN>::Zero();
  H.block<3, 3>(0, P).setIdentity();
  H.block<3, 3>(0, TH) = -m.d_rotation;
  if (OffsetShows()) {
    H.block<3, 1>(0, TD) = v_ - m.d_rotation * (rate_ - bg_);
  }
  const Mat3 cov =
      m.covariance + Mat3::Identity() * std::pow(options_.field_sigma_m, 2);
  const UpdateResult result = Update<3>(r, H, cov / FieldWeight(), kChi2Gate3,
                                        options_.field_soft_gate);
  if (result == UpdateResult::kApplied) {
    last_field_ns_ = timestamp_ns_;
    has_field_ = true;
    ClonePose();
  }
  return result;
}

void Eskf::Relocalize(const PoseMeasurement& m) {
  // Move the gravity-aligned world into the field frame with a yaw and a
  // translation (both are z-up), then let the measurement set position and
  // yaw: their prior uncertainty is opened up first, roll and pitch keep
  // what gravity gave them.
  const Pose T = pose();
  const double yaw = Yaw(m.T_world_body.linear()) - Yaw(T.linear());
  const Mat3 A = Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix();
  const Vec3 t = m.T_world_body.translation() - A * T.translation();
  p_ = A * p_ + t;
  v_ = A * v_;
  R_ = ClosestRotation(A * R_);
  // The velocity turns with the world, and so do its correlations with
  // everything else: rotating its own block alone leaves a matrix that is no
  // covariance (negative variances in some directions)
  P_.block<3, kN>(V, 0) = (A * P_.block<3, kN>(V, 0)).eval();
  P_.block<kN, 3>(0, V) = (P_.block<kN, 3>(0, V) * A.transpose()).eval();

  // Open up position and yaw (about world z, in the local attitude frame)
  const Vec3 z_local = R_.transpose() * Vec3::UnitZ();
  for (int i = 0; i < kN; ++i) {
    if (i < 3) continue;
    P_.block<3, 1>(P, i).setZero();
    P_.block<1, 3>(i, P).setZero();
  }
  P_.block<3, 3>(P, P) = Mat3::Identity() * 100.0;
  P_.block<3, 3>(TH, TH) += 10.0 * z_local * z_local.transpose();
  if (options_.consistent_relocalize && localized_) {
    // Tags that agree with each other but not with the filter's vertical: it
    // started on a moving robot, or lost its attitude. Give up the tilt, and
    // with it the velocity and accelerometer bias it corrupted.
    const Vec3 up = m.T_world_body.linear().transpose() * Vec3::UnitZ();
    const Vec3 e = z_local.cross(up);
    const double s2 = P_.block<3, 3>(TH, TH).trace() - 10.0 +
                      m.covariance.topLeftCorner<3, 3>().trace() + 1e-4;
    if (e.squaredNorm() > kChi2Gate3 * s2) {
      for (const int k : {V, TH, BA}) {
        P_.block<3, kN>(k, 0).setZero();
        P_.block<kN, 3>(0, k).setZero();
      }
      P_.block<3, 3>(V, V) = Mat3::Identity() * 4.0;
      P_.block<3, 3>(TH, TH) = Mat3::Identity() * 10.0;
      P_.block<3, 3>(BA, BA) = Mat3::Identity() * options_.accel_initial_bias *
                               options_.accel_initial_bias;
    }
  }
  ClonePose();

  const Vec6 r = LogSE3(pose().inverse() * m.T_world_body);
  Eigen::Matrix<double, 6, kN> H = Eigen::Matrix<double, 6, kN>::Zero();
  H.block<3, 3>(0, TH).setIdentity();
  H.block<3, 3>(3, P) = R_.transpose();
  Update<6>(r, H, m.covariance, std::numeric_limits<double>::infinity());
  ClonePose();
  localized_ = true;
  rejections_ = 0;
  last_field_ns_ = timestamp_ns_;
  has_field_ = true;
}

Pose Eskf::pose() const {
  Pose T = Pose::Identity();
  T.linear() = R_;
  T.translation() = p_;
  return T;
}

Mat6 Eskf::poseCovariance() const {
  // [dtheta; R^T dp]: the right perturbation of the pose
  Eigen::Matrix<double, 6, kN> J = Eigen::Matrix<double, 6, kN>::Zero();
  J.block<3, 3>(0, TH).setIdentity();
  J.block<3, 3>(3, P) = R_.transpose();
  return J * P_ * J.transpose();
}

}  // namespace vio
