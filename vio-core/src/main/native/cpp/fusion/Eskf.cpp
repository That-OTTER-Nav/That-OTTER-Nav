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

#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Cholesky>

#include "vio/Frames.h"
#include "vio/fusion/Fusion.h"

// Error-state Kalman filter after J. Sola, "Quaternion kinematics for the
// error-state Kalman filter" (2017), with local attitude errors, plus a
// cloned pose for relative (VO) updates as in S. Roumeliotis and J. Burdick,
// "Stochastic cloning" (ICRA 2002).
namespace vio {

namespace {
constexpr int P = 0, V = 3, TH = 6, BG = 9, BA = 12, PC = 15, THC = 18;
const Vec3 kGravityWorld(0.0, 0.0, -kGravity);
// A gap in the IMU stream longer than this is not integrated across
constexpr double kMaxImuGap = 0.5;  // s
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

void Eskf::InitializeFromGravity(int64_t timestamp_ns, const Vec3& mean_accel) {
  // Rotate the measured "up" onto world +z, then remove the yaw
  Mat3 R =
      Eigen::Quaterniond::FromTwoVectors(mean_accel.normalized(), Vec3::UnitZ())
          .toRotationMatrix();
  R = Eigen::AngleAxisd(-Yaw(R), Vec3::UnitZ()).toRotationMatrix() * R;
  Mat6 cov = Mat6::Zero();
  cov.diagonal() << 1e-4, 1e-4, 1e-8, 1e-8, 1e-8, 1e-8;
  Pose T = Pose::Identity();
  T.linear() = R;
  Initialize(timestamp_ns, T, Vec3::Zero(), cov);
  P_.block<3, 3>(V, V) = Mat3::Identity() * 1e-4;
  ClonePose();
}

void Eskf::Initialize(int64_t timestamp_ns, const Pose& T_world_body,
                      const Vec3& velocity, const Mat6& pose_covariance) {
  timestamp_ns_ = timestamp_ns;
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
  const Mat3 P_bg = P_.block<3, 3>(BG, BG), P_ba = P_.block<3, 3>(BA, BA);
  Initialize(timestamp_ns, T_world_body, velocity, pose_covariance);
  bg_ = bg;
  ba_ = ba;
  P_.block<3, 3>(BG, BG) = P_bg;
  P_.block<3, 3>(BA, BA) = P_ba;
}

void Eskf::Propagate(const ImuSample& s) {
  if (!initialized_ || !s.has_gyro || !s.has_accel) return;
  last_sample_ = s;
  has_sample_ = true;
  const double dt = static_cast<double>(s.timestamp_ns - timestamp_ns_) * 1e-9;
  if (dt <= 0.0) return;  // out of order or repeated: ignored
  timestamp_ns_ = s.timestamp_ns;
  if (dt > kMaxImuGap) return;  // a dropout: do not integrate across it

  const Vec3 w = s.gyro - bg_;
  const Vec3 a = s.accel - ba_;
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
  Q.block<3, 3>(V, V) = Mat3::Identity() * k * options_.accel_noise_density *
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
  P_ = F * P_ * F.transpose() + Q;
  P_ = 0.5 * (P_ + P_.transpose());
}

void Eskf::PropagateTo(int64_t timestamp_ns) {
  if (!has_sample_ || timestamp_ns <= timestamp_ns_) return;
  ImuSample s = last_sample_;
  s.timestamp_ns = timestamp_ns;
  Propagate(s);
}

void Eskf::ClonePose() {
  p_clone_ = p_;
  R_clone_ = R_;
  clone_timestamp_ns_ = timestamp_ns_;
  // P' = J P J^T: the clone's error is a copy of the pose's error
  Cov J = Cov::Zero();
  J.topLeftCorner<15, 15>().setIdentity();
  J.block<3, 3>(PC, P).setIdentity();
  J.block<3, 3>(THC, TH).setIdentity();
  P_ = J * P_ * J.transpose();
}

template <int M>
UpdateResult Eskf::Update(const Eigen::Matrix<double, M, 1>& r,
                          const Eigen::Matrix<double, M, kN>& H,
                          const Eigen::Matrix<double, M, M>& Rm, double gate) {
  using MatM = Eigen::Matrix<double, M, M>;
  const MatM S = H * P_ * H.transpose() + Rm;
  const auto ldlt = S.ldlt();
  const double d2 = r.dot(ldlt.solve(r));
  last_nis_ = d2;
  if (!std::isfinite(d2) || d2 > gate) return UpdateResult::kRejected;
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
}

UpdateResult Eskf::UpdateRelativePose(const Pose& motion, const Mat6& cov) {
  // Predicted motion from the clone: Z = T_clone^-1 T
  const Mat3 Zr = R_clone_.transpose() * R_;
  const Vec3 zt = R_clone_.transpose() * (p_ - p_clone_);
  Pose Z = Pose::Identity();
  Z.linear() = Zr;
  Z.translation() = zt;
  const Vec6 r = LogSE3(Z.inverse() * motion);

  Eigen::Matrix<double, 6, kN> H = Eigen::Matrix<double, 6, kN>::Zero();
  H.block<3, 3>(0, TH).setIdentity();
  H.block<3, 3>(0, THC) = -Zr.transpose();
  H.block<3, 3>(3, P) = R_.transpose();
  H.block<3, 3>(3, PC) = -R_.transpose();
  H.block<3, 3>(3, THC) = Zr.transpose() * Hat(zt);
  UpdateResult result = Update<6>(r, H, cov, kChi2Gate6);
  if (result != UpdateResult::kRejected) {
    relative_rejections_ = 0;
  } else if (++relative_rejections_ >= options_.relocalize_after_rejections &&
             timestamp_ns_ > clone_timestamp_ns_) {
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
    relative_rejections_ = 0;
    result = UpdateResult::kRelocalized;
  }
  ClonePose();
  return result;
}

UpdateResult Eskf::UpdateStationary(const Vec3& mean_gyro) {
  // r = [0 - v; 0 - (mean_gyro - bg)]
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
  const Vec6 r = LogSE3(pose().inverse() * m.T_world_body);
  Eigen::Matrix<double, 6, kN> H = Eigen::Matrix<double, 6, kN>::Zero();
  H.block<3, 3>(0, TH).setIdentity();
  H.block<3, 3>(3, P) = R_.transpose();
  const UpdateResult result = Update<6>(r, H, m.covariance, kChi2Gate6);
  if (result == UpdateResult::kRejected) {
    if (++rejections_ >= options_.relocalize_after_rejections) {
      Relocalize(m);
      return UpdateResult::kRelocalized;
    }
    return result;
  }
  rejections_ = 0;
  ClonePose();
  return result;
}

UpdateResult Eskf::UpdateFieldPosition(const PositionMeasurement& m) {
  if (!localized_) return UpdateResult::kRejected;
  // The measured position moves with the rotation it was solved with, so an
  // attitude error shows up in it: r = z(R) - p
  const Vec3 r = m.p_world_body - p_;
  Eigen::Matrix<double, 3, kN> H = Eigen::Matrix<double, 3, kN>::Zero();
  H.block<3, 3>(0, P).setIdentity();
  H.block<3, 3>(0, TH) = -m.d_rotation;
  const UpdateResult result = Update<3>(r, H, m.covariance, kChi2Gate3);
  if (result == UpdateResult::kApplied) ClonePose();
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
  P_.block<3, 3>(V, V) = A * P_.block<3, 3>(V, V) * A.transpose();

  // Open up position and yaw (about world z, in the local attitude frame)
  const Vec3 z_local = R_.transpose() * Vec3::UnitZ();
  for (int i = 0; i < kN; ++i) {
    if (i < 3) continue;
    P_.block<3, 1>(P, i).setZero();
    P_.block<1, 3>(i, P).setZero();
  }
  P_.block<3, 3>(P, P) = Mat3::Identity() * 100.0;
  P_.block<3, 3>(TH, TH) += 10.0 * z_local * z_local.transpose();
  ClonePose();

  const Vec6 r = LogSE3(pose().inverse() * m.T_world_body);
  Eigen::Matrix<double, 6, kN> H = Eigen::Matrix<double, 6, kN>::Zero();
  H.block<3, 3>(0, TH).setIdentity();
  H.block<3, 3>(3, P) = R_.transpose();
  Update<6>(r, H, m.covariance, std::numeric_limits<double>::infinity());
  ClonePose();
  localized_ = true;
  rejections_ = 0;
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
