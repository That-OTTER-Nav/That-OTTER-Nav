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

#include <Eigen/Cholesky>

#include "vio/Frames.h"
#include "vio/fusion/Fusion.h"

namespace vio {

namespace {
using Mat7 = Eigen::Matrix<double, 7, 7>;
using Row7 = Eigen::Matrix<double, 1, 7>;

// How long a fused-yaw rate error stays correlated, for turning a drift rate
// into a random walk on the yaw offset (s)
constexpr double kYawDriftCorrelation = 60.0;

// d Yaw(R Exp(dtheta)) / d dtheta, numerically: exact for any attitude
Eigen::RowVector3d YawJacobian(const Mat3& R) {
  constexpr double h = 1e-6;
  Eigen::RowVector3d J;
  for (int i = 0; i < 3; ++i) {
    Vec3 d = Vec3::Zero();
    d[i] = h;
    J[i] = WrapAngle(Yaw(R * ExpSO3(d)) - Yaw(R * ExpSO3(-d))) / (2.0 * h);
  }
  return J;
}
}  // namespace

PoseFilter::PoseFilter(const Options& options) : options_(options) { Reset(); }

void PoseFilter::Reset(const Pose& T_world_body, const Mat6& covariance) {
  pose_ = T_world_body;
  P_.setZero();
  P_.topLeftCorner<6, 6>() = covariance;
  P_(6, 6) = 1.0;
  yaw_offset_ = 0.0;
  has_yaw_ = false;
  localized_ = false;
  rejections_ = 0;
  timestamp_ns_ = 0;
}

void PoseFilter::Predict(int64_t timestamp_ns, const Pose& motion,
                         const Mat6& cov) {
  const double dt =
      timestamp_ns_ > 0 && timestamp_ns > timestamp_ns_
          ? static_cast<double>(timestamp_ns - timestamp_ns_) * 1e-9
          : 0.0;
  timestamp_ns_ = timestamp_ns;
  Mat7 F = Mat7::Identity();
  F.topLeftCorner<6, 6>() = Adjoint(motion.inverse());
  Mat7 Q = Mat7::Zero();
  Q.topLeftCorner<6, 6>() = cov;
  Q(6, 6) = options_.yaw_drift * options_.yaw_drift * kYawDriftCorrelation * dt;
  P_ = F * P_ * F.transpose() + Q;
  pose_ = Rigid(pose_ * motion);
}

UpdateResult PoseFilter::UpdateYaw(int64_t timestamp_ns, double yaw) {
  (void)timestamp_ns;
  const double noise2 = options_.yaw_noise * options_.yaw_noise;
  if (!has_yaw_) {
    // The device's yaw zero is arbitrary: the first reading fixes the offset
    yaw_offset_ = WrapAngle(yaw - Yaw(pose_.linear()));
    P_.row(6).setZero();
    P_.col(6).setZero();
    P_(6, 6) = noise2 + 1e-8;
    has_yaw_ = true;
    return UpdateResult::kApplied;
  }
  const double predicted = Yaw(pose_.linear()) + yaw_offset_;
  const double r = WrapAngle(yaw - predicted);
  Row7 H = Row7::Zero();
  H.head<3>() = YawJacobian(pose_.linear());
  H(6) = 1.0;
  const double S = (H * P_ * H.transpose())(0, 0) + noise2;
  if (r * r / S > kChi2Gate1) return UpdateResult::kRejected;
  const Eigen::Matrix<double, 7, 1> K = P_ * H.transpose() / S;
  const Eigen::Matrix<double, 7, 1> dx = K * r;
  pose_ = Rigid(pose_ * ExpSE3(dx.head<6>()));
  yaw_offset_ = WrapAngle(yaw_offset_ + dx(6));
  const Mat7 IKH = Mat7::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * noise2 * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
  return UpdateResult::kApplied;
}

UpdateResult PoseFilter::UpdateFieldPose(const PoseMeasurement& m) {
  const Vec6 r = LogSE3(pose_.inverse() * m.T_world_body);
  const Mat6 S = P_.topLeftCorner<6, 6>() + m.covariance;
  const double d2 = r.dot(S.ldlt().solve(r));
  if (!localized_ || (d2 > kChi2Gate6 &&
                      ++rejections_ >= options_.relocalize_after_rejections)) {
    // Move into the field frame: the pose becomes the measurement. The
    // device yaw offset follows the change of world frame.
    const double dyaw = Yaw(m.T_world_body.linear()) - Yaw(pose_.linear());
    yaw_offset_ = WrapAngle(yaw_offset_ - dyaw);
    pose_ = Rigid(m.T_world_body);
    P_.topLeftCorner<6, 6>() = m.covariance;
    P_.topRightCorner<6, 1>().setZero();
    P_.bottomLeftCorner<1, 6>().setZero();
    if (has_yaw_) P_(6, 6) += m.covariance(2, 2);
    localized_ = true;
    rejections_ = 0;
    return UpdateResult::kRelocalized;
  }
  if (d2 > kChi2Gate6) return UpdateResult::kRejected;
  rejections_ = 0;
  Eigen::Matrix<double, 6, 7> H = Eigen::Matrix<double, 6, 7>::Zero();
  H.leftCols<6>().setIdentity();
  const Eigen::Matrix<double, 7, 6> K =
      P_ * H.transpose() * S.ldlt().solve(Mat6::Identity());
  const Eigen::Matrix<double, 7, 1> dx = K * r;
  pose_ = Rigid(pose_ * ExpSE3(dx.head<6>()));
  yaw_offset_ = WrapAngle(yaw_offset_ + dx(6));
  const Mat7 IKH = Mat7::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * m.covariance * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
  return UpdateResult::kApplied;
}

}  // namespace vio
