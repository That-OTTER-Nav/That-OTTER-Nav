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

#pragma once

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>

// Small SO(3)/SE(3) toolkit used across vio-core.
//
// Conventions:
//   - A pose T_a_b maps points from frame b to frame a: p_a = T_a_b * p_b.
//   - Tangent vectors are [rotation (rad); translation (m)], 6x1.
//   - Covariances are of a perturbation applied on the right (in the body
//     frame): T = T_hat * Exp(delta), unless a function says otherwise. This
//     is GTSAM's Pose3 convention, which Stereo_VO used.
namespace vio {

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Pose = Eigen::Isometry3d;

inline Mat3 Hat(const Vec3& w) {
  Mat3 m;
  m << 0.0, -w.z(), w.y(), w.z(), 0.0, -w.x(), -w.y(), w.x(), 0.0;
  return m;
}

inline Mat3 ExpSO3(const Vec3& w) {
  const double theta = w.norm();
  if (theta < 1e-12) {
    return Mat3::Identity() + Hat(w);
  }
  return Eigen::AngleAxisd(theta, w / theta).toRotationMatrix();
}

inline Vec3 LogSO3(const Mat3& R) {
  const Eigen::AngleAxisd aa(R);
  return aa.angle() * aa.axis();
}

// Left Jacobian of SO(3), used by Exp/Log on SE(3)
inline Mat3 LeftJacobianSO3(const Vec3& w) {
  const double theta = w.norm();
  const Mat3 W = Hat(w);
  if (theta < 1e-8) {
    return Mat3::Identity() + 0.5 * W;
  }
  const double t2 = theta * theta;
  return Mat3::Identity() + (1.0 - std::cos(theta)) / t2 * W +
         (theta - std::sin(theta)) / (t2 * theta) * W * W;
}

inline Pose ExpSE3(const Vec6& xi) {
  const Vec3 w = xi.head<3>();
  Pose T = Pose::Identity();
  T.linear() = ExpSO3(w);
  T.translation() = LeftJacobianSO3(w) * xi.tail<3>();
  return T;
}

inline Vec6 LogSE3(const Pose& T) {
  const Vec3 w = LogSO3(T.linear());
  Vec6 xi;
  xi.head<3>() = w;
  xi.tail<3>() = LeftJacobianSO3(w).inverse() * T.translation();
  return xi;
}

// Adjoint of T: Exp(Ad(T) xi) = T Exp(xi) T^-1, for xi = [w; v]
inline Mat6 Adjoint(const Pose& T) {
  Mat6 A = Mat6::Zero();
  const Mat3 R = T.linear();
  A.topLeftCorner<3, 3>() = R;
  A.bottomRightCorner<3, 3>() = R;
  A.bottomLeftCorner<3, 3>() = Hat(T.translation()) * R;
  return A;
}

// The nearest true rotation to R (Frobenius norm), and a pose snapped to it.
// Composing many poses leaves rounding error in the rotation; Stereo_VO found
// that a run of constant-velocity predictions amplifies it until the pose is
// no longer finite, so poses carried between frames are snapped.
inline Mat3 ClosestRotation(const Mat3& R) {
  Eigen::JacobiSVD<Mat3> svd(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat3 out = svd.matrixU() * svd.matrixV().transpose();
  if (out.determinant() < 0.0) {
    Mat3 U = svd.matrixU();
    U.col(2) *= -1.0;
    out = U * svd.matrixV().transpose();
  }
  return out;
}

inline Pose Rigid(const Pose& T) {
  Pose out = Pose::Identity();
  out.linear() = ClosestRotation(T.linear());
  out.translation() = T.translation();
  return out;
}

inline bool IsFinite(const Pose& T) { return T.matrix().allFinite(); }

// Wrap an angle to (-pi, pi]
inline double WrapAngle(double a) {
  constexpr double kPi = 3.14159265358979323846;
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) a += 2.0 * kPi;
  return a - kPi;
}

}  // namespace vio
