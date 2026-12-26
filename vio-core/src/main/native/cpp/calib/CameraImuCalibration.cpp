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

#include <algorithm>
#include <cmath>
#include <limits>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>

namespace vio {

namespace {

constexpr double kMaxOffset_s = 0.25;  // searched either way
constexpr double kOffsetStep_s = 0.005;
constexpr int kMinMotions = 100;
constexpr int kMinInliers = 25;
constexpr double kMinTurning = 0.1;  // rad/s RMS, about two axes
// The rotation and offset a good calibration should reach, 1 sigma
constexpr double kMaxRotationSigma = 0.2 * 3.14159265358979 / 180.0;
constexpr double kMaxOffsetSigma_s = 0.002;

using Vec7 = Eigen::Matrix<double, 7, 1>;
using Mat7 = Eigen::Matrix<double, 7, 7>;

// The rotation R that minimizes sum |a - R b|^2, given S = sum a b^T
Mat3 BestRotation(const Mat3& S) {
  const Eigen::JacobiSVD<Mat3> svd(S,
                                   Eigen::ComputeFullU | Eigen::ComputeFullV);
  Vec3 d(1.0, 1.0, 1.0);
  if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0) {
    d.z() = -1.0;
  }
  return svd.matrixU() * d.asDiagonal() * svd.matrixV().transpose();
}

int64_t Ns(double seconds) {
  return static_cast<int64_t>(std::llround(seconds * 1e9));
}

}  // namespace

void CameraImuCalibrator::AddImu(const ImuSample& s) {
  if (!s.has_gyro || !s.gyro.allFinite()) return;
  if (imu_.empty()) {
    integral_.push_back(Vec3::Zero());
  } else {
    const double dt = (s.timestamp_ns - imu_.back().timestamp_ns) * 1e-9;
    if (dt <= 0.0) return;
    integral_.push_back(integral_.back() +
                        0.5 * dt * (imu_.back().gyro + s.gyro));
  }
  imu_.push_back(s);
}

void CameraImuCalibrator::AddMotion(int64_t from_ns, int64_t to_ns,
                                    const Mat3& R_prev_curr) {
  if (to_ns > from_ns) motions_.push_back({from_ns, to_ns, R_prev_curr});
}

void CameraImuCalibrator::AddFrame(const VoFrame& frame,
                                   const Mat3& R_camera_rectified) {
  if (has_frame_ && !frame.first && !frame.pnp_failed &&
      frame.pnp_inliers >= kMinInliers) {
    AddMotion(last_frame_ns_, frame.timestamp_ns,
              R_camera_rectified * frame.motion.linear() *
                  R_camera_rectified.transpose());
  }
  last_frame_ns_ = frame.timestamp_ns;
  has_frame_ = true;
}

Vec3 CameraImuCalibrator::Integral(int64_t t) const {
  const auto it = std::upper_bound(
      imu_.begin(), imu_.end(), t,
      [](int64_t v, const ImuSample& s) { return v < s.timestamp_ns; });
  if (it == imu_.begin()) return integral_.front();
  if (it == imu_.end()) return integral_.back();
  const size_t i = it - imu_.begin();
  const ImuSample &a = imu_[i - 1], &b = imu_[i];
  const double dt = (t - a.timestamp_ns) * 1e-9;
  const double f = dt / ((b.timestamp_ns - a.timestamp_ns) * 1e-9);
  return integral_[i - 1] + dt * (a.gyro + 0.5 * f * (b.gyro - a.gyro));
}

Mat3 CameraImuCalibrator::GyroRotation(int64_t from, int64_t to,
                                       const Vec3& bias) const {
  auto it = std::upper_bound(
      imu_.begin(), imu_.end(), from,
      [](int64_t v, const ImuSample& s) { return v < s.timestamp_ns; });
  Mat3 R = Mat3::Identity();
  int64_t t = from;
  Vec3 at = Integral(from);
  while (t < to) {
    const bool inside = it != imu_.end() && it->timestamp_ns < to;
    const int64_t next = inside ? it->timestamp_ns : to;
    const Vec3 then = inside ? integral_[it - imu_.begin()] : Integral(to);
    R = R * ExpSO3(then - at - bias * ((next - t) * 1e-9));
    t = next;
    at = then;
    if (inside) ++it;
  }
  return R;
}

CameraImuCalibration CameraImuCalibrator::Solve() const {
  CameraImuCalibration out;
  for (const Motion& m : motions_) out.turned += LogSO3(m.R).cwiseAbs();
  // Those with gyro readings around them for every offset tried
  std::vector<Motion> motions;
  if (!imu_.empty()) {
    const int64_t margin = Ns(kMaxOffset_s + 0.05);
    for (const Motion& m : motions_) {
      if (m.from_ns >= imu_.front().timestamp_ns + margin &&
          m.to_ns <= imu_.back().timestamp_ns - margin) {
        motions.push_back(m);
      }
    }
  }
  const int n = static_cast<int>(motions.size());
  out.motions = n;
  if (imu_.empty()) {
    out.problem = "No gyro readings have arrived.";
    return out;
  }
  if (n < kMinMotions) {
    out.problem = motions_.size() < kMinMotions
                      ? "Keep going: too few camera motions so far."
                      : "The images and the gyro readings do not overlap in "
                        "time: check the IMU's timestamps.";
    return out;
  }

  // Coarse: for each offset, turn rates related by a rotation and a bias,
  // gyro = R camera + b, in closed form. The best fit gives the offset.
  std::vector<Vec3> cam(n);
  std::vector<double> dt(n);
  Vec3 cam_mean = Vec3::Zero();
  for (int i = 0; i < n; ++i) {
    dt[i] = (motions[i].to_ns - motions[i].from_ns) * 1e-9;
    cam[i] = LogSO3(motions[i].R) / dt[i];
    cam_mean += cam[i] / n;
  }
  double best = std::numeric_limits<double>::infinity();
  double explained = 0.0;
  const int steps = static_cast<int>(std::lround(kMaxOffset_s / kOffsetStep_s));
  for (int k = -steps; k <= steps; ++k) {
    const double td = k * kOffsetStep_s;
    std::vector<Vec3> gyro(n);
    Vec3 mean = Vec3::Zero();
    for (int i = 0; i < n; ++i) {
      gyro[i] = (Integral(motions[i].to_ns + Ns(td)) -
                 Integral(motions[i].from_ns + Ns(td))) /
                dt[i];
      mean += gyro[i] / n;
    }
    Mat3 S = Mat3::Zero();
    double cc = 0.0, gg = 0.0;
    for (int i = 0; i < n; ++i) {
      S += (gyro[i] - mean) * (cam[i] - cam_mean).transpose();
      cc += (cam[i] - cam_mean).squaredNorm();
      gg += (gyro[i] - mean).squaredNorm();
    }
    const Mat3 R = BestRotation(S);
    const double cross = (R.transpose() * S).trace();
    if (cross <= 0.0 || cc <= 0.0 || gg <= 0.0) continue;
    // Shape, not size, so that wrong units still line up and can be named
    const double misfit = 1.0 - cross * cross / (cc * gg);
    if (misfit < best) {
      best = misfit;
      explained = 1.0 - misfit;
      out.R_imu_camera = R;
      out.time_offset_s = td;
      out.gyro_bias = mean - R * cam_mean;
      out.gyro_scale = cross / cc;
    }
  }

  // Its size, without the motions VO got badly wrong
  std::vector<Vec3> gyro(n);
  std::vector<double> miss(n);
  for (int i = 0; i < n; ++i) {
    gyro[i] = (Integral(motions[i].to_ns + Ns(out.time_offset_s)) -
               Integral(motions[i].from_ns + Ns(out.time_offset_s))) /
                  dt[i] -
              out.gyro_bias;
    miss[i] = (gyro[i] - out.gyro_scale * (out.R_imu_camera * cam[i])).norm();
  }
  std::vector<double> sorted_miss = miss;
  std::nth_element(sorted_miss.begin(), sorted_miss.begin() + n / 2,
                   sorted_miss.end());
  double along = 0.0, size = 0.0;
  Mat3 cam_spread = Mat3::Zero(), gyro_spread = Mat3::Zero();
  int good = 0;
  for (int i = 0; i < n; ++i) {
    if (miss[i] > 3.0 * sorted_miss[n / 2]) continue;
    along += gyro[i].dot(out.R_imu_camera * cam[i]);
    size += cam[i].squaredNorm();
    cam_spread += cam[i] * cam[i].transpose();
    gyro_spread += gyro[i] * gyro[i].transpose();
    ++good;
  }
  if (size > 0.0) out.gyro_scale = along / size;

  // How fast it turned about its three main directions (rad/s RMS): about one
  // axis only, the rotation around that axis is unknown. The lower of the two
  // sensors' views, since noise in either looks like turning.
  auto turning = [good](const Mat3& spread) -> Vec3 {
    return Eigen::SelfAdjointEigenSolver<Mat3>(spread / good)
        .eigenvalues()
        .cwiseMax(0.0)
        .cwiseSqrt();
  };
  const Vec3 axes = turning(cam_spread).cwiseMin(turning(gyro_spread));
  if (axes[1] < kMinTurning) {
    out.problem = axes[2] < kMinTurning
                      ? "Turn more: hardly any rotation so far."
                      : "Turn about another axis as well (pitch, roll or yaw).";
    return out;
  }
  if (explained < 0.8) {
    out.problem =
        "The gyro and the cameras do not describe the same motion. Check that "
        "the IMU is fixed to the cameras, that its x, y and z belong to one "
        "right-handed set of axes, and that nothing moves in view.";
    return out;
  }
  if (out.gyro_scale < 0.9 || out.gyro_scale > 1.1) {
    out.problem =
        out.gyro_scale > 45.0 && out.gyro_scale < 70.0
            ? "The gyro reads in degrees per second: send radians per second."
            : "The gyro reads a different turn rate than the cameras saw. "
              "Check its units (rad/s) and the stereo calibration.";
    return out;
  }

  // Fine: least squares on the rotations themselves, over the camera's
  // rotation on the IMU, the bias and the offset, with VO's outliers
  // weighted down (Huber)
  Mat3 R = out.R_imu_camera;
  Vec3 bias = out.gyro_bias;
  double td = out.time_offset_s;
  auto residual = [&](const Motion& m, const Mat3& Rx, const Vec3& b,
                      double offset) -> Vec3 {
    const Mat3 gyro =
        GyroRotation(m.from_ns + Ns(offset), m.to_ns + Ns(offset), b);
    return LogSO3((Rx * m.R * Rx.transpose()).transpose() * gyro);
  };
  Mat7 H = Mat7::Zero();
  double sigma2 = 0.0;
  for (int iteration = 0; iteration < 8; ++iteration) {
    std::vector<Vec3> r(n);
    std::vector<double> size(n);
    for (int i = 0; i < n; ++i) {
      r[i] = residual(motions[i], R, bias, td);
      size[i] = r[i].norm();
    }
    std::vector<double> sorted = size;
    std::nth_element(sorted.begin(), sorted.begin() + n / 2, sorted.end());
    const double huber = std::max(2.0 * sorted[n / 2], 1e-7);
    H.setZero();
    Vec7 g = Vec7::Zero();
    double sum = 0.0, weights = 0.0;
    for (int i = 0; i < n; ++i) {
      Eigen::Matrix<double, 3, 7> J;
      constexpr double kE = 1e-5, kT = 1e-3;
      for (int a = 0; a < 3; ++a) {
        const Vec3 e = Vec3::Unit(a) * kE;
        J.col(a) = (residual(motions[i], R * ExpSO3(e), bias, td) -
                    residual(motions[i], R * ExpSO3(-e), bias, td)) /
                   (2.0 * kE);
        J.col(3 + a) = (residual(motions[i], R, bias + e, td) -
                        residual(motions[i], R, bias - e, td)) /
                       (2.0 * kE);
      }
      J.col(6) = (residual(motions[i], R, bias, td + kT) -
                  residual(motions[i], R, bias, td - kT)) /
                 (2.0 * kT);
      const double w = size[i] > huber ? huber / size[i] : 1.0;
      H += w * J.transpose() * J;
      g += w * J.transpose() * r[i];
      sum += w * r[i].squaredNorm();
      weights += w;
    }
    sigma2 = sum / (3.0 * weights);
    const Vec7 step = -H.ldlt().solve(g);
    if (!step.allFinite()) break;
    R = ClosestRotation(R * ExpSO3(step.head<3>()));
    bias += step.segment<3>(3);
    td = std::clamp(td + step[6], -kMaxOffset_s, kMaxOffset_s);
    if (step.head<3>().norm() < 1e-7 && std::abs(step[6]) < 1e-7) break;
  }
  const Mat7 covariance = H.ldlt().solve(Mat7::Identity()) * sigma2;
  out.R_imu_camera = R;
  out.gyro_bias = bias;
  out.time_offset_s = td;
  out.rotation_sigma_rad = std::sqrt(Eigen::SelfAdjointEigenSolver<Mat3>(
                                         Mat3(covariance.topLeftCorner<3, 3>()))
                                         .eigenvalues()[2]);
  out.time_offset_sigma_s = std::sqrt(covariance(6, 6));
  double squares = 0.0;
  for (int i = 0; i < n; ++i) {
    squares += (residual(motions[i], R, bias, td) / dt[i]).squaredNorm() / n;
  }
  out.residual = std::sqrt(squares);

  if (std::abs(td) > kMaxOffset_s - 0.01) {
    out.problem =
        "The IMU's clock is more than a quarter of a second off: check its "
        "timestamps.";
  } else if (!(out.rotation_sigma_rad < kMaxRotationSigma) ||
             !(out.time_offset_sigma_s < kMaxOffsetSigma_s)) {
    out.problem = "Keep turning: the estimate is still settling.";
  } else {
    out.ok = true;
  }
  return out;
}

}  // namespace vio
