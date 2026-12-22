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

// Adapted from Stereo_VO (twin_vo/src/motion/pnp_motion.cpp),
// https://github.com/Tim-HW/Stereo_VO, under the MIT License:
//
// Copyright (c) 2026 Timothée Fréville
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to
// deal in the Software without restriction, including without limitation the
// rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
// sell copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
// IN THE SOFTWARE.

#include "vio/motion/PnpMotion.h"

#include <algorithm>
#include <vector>

#include <Eigen/Cholesky>
#include <opencv2/calib3d.hpp>

namespace vio {

namespace {
constexpr int kRansacIterations = 100;
constexpr double kConfidence = 0.999;
}  // namespace

PnpMotion::PnpMotion(const StereoCamera& camera, const VoConfig& config)
    : camera_(camera),
      camera_matrix_(camera.CameraMatrix()),
      min_inliers_(config.pnp_min_inliers),
      ransac_px_(config.ransac_px),
      pixel_sigma_(config.pixel_sigma) {}

std::optional<MotionEstimate> PnpMotion::Estimate(
    const std::vector<cv::Point3f>& prev_points_cam,
    const std::vector<float>& prev_disparity,
    const std::vector<cv::Point2f>& curr_pixels) const {
  if (static_cast<int>(prev_points_cam.size()) < min_inliers_) {
    return std::nullopt;
  }

  MotionEstimate result;
  cv::Mat rvec, tvec;
  const bool ok = cv::solvePnPRansac(
      prev_points_cam, curr_pixels, camera_matrix_, cv::noArray(), rvec, tvec,
      false, kRansacIterations, static_cast<float>(ransac_px_), kConfidence,
      result.inliers, cv::SOLVEPNP_ITERATIVE);
  if (!ok || static_cast<int>(result.inliers.size()) < min_inliers_) {
    return std::nullopt;
  }

  // Refine on the inliers
  std::vector<cv::Point3f> obj;
  std::vector<cv::Point2f> img;
  obj.reserve(result.inliers.size());
  img.reserve(result.inliers.size());
  for (int i : result.inliers) {
    obj.push_back(prev_points_cam[i]);
    img.push_back(curr_pixels[i]);
  }
  cv::solvePnPRefineLM(obj, img, camera_matrix_, cv::noArray(), rvec, tvec);

  // PnP gives T_curr_prev, which maps previous-camera points into the current
  // camera. The camera's motion is its inverse.
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  Pose T_curr_prev = Pose::Identity();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) T_curr_prev.linear()(r, c) = R.at<double>(r, c);
    T_curr_prev.translation()(r) = tvec.at<double>(r);
  }
  T_curr_prev = Rigid(T_curr_prev);
  if (!IsFinite(T_curr_prev)) return std::nullopt;
  result.T_prev_curr = T_curr_prev.inverse();
  result.covariance =
      Covariance(prev_points_cam, prev_disparity, result.inliers, T_curr_prev);
  return result;
}

Mat6 PnpMotion::Covariance(const std::vector<cv::Point3f>& prev_points,
                           const std::vector<float>& prev_disparity,
                           const std::vector<int>& inliers,
                           const Pose& T_curr_prev) const {
  // Perturb T_curr_prev on the left: T = Exp(e) T_hat, so a point moves by
  // d p_c = [-[p_c]x, I] e. The motion T_prev_curr = T^-1 = T_hat^-1 Exp(-e)
  // then has right perturbation -e, with the same covariance.
  //
  // Each residual's noise is the pixel noise of the current observation plus
  // the previous stereo point's uncertainty (pixel noise on u, v and the
  // disparity) carried through the projection.
  const double s2 = pixel_sigma_ * pixel_sigma_;
  Mat6 info = Mat6::Zero();
  const Mat3 R = T_curr_prev.linear();
  for (int i : inliers) {
    const cv::Point3f& q = prev_points[i];
    const Vec3 p_prev(q.x, q.y, q.z);
    const Vec3 p = T_curr_prev * p_prev;
    if (p.z() <= 1e-6) continue;
    const double iz = 1.0 / p.z();
    Eigen::Matrix<double, 2, 3> Jpi;
    Jpi << camera_.fx * iz, 0.0, -camera_.fx * p.x() * iz * iz,  //
        0.0, camera_.fy * iz, -camera_.fy * p.y() * iz * iz;

    // Stereo point covariance from (u, v, d) noise
    const double d = std::max(static_cast<double>(prev_disparity[i]), 0.5);
    const double z = p_prev.z();
    const double u_c = p_prev.x() * camera_.fx / z;  // u - cx
    const double v_c = p_prev.y() * camera_.fy / z;  // v - cy
    const double dz_dd = -z / d;
    Mat3 Jp;                                              // d[x y z] / d[u v d]
    Jp << z / camera_.fx, 0.0, u_c / camera_.fx * dz_dd,  //
        0.0, z / camera_.fy, v_c / camera_.fy * dz_dd,    //
        0.0, 0.0, dz_dd;
    Mat3 S_uvd = Mat3::Identity() * s2;
    S_uvd(2, 2) = 2.0 * s2;  // disparity = uL - uR
    const Mat3 S_point = R * Jp * S_uvd * Jp.transpose() * R.transpose();
    const Eigen::Matrix2d S_r =
        Eigen::Matrix2d::Identity() * s2 + Jpi * S_point * Jpi.transpose();

    Eigen::Matrix<double, 3, 6> Jp_e;
    Jp_e.leftCols<3>() = -Hat(p);
    Jp_e.rightCols<3>() = Mat3::Identity();
    const Eigen::Matrix<double, 2, 6> J = Jpi * Jp_e;
    info += J.transpose() * S_r.inverse() * J;
  }
  // A weak prior keeps a degenerate geometry (e.g. all points far away)
  // invertible: 1 rad and 10 m
  info.diagonal().head<3>().array() += 1.0;
  info.diagonal().tail<3>().array() += 0.01;
  Mat6 cov = info.ldlt().solve(Mat6::Identity());
  return 0.5 * (cov + cov.transpose());
}

}  // namespace vio
