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

#include "vio/replay/StereoRectifier.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace vio {

namespace {

cv::Mat K(const EurocSensor& s) {
  if (s.intrinsics.size() != 4) {
    throw std::invalid_argument("camera intrinsics need [fu, fv, cu, cv]");
  }
  return (cv::Mat_<double>(3, 3) << s.intrinsics[0], 0, s.intrinsics[2], 0,
          s.intrinsics[1], s.intrinsics[3], 0, 0, 1);
}

cv::Mat D(const EurocSensor& s) {
  return cv::Mat(s.distortion_coefficients, true).reshape(1, 1);
}

cv::Mat ToCv(const Mat3& m) {
  cv::Mat out(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) out.at<double>(r, c) = m(r, c);
  }
  return out;
}

bool NoDistortion(const EurocSensor& s) {
  for (double d : s.distortion_coefficients) {
    if (std::abs(d) > 1e-12) return false;
  }
  return true;
}

}  // namespace

StereoRectifier::StereoRectifier(const EurocSensor& cam0,
                                 const EurocSensor& cam1) {
  if (cam0.camera_model != "pinhole" || cam1.camera_model != "pinhole") {
    throw std::invalid_argument("only pinhole cameras are supported");
  }
  const bool fisheye = cam0.distortion_model == "equidistant";
  if (!fisheye && cam0.distortion_model != "radial-tangential") {
    throw std::invalid_argument("unsupported distortion model " +
                                cam0.distortion_model);
  }
  if (cam0.distortion_model != cam1.distortion_model ||
      cam0.width != cam1.width || cam0.height != cam1.height ||
      cam0.width <= 0 || cam0.height <= 0) {
    throw std::invalid_argument("cam0 and cam1 differ in model or size");
  }
  // T_BS maps sensor to body: right camera -> left camera
  const Pose T_c0_c1 = cam0.T_BS.inverse() * cam1.T_BS;
  const Pose T_c1_c0 = T_c0_c1.inverse();
  const double baseline = T_c0_c1.translation().norm();
  if (baseline < 1e-3 || T_c0_c1.translation().x() <= 0.0) {
    throw std::invalid_argument("cam1 must sit to the right of cam0");
  }

  const cv::Size size(cam0.width, cam0.height);
  const cv::Mat K0 = K(cam0), K1 = K(cam1);
  // Already rectified: same intrinsics, no distortion, parallel cameras
  // displaced along x
  const bool aligned = (T_c0_c1.linear() - Mat3::Identity()).norm() < 1e-9 &&
                       std::abs(T_c0_c1.translation().y()) < 1e-9 &&
                       std::abs(T_c0_c1.translation().z()) < 1e-9;
  if (aligned && NoDistortion(cam0) && NoDistortion(cam1) &&
      cam0.intrinsics == cam1.intrinsics) {
    passthrough_ = true;
    camera_ = {cam0.intrinsics[0], cam0.intrinsics[1], cam0.intrinsics[2],
               cam0.intrinsics[3], baseline,           cam0.width,
               cam0.height};
    T_B_rect_ = cam0.T_BS;
    return;
  }

  const cv::Mat R_cv = ToCv(T_c1_c0.linear());
  const Vec3 t = T_c1_c0.translation();
  const cv::Mat t_cv = (cv::Mat_<double>(3, 1) << t.x(), t.y(), t.z());
  cv::Mat R1, R2, P1, P2, Q;
  if (fisheye) {
    cv::fisheye::stereoRectify(K0, D(cam0), K1, D(cam1), size, R_cv, t_cv, R1,
                               R2, P1, P2, Q, cv::CALIB_ZERO_DISPARITY, size,
                               0.0, 1.0);
    // OpenCV keeps nearly the whole fisheye view (TUM-VI: 153 deg across 512
    // px, a 62 px focal length), which leaves ~2 px of disparity at 3 m. Keep
    // the lenses' own focal length instead: full resolution at the centre,
    // the outer field cropped. fov_scale divides the new focal length.
    const double native = std::min({cam0.intrinsics[0], cam0.intrinsics[1],
                                    cam1.intrinsics[0], cam1.intrinsics[1]});
    const double opencv = P1.at<double>(0, 0);
    if (opencv < native) {
      cv::fisheye::stereoRectify(K0, D(cam0), K1, D(cam1), size, R_cv, t_cv, R1,
                                 R2, P1, P2, Q, cv::CALIB_ZERO_DISPARITY, size,
                                 0.0, opencv / native);
    }
    cv::fisheye::initUndistortRectifyMap(K0, D(cam0), R1, P1, size, CV_32FC1,
                                         map_lx_, map_ly_);
    cv::fisheye::initUndistortRectifyMap(K1, D(cam1), R2, P2, size, CV_32FC1,
                                         map_rx_, map_ry_);
  } else {
    cv::stereoRectify(K0, D(cam0), K1, D(cam1), size, R_cv, t_cv, R1, R2, P1,
                      P2, Q, cv::CALIB_ZERO_DISPARITY, 0.0, size);
    cv::initUndistortRectifyMap(K0, D(cam0), R1, P1, size, CV_32FC1, map_lx_,
                                map_ly_);
    cv::initUndistortRectifyMap(K1, D(cam1), R2, P2, size, CV_32FC1, map_rx_,
                                map_ry_);
  }
  camera_.fx = P1.at<double>(0, 0);
  camera_.fy = P1.at<double>(1, 1);
  camera_.cx = P1.at<double>(0, 2);
  camera_.cy = P1.at<double>(1, 2);
  camera_.baseline = -P2.at<double>(0, 3) / P2.at<double>(0, 0);
  camera_.width = cam0.width;
  camera_.height = cam0.height;
  camera_.Validate();
  // R1 rotates left-camera points into the rectified frame
  Mat3 R1e;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) R1e(r, c) = R1.at<double>(r, c);
  }
  Pose T_c0_rect = Pose::Identity();
  T_c0_rect.linear() = R1e.transpose();
  T_B_rect_ = Rigid(cam0.T_BS * T_c0_rect);
}

void StereoRectifier::Rectify(const cv::Mat& left, const cv::Mat& right,
                              cv::Mat& left_out, cv::Mat& right_out) const {
  if (passthrough_) {
    left_out = left;
    right_out = right;
    return;
  }
  cv::remap(left, left_out, map_lx_, map_ly_, cv::INTER_LINEAR);
  cv::remap(right, right_out, map_rx_, map_ry_, cv::INTER_LINEAR);
}

}  // namespace vio
