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

// The same camera with a smaller image. Pixel centres are at whole numbers, so
// the image begins at -0.5.
void Resize(StereoCamera* c, int width) {
  if (width <= 0 || width >= c->width) return;
  const int height =
      std::max(1, static_cast<int>(std::lround(static_cast<double>(c->height) *
                                               width / c->width)));
  const double sx = static_cast<double>(width) / c->width;
  const double sy = static_cast<double>(height) / c->height;
  c->fx *= sx;
  c->fy *= sy;
  c->cx = (c->cx + 0.5) * sx - 0.5;
  c->cy = (c->cy + 0.5) * sy - 0.5;
  c->width = width;
  c->height = height;
}

// Each n x n block of pixels to one, without what is left over at the end
cv::Mat Shrink(const cv::Mat& image, int n) {
  const cv::Size out(image.cols / n, image.rows / n);
  cv::Mat small;
  cv::resize(image(cv::Rect(0, 0, n * out.width, n * out.height)), small, out,
             0, 0, cv::INTER_AREA);
  return small;
}

}  // namespace

StereoRectifier::StereoRectifier(const EurocSensor& cam0,
                                 const EurocSensor& cam1, int max_width) {
  if (max_width != 0 && max_width < kMinWidth) {
    throw std::invalid_argument("images must stay at least " +
                                std::to_string(kMinWidth) + " pixels wide");
  }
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
    Resize(&camera_, max_width);
    T_B_rect_ = cam0.T_BS;
    return;
  }

  const cv::Mat R_cv = ToCv(T_c1_c0.linear());
  const Vec3 t = T_c1_c0.translation();
  const cv::Mat t_cv = (cv::Mat_<double>(3, 1) << t.x(), t.y(), t.z());
  cv::Mat R1, R2, P1, P2, Q;
  // The shared camera, and its matrix for the maps
  cv::Size out = size;
  cv::Mat K_out;
  const auto set_camera = [&] {
    camera_ = {P1.at<double>(0, 0),
               P1.at<double>(1, 1),
               P1.at<double>(0, 2),
               P1.at<double>(1, 2),
               -P2.at<double>(0, 3) / P2.at<double>(0, 0),
               size.width,
               size.height};
    // Straight to the small size, in one step
    Resize(&camera_, max_width);
    camera_.Validate();
    out = cv::Size(camera_.width, camera_.height);
    K_out = camera_.CameraMatrix();
  };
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
    set_camera();
    cv::fisheye::initUndistortRectifyMap(K0, D(cam0), R1, K_out, out, CV_32FC1,
                                         map_lx_, map_ly_);
    cv::fisheye::initUndistortRectifyMap(K1, D(cam1), R2, K_out, out, CV_32FC1,
                                         map_rx_, map_ry_);
  } else {
    cv::stereoRectify(K0, D(cam0), K1, D(cam1), size, R_cv, t_cv, R1, R2, P1,
                      P2, Q, cv::CALIB_ZERO_DISPARITY, 0.0, size);
    set_camera();
    cv::initUndistortRectifyMap(K0, D(cam0), R1, K_out, out, CV_32FC1, map_lx_,
                                map_ly_);
    cv::initUndistortRectifyMap(K1, D(cam1), R2, K_out, out, CV_32FC1, map_rx_,
                                map_ry_);
  }
  // Bilinear interpolation looks at two pixels each way. Where the output skips
  // more than that, average blocks of the raw image first, against aliasing.
  shrink_ = std::max(1, (size.width + 2 * out.width - 1) / (2 * out.width));
  if (shrink_ > 1) {
    for (cv::Mat* m : {&map_lx_, &map_ly_, &map_rx_, &map_ry_}) {
      *m = (*m + 0.5) / shrink_ - 0.5;
    }
  }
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
  if (passthrough_ && camera_.width < left.cols) {
    const cv::Size out(camera_.width, camera_.height);
    cv::resize(left, left_out, out, 0, 0, cv::INTER_AREA);
    cv::resize(right, right_out, out, 0, 0, cv::INTER_AREA);
    return;
  }
  if (passthrough_) {
    left_out = left;
    right_out = right;
    return;
  }
  if (shrink_ > 1) {
    cv::remap(Shrink(left, shrink_), left_out, map_lx_, map_ly_,
              cv::INTER_LINEAR);
    cv::remap(Shrink(right, shrink_), right_out, map_rx_, map_ry_,
              cv::INTER_LINEAR);
    return;
  }
  cv::remap(left, left_out, map_lx_, map_ly_, cv::INTER_LINEAR);
  cv::remap(right, right_out, map_rx_, map_ry_, cv::INTER_LINEAR);
}

}  // namespace vio
