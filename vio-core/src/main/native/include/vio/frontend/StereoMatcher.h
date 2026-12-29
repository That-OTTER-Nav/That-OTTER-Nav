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

// Adapted from Stereo_VO (twin_vo/include/twin_vo/frontend/stereo_matcher.hpp),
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

#pragma once

#include <cstddef>
#include <limits>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "vio/StereoConfig.h"

namespace vio {

// By how much disparities are off, all over the image: what small errors in the
// stereo calibration do along the rows (DisparityCalibrator).
struct DisparityError {
  // px in the middle. From the angle between the cameras (yaw), or an image
  // center; either grows toward the edges, a center only as far as the lens
  // distorts.
  double offset = 0.0;
  // px over one focal length to the right: from the ratio of the focal lengths
  double slope = 0.0;

  // The two's shapes, at a column of the left image
  static Eigen::Vector2d Shape(const StereoCamera& camera, double left_u) {
    const double x = (left_u - camera.cx) / camera.fx;
    return {1.0 + x * x, x};
  }
  double At(const StereoCamera& camera, double left_u) const {
    return Shape(camera, left_u).dot(Eigen::Vector2d(offset, slope));
  }
};

// Where each left-image feature was found in the right image, and the 3D
// point that gives.
struct StereoMatches {
  std::vector<float> right_u;           // column in the right image; NaN = none
  std::vector<cv::Point3f> points_cam;  // left optical frame (m); z = 0: none

  DisparityError disparity_error;  // already taken off

  bool HasDepth(size_t i) const { return points_cam[i].z > 0.0f; }
};

// Learns how far the right camera has turned from its calibration, in pitch
// and roll, from the vertical offset of stereo matches. Yaw is left alone:
// it changes disparities (depth) and hardly moves a match off its row, so the
// matches cannot tell it from depth.
class EpipolarCalibrator {
 public:
  explicit EpipolarCalibrator(const StereoCamera& camera) : camera_(camera) {}

  // Where the right pixel would be with the camera as calibrated
  cv::Point2f Correct(const cv::Point2f& right) const;
  // Matches from one frame: rows may be off by up to kMaxOffset px
  void Update(const std::vector<cv::Point2f>& left,
              const std::vector<cv::Point2f>& right);
  double pitch() const { return pitch_; }  // rad
  double roll() const { return roll_; }

  static constexpr float kMaxOffset = 12.0f;

 private:
  StereoCamera camera_;
  double pitch_ = 0.0, roll_ = 0.0;
  Eigen::Matrix2d H_ = Eigen::Matrix2d::Zero();
  Eigen::Vector2d b_ = Eigen::Vector2d::Zero();
  bool started_ = false;
};

// Depth from a rectified stereo pair.
//
// In a rectified pair a point appears on the same row in both images, shifted
// left in the right image by the disparity d. Its depth is z = fx * baseline /
// d: the baseline is what gives metric scale. Each feature is searched for
// with KLT starting at the same pixel, then tracked back to the left image as
// a check.
class StereoMatcher {
 public:
  StereoMatcher(const StereoCamera& camera, double max_depth);

  StereoMatcher(const StereoCamera& camera, const VoConfig& config);

  // Images may be pyramids from cv::buildOpticalFlowPyramid. With
  // stereo_rescue, features without a match are searched for along the row,
  // unless at least `enough` others have one.
  StereoMatches Match(cv::InputArray left, cv::InputArray right,
                      const std::vector<cv::Point2f>& points,
                      size_t enough = std::numeric_limits<size_t>::max());

  const EpipolarCalibrator& calibrator() const { return calibrator_; }

  // Taken off every disparity from now on (DisparityCalibrator). It is
  // already off StereoMatches::right_u.
  void SetDisparityError(const DisparityError& e) { error_ = e; }
  const DisparityError& disparityError() const { return error_; }

 private:
  StereoCamera camera_;
  double max_depth_;
  cv::TermCriteria klt_criteria_;
  cv::Size klt_window_{21, 21};
  int klt_levels_ = 3;
  float max_row_diff_ = 1.5f;
  bool autocal_ = false;
  bool patch_flow_ = false;
  bool rescue_ = false;
  float max_round_trip_ = 1.0f;  // px
  EpipolarCalibrator calibrator_;
  DisparityError error_;
};

}  // namespace vio
