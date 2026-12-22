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

// Adapted from Stereo_VO (twin_vo/src/frontend/stereo_matcher.cpp),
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

#include "vio/frontend/StereoMatcher.h"

#include <cmath>
#include <limits>
#include <vector>

#include <opencv2/video/tracking.hpp>

namespace vio {

namespace {
constexpr float kMaxRowDiff = 1.5f;         // px, images are rectified
constexpr float kMinDisparity = 1.0f;       // px
constexpr float kMaxDisparity = 250.0f;     // px
constexpr float kMaxRoundTripError = 1.0f;  // px
const cv::Size kKltWindow(21, 21);
constexpr int kKltLevels = 3;
}  // namespace

StereoMatcher::StereoMatcher(const StereoCamera& camera, double max_depth)
    : camera_(camera),
      max_depth_(max_depth),
      klt_criteria_(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01) {
}

StereoMatches StereoMatcher::Match(
    const cv::Mat& left, const cv::Mat& right,
    const std::vector<cv::Point2f>& points) const {
  const size_t n = points.size();
  StereoMatches m;
  m.right_u.assign(n, std::numeric_limits<float>::quiet_NaN());
  m.points_cam.assign(n, cv::Point3f(0.0f, 0.0f, 0.0f));
  if (n == 0) return m;

  // Left -> right, starting at the same pixel, then back as a check
  std::vector<cv::Point2f> in_right = points, back = points;
  std::vector<uchar> ok, ok_back;
  std::vector<float> err;
  cv::calcOpticalFlowPyrLK(left, right, points, in_right, ok, err, kKltWindow,
                           kKltLevels, klt_criteria_,
                           cv::OPTFLOW_USE_INITIAL_FLOW);
  cv::calcOpticalFlowPyrLK(right, left, in_right, back, ok_back, err,
                           kKltWindow, kKltLevels, klt_criteria_,
                           cv::OPTFLOW_USE_INITIAL_FLOW);

  for (size_t i = 0; i < n; ++i) {
    if (!ok[i] || !ok_back[i]) continue;
    const float disparity = points[i].x - in_right[i].x;
    if (std::abs(in_right[i].y - points[i].y) > kMaxRowDiff) continue;
    if (disparity < kMinDisparity || disparity > kMaxDisparity) continue;
    if (cv::norm(back[i] - points[i]) > kMaxRoundTripError) continue;

    const double z = camera_.fx * camera_.baseline / disparity;
    if (z > max_depth_) continue;

    // Back-project the left pixel to depth z
    m.right_u[i] = in_right[i].x;
    m.points_cam[i] = cv::Point3f(
        static_cast<float>((points[i].x - camera_.cx) * z / camera_.fx),
        static_cast<float>((points[i].y - camera_.cy) * z / camera_.fy),
        static_cast<float>(z));
  }
  return m;
}

}  // namespace vio
