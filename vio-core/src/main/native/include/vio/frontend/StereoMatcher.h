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
#include <vector>

#include <opencv2/core.hpp>

#include "vio/StereoConfig.h"

namespace vio {

// Where each left-image feature was found in the right image, and the 3D
// point that gives.
struct StereoMatches {
  std::vector<float> right_u;           // column in the right image; NaN = none
  std::vector<cv::Point3f> points_cam;  // left optical frame (m); z = 0: none

  bool HasDepth(size_t i) const { return points_cam[i].z > 0.0f; }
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

  StereoMatches Match(const cv::Mat& left, const cv::Mat& right,
                      const std::vector<cv::Point2f>& points) const;

 private:
  StereoCamera camera_;
  double max_depth_;
  cv::TermCriteria klt_criteria_;
};

}  // namespace vio
