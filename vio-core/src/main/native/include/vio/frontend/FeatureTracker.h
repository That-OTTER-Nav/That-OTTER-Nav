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

// Adapted from Stereo_VO
// (twin_vo/include/twin_vo/frontend/feature_tracker.hpp),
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
#include <opencv2/features2d.hpp>

#include "vio/StereoConfig.h"

namespace vio {

// Features in one image. Each has a track id that stays the same while it is
// tracked.
struct Features {
  std::vector<cv::Point2f> points;
  std::vector<int> ids;

  size_t size() const { return points.size(); }
  // Keep only the features where keep[i] is true, in order
  void Filter(const std::vector<bool>& keep);
};

// Follows corners from one image to the next.
//
//   Track():  Lucas-Kanade optical flow (KLT) from the previous image to the
//             current one, then back again. A feature whose round trip does
//             not land within 1 px of where it started is dropped, as are
//             features near the border.
//   TopUp():  when too few features remain, add FAST corners, strongest
//             first, at least 10 px from existing ones.
class FeatureTracker {
 public:
  explicit FeatureTracker(int fast_threshold = 20);
  explicit FeatureTracker(const VoConfig& config);

  // Track `previous` features from prev_image into image. source[i] is the
  // index in `previous` of returned feature i.
  // Images may be pyramids from cv::buildOpticalFlowPyramid; `size` is the
  // full image's. `predicted`, when not empty, holds where each previous
  // feature is expected in `image`.
  Features Track(cv::InputArray prev_image, cv::InputArray image, cv::Size size,
                 const Features& previous,
                 const std::vector<cv::Point2f>& predicted,
                 std::vector<size_t>& source) const;
  Features Track(const cv::Mat& prev_image, const cv::Mat& image,
                 const Features& previous, std::vector<size_t>& source) const {
    return Track(prev_image, image, image.size(), previous, {}, source);
  }

  // Add new corners with fresh ids until `features` holds max_features.
  void TopUp(const cv::Mat& image, Features& features, int max_features);

 private:
  cv::Ptr<cv::FastFeatureDetector> detector_;
  cv::TermCriteria klt_criteria_;
  cv::Size klt_window_{21, 21};
  bool grid_ = false;
  int grid_cell_ = 60;
  bool patch_flow_ = false;
  float max_round_trip_ = 1.0f;  // px
  int fast_threshold_ = 20;
  int next_id_ = 0;
};

}  // namespace vio
