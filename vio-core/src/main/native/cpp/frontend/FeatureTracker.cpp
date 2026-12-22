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

// Adapted from Stereo_VO (twin_vo/src/frontend/feature_tracker.cpp),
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

#include "vio/frontend/FeatureTracker.h"

#include <algorithm>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace vio {

namespace {
constexpr float kMaxRoundTripError = 1.0f;  // px
constexpr int kBorder = 8;                  // px
constexpr int kMinSpacing = 10;             // px between features
const cv::Size kKltWindow(21, 21);
constexpr int kKltLevels = 3;
}  // namespace

void Features::Filter(const std::vector<bool>& keep) {
  size_t w = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    if (!keep[i]) continue;
    points[w] = points[i];
    ids[w] = ids[i];
    ++w;
  }
  points.resize(w);
  ids.resize(w);
}

FeatureTracker::FeatureTracker(int fast_threshold)
    : detector_(cv::FastFeatureDetector::create(fast_threshold, true)),
      klt_criteria_(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01) {
}

Features FeatureTracker::Track(const cv::Mat& prev_image, const cv::Mat& image,
                               const Features& previous,
                               std::vector<size_t>& source) const {
  Features tracked;
  source.clear();
  if (previous.points.empty()) return tracked;

  std::vector<cv::Point2f> forward, back;
  std::vector<uchar> ok_forward, ok_back;
  std::vector<float> err;
  cv::calcOpticalFlowPyrLK(prev_image, image, previous.points, forward,
                           ok_forward, err, kKltWindow, kKltLevels,
                           klt_criteria_);
  cv::calcOpticalFlowPyrLK(image, prev_image, forward, back, ok_back, err,
                           kKltWindow, kKltLevels, klt_criteria_);

  for (size_t i = 0; i < forward.size(); ++i) {
    if (!ok_forward[i] || !ok_back[i]) continue;
    if (cv::norm(back[i] - previous.points[i]) > kMaxRoundTripError) continue;
    const cv::Point2f& p = forward[i];
    if (p.x < kBorder || p.y < kBorder || p.x >= image.cols - kBorder ||
        p.y >= image.rows - kBorder) {
      continue;
    }
    tracked.points.push_back(p);
    tracked.ids.push_back(previous.ids[i]);
    source.push_back(i);
  }
  return tracked;
}

void FeatureTracker::TopUp(const cv::Mat& image, Features& features,
                           int max_features) {
  // Where new corners may go: not at the border, not next to an existing
  // feature. (Not cv::rectangle with thickness kBorder: a thick line is
  // centred on the edge, so it would mask only half the border, and Track()
  // drops the corners it lets through.)
  if (image.cols <= 2 * kBorder || image.rows <= 2 * kBorder) return;
  cv::Mat mask = cv::Mat::zeros(image.size(), CV_8UC1);
  mask(cv::Rect(kBorder, kBorder, image.cols - 2 * kBorder,
                image.rows - 2 * kBorder))
      .setTo(255);
  for (const auto& p : features.points) {
    cv::circle(mask, p, kMinSpacing, cv::Scalar(0), -1);
  }

  std::vector<cv::KeyPoint> corners;
  detector_->detect(image, corners, mask);
  std::sort(corners.begin(), corners.end(),
            [](const cv::KeyPoint& a, const cv::KeyPoint& b) {
              return a.response > b.response;
            });

  for (const auto& c : corners) {
    if (static_cast<int>(features.size()) >= max_features) break;
    const cv::Point pixel(cvRound(c.pt.x), cvRound(c.pt.y));
    if (mask.at<uchar>(pixel) == 0) continue;  // next to a corner just added
    features.points.push_back(c.pt);
    features.ids.push_back(next_id_++);
    cv::circle(mask, pixel, kMinSpacing, cv::Scalar(0), -1);
  }
}

}  // namespace vio
