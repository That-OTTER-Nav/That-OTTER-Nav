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

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/LU>
#include <opencv2/video/tracking.hpp>

#include "vio/frontend/PatchFlow.h"

namespace vio {

namespace {
constexpr float kMinDisparity = 1.0f;    // px
constexpr float kMaxDisparity = 250.0f;  // px
}  // namespace

StereoMatcher::StereoMatcher(const StereoCamera& camera, double max_depth)
    : camera_(camera),
      max_depth_(max_depth),
      klt_criteria_(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01),
      calibrator_(camera) {}

StereoMatcher::StereoMatcher(const StereoCamera& camera, const VoConfig& config)
    : StereoMatcher(camera, config.max_depth) {
  klt_window_ = cv::Size(config.klt_window, config.klt_window);
  klt_levels_ = config.stereo_levels;
  max_row_diff_ = static_cast<float>(config.max_row_diff);
  autocal_ = config.stereo_autocal;
  patch_flow_ = config.patch_flow;
  rescue_ = config.stereo_rescue;
  if (patch_flow_) {
    max_round_trip_ = static_cast<float>(config.patch_round_trip_px);
  }
}

cv::Point2f EpipolarCalibrator::Correct(const cv::Point2f& right) const {
  // A small turn w about x (pitch) and z (roll) moves the image point (u, v)
  // by w_x (uv, 1 + v^2) + w_z (-v, u)
  const double u = (right.x - camera_.cx) / camera_.fx;
  const double v = (right.y - camera_.cy) / camera_.fy;
  return {
      static_cast<float>(right.x + camera_.fx * (pitch_ * u * v - roll_ * v)),
      static_cast<float>(right.y +
                         camera_.fy * (pitch_ * (1.0 + v * v) + roll_ * u))};
}

void EpipolarCalibrator::Update(const std::vector<cv::Point2f>& left,
                                const std::vector<cv::Point2f>& right) {
  constexpr size_t kMinMatches = 20;
  constexpr double kForget = 0.998;     // about 500 frames of memory
  constexpr double kPriorSigma = 0.02;  // rad
  constexpr double kNoise = 0.3;        // px
  if (left.size() < kMinMatches) return;
  const Eigen::Matrix2d prior =
      Eigen::Matrix2d::Identity() / (kPriorSigma * kPriorSigma);
  if (!started_) {
    // Start the robust fit at the median offset, not at zero
    std::vector<float> dv(left.size());
    for (size_t i = 0; i < dv.size(); ++i) dv[i] = left[i].y - right[i].y;
    std::nth_element(dv.begin(), dv.begin() + dv.size() / 2, dv.end());
    pitch_ = dv[dv.size() / 2] / camera_.fy;
  }
  const int rounds = started_ ? 1 : 10;
  const Eigen::Matrix2d H0 = kForget * H_;
  const Eigen::Vector2d b0 = kForget * b_;
  for (int round = 0; round < rounds; ++round) {
    H_ = H0;
    b_ = b0;
    for (size_t i = 0; i < left.size(); ++i) {
      const double u = (right[i].x - camera_.cx) / camera_.fx;
      const double v = (right[i].y - camera_.cy) / camera_.fy;
      const Eigen::Vector2d J(camera_.fy * (1.0 + v * v), camera_.fy * u);
      const double dv = left[i].y - right[i].y;
      const double e = (dv - J.x() * pitch_ - J.y() * roll_) / kNoise;
      const double w = 1.0 / ((1.0 + e * e) * kNoise * kNoise);
      H_ += w * J * J.transpose();
      b_ += w * J * dv;
    }
    const Eigen::Vector2d x = (H_ + prior).inverse() * b_;
    pitch_ = x.x();
    roll_ = x.y();
  }
  started_ = true;
}

StereoMatches StereoMatcher::Match(cv::InputArray left, cv::InputArray right,
                                   const std::vector<cv::Point2f>& points,
                                   size_t enough) {
  const size_t n = points.size();
  StereoMatches m;
  m.right_u.assign(n, std::numeric_limits<float>::quiet_NaN());
  m.points_cam.assign(n, cv::Point3f(0.0f, 0.0f, 0.0f));
  m.disparity_error = error_;
  if (n == 0) return m;

  // Left -> right, starting at the same pixel, then back as a check
  std::vector<cv::Point2f> in_right = points, back;
  std::vector<uchar> ok, ok_back;
  // Start the way back from where the search ended, moved by the offset it
  // began with, not from the known answer: the check has to be able to fail
  const auto undo = [](const std::vector<cv::Point2f>& start,
                       const std::vector<cv::Point2f>& to,
                       std::vector<cv::Point2f>& returned) {
    for (size_t i = 0; i < to.size(); ++i) returned[i] += to[i] - start[i];
  };
  const auto search =
      [&](const std::vector<cv::Point2f>& from, std::vector<cv::Point2f>& to,
          std::vector<cv::Point2f>& returned, std::vector<uchar>& found,
          std::vector<uchar>& found_back, bool strict) {
        std::vector<float> err;
        const std::vector<cv::Point2f> start = to;
        returned = from;
        if (patch_flow_) {
          PatchFlow(left, right, from, to, found, klt_levels_);
          if (strict) undo(start, to, returned);
          PatchFlow(right, left, to, returned, found_back, klt_levels_);
        } else {
          cv::calcOpticalFlowPyrLK(left, right, from, to, found, err,
                                   klt_window_, klt_levels_, klt_criteria_,
                                   cv::OPTFLOW_USE_INITIAL_FLOW);
          if (strict) undo(start, to, returned);
          cv::calcOpticalFlowPyrLK(right, left, to, returned, found_back, err,
                                   klt_window_, klt_levels_, klt_criteria_,
                                   cv::OPTFLOW_USE_INITIAL_FLOW);
        }
      };
  search(points, in_right, back, ok, ok_back, patch_flow_);

  if (rescue_) {
    std::vector<size_t> missed;
    std::vector<cv::Point2f> from;
    for (size_t i = 0; i < n; ++i) {
      if (ok[i] && ok_back[i] && points[i].x - in_right[i].x >= kMinDisparity &&
          cv::norm(back[i] - points[i]) <= max_round_trip_) {
        continue;
      }
      missed.push_back(i);
      from.push_back(points[i]);
    }
    if (!missed.empty() && n - missed.size() < enough) {
      std::vector<cv::Point2f> to = ScanRows(left, right, from, kMaxDisparity);
      std::vector<cv::Point2f> returned;
      std::vector<uchar> found, found_back;
      search(from, to, returned, found, found_back, true);
      for (size_t k = 0; k < missed.size(); ++k) {
        in_right[missed[k]] = to[k];
        back[missed[k]] = returned[k];
        ok[missed[k]] = found[k];
        ok_back[missed[k]] = found_back[k];
      }
    }
  }

  if (autocal_) {
    std::vector<cv::Point2f> l, r;
    for (size_t i = 0; i < n; ++i) {
      const cv::Point2f d = points[i] - in_right[i];
      if (ok[i] && ok_back[i] && d.x >= kMinDisparity && d.x <= kMaxDisparity &&
          std::abs(d.y) <= EpipolarCalibrator::kMaxOffset &&
          cv::norm(back[i] - points[i]) <= max_round_trip_) {
        l.push_back(points[i]);
        r.push_back(in_right[i]);
      }
    }
    calibrator_.Update(l, r);
    for (auto& p : in_right) p = calibrator_.Correct(p);
  }
  // A smaller disparity: the right pixel moves right
  for (size_t i = 0; i < n; ++i) {
    in_right[i].x += static_cast<float>(error_.At(camera_, points[i].x));
  }

  for (size_t i = 0; i < n; ++i) {
    if (!ok[i] || !ok_back[i]) continue;
    const float disparity = points[i].x - in_right[i].x;
    if (std::abs(in_right[i].y - points[i].y) > max_row_diff_) continue;
    if (disparity < kMinDisparity || disparity > kMaxDisparity) continue;
    if (cv::norm(back[i] - points[i]) > max_round_trip_) continue;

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
