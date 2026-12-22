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

// Adapted from Stereo_VO (twin_vo/src/stereo_odometry.cpp),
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

#include "vio/StereoOdometry.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace vio {

namespace {
using Clock = std::chrono::steady_clock;

double MillisecondsSince(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}

// A constant-velocity guess is much less certain than a measured motion
constexpr double kConstantVelocityInflation = 100.0;

// With bundle adjustment on, PnP uses its own inlier threshold: BA refines
// the motion, so PnP keeps more tracks for it (Stereo_VO: 2 px).
VoConfig PnpConfig(const VoConfig& vo) {
  VoConfig out = vo;
  if (vo.bundle_adjustment) out.ransac_px = vo.ba_ransac_px;
  return out;
}
}  // namespace

StereoOdometry::StereoOdometry(const StereoConfig& config)
    : config_(config),
      tracker_(config.vo.fast_threshold),
      matcher_(config.camera, config.vo.max_depth),
      pnp_(config.camera, PnpConfig(config.vo)) {
  config_.camera.Validate();
  config_.vo.Validate();
  if (config_.vo.bundle_adjustment) {
    ba_ = std::make_unique<SlidingWindowBA>(config_.camera, config_.vo);
  }
}

void StereoOdometry::Reset() {
  frame_count_ = 0;
  pose_ = Pose::Identity();
  pose_covariance_ = Mat6::Zero();
  motion_ = Pose::Identity();
  prev_left_.release();
  prev_features_ = Features{};
  prev_stereo_ = StereoMatches{};
  if (ba_) {
    ba_ = std::make_unique<SlidingWindowBA>(config_.camera, config_.vo);
  }
}

VoFrame StereoOdometry::Process(int64_t timestamp_ns, const cv::Mat& left,
                                const cv::Mat& right) {
  if (left.empty() || right.empty() || left.size() != right.size()) {
    throw std::invalid_argument(
        "StereoOdometry::Process: empty or mismatched images");
  }
  const auto t_start = Clock::now();
  VoFrame out;
  out.timestamp_ns = timestamp_ns;
  Features features;
  const Pose pose_prev = pose_;
  std::optional<Pose> ba_motion;  // the motion factor for bundle adjustment

  if (frame_count_ > 0) {
    out.first = false;
    // ---------- 1. track the features into the new image
    std::vector<size_t> source;
    features = tracker_.Track(prev_left_, left, prev_features_, source);
    out.tracked = static_cast<int>(features.size());
    if (features.size() >= 20) {
      std::vector<float> flow(features.size());
      for (size_t i = 0; i < features.size(); ++i) {
        const cv::Point2f d =
            features.points[i] - prev_features_.points[source[i]];
        flow[i] = std::hypot(d.x, d.y);
      }
      std::nth_element(flow.begin(), flow.begin() + flow.size() / 2,
                       flow.end());
      out.median_flow_px = flow[flow.size() / 2];
    }

    // ---------- 2. motion from the tracks that had depth in the last frame
    std::vector<cv::Point3f> prev_points;  // previous optical frame, metres
    std::vector<float> prev_disparity;
    std::vector<cv::Point2f> pixels;  // where they are now
    std::vector<size_t> feature_of;   // index into features
    for (size_t i = 0; i < features.size(); ++i) {
      const size_t s = source[i];
      if (!prev_stereo_.HasDepth(s)) continue;
      prev_points.push_back(prev_stereo_.points_cam[s]);
      prev_disparity.push_back(prev_features_.points[s].x -
                               prev_stereo_.right_u[s]);
      pixels.push_back(features.points[i]);
      feature_of.push_back(i);
    }
    out.with_depth = static_cast<int>(prev_points.size());

    Pose motion;
    Mat6 motion_cov;
    if (const auto estimate =
            pnp_.Estimate(prev_points, prev_disparity, pixels)) {
      motion = estimate->T_prev_curr;
      motion_cov = estimate->covariance;
      out.pnp_inliers = static_cast<int>(estimate->inliers.size());
      // Stop tracking the PnP outliers
      std::vector<bool> is_inlier(prev_points.size(), false);
      for (int i : estimate->inliers) is_inlier[i] = true;
      std::vector<bool> keep(features.size(), true);
      for (size_t j = 0; j < prev_points.size(); ++j) {
        if (!is_inlier[j]) keep[feature_of[j]] = false;
      }
      features.Filter(keep);
    } else {
      // Constant velocity: repeat the last measured motion
      out.pnp_failed = true;
      motion = motion_;
      motion_cov = motion_covariance_ * kConstantVelocityInflation;
    }

    // Snap back to a true rotation. In a run of PnP failures the
    // constant-velocity motion is fed back into itself and rounding error
    // grows about 2.4 times per frame (Stereo_VO, KITTI 01).
    motion = Rigid(motion);
    const Mat6 Ad_inv = Adjoint(motion.inverse());
    pose_covariance_ =
        Ad_inv * pose_covariance_ * Ad_inv.transpose() + motion_cov;
    pose_ = Rigid(pose_ * motion);
    if (!out.pnp_failed) {
      motion_ = motion;
      motion_covariance_ = motion_cov;
    }
    out.motion = motion;
    out.motion_covariance = motion_cov;
    ba_motion = motion;
  }

  // ---------- 3. new corners where tracks were lost, then depth for all
  if (static_cast<int>(features.size()) < config_.vo.features_min) {
    tracker_.TopUp(left, features, config_.vo.features_max);
  }
  StereoMatches stereo = matcher_.Match(left, right, features.points);

  // ---------- 4. refine with bundle adjustment
  if (ba_) {
    const auto t_ba = Clock::now();
    if (frame_count_ == 0) ba_->Reset(0, pose_);
    const WindowUpdate update =
        ba_->AddFrame(frame_count_, pose_, ba_motion, features, stereo);
    out.stereo_factors = update.stereo_factors;
    out.new_landmarks = update.new_landmarks;
    out.retired_landmarks = update.retired_landmarks;
    out.ba_error = update.error;
    if (IsFinite(update.pose)) {
      pose_ = Rigid(update.pose);
      pose_covariance_ = config_.vo.covariance_scale * update.covariance;
      if (frame_count_ > 0) {
        const Pose refined = Rigid(pose_prev.inverse() * pose_);
        out.motion = refined;
        // Like Stereo_VO, the constant-velocity model repeats the refined
        // motion, also after a PnP failure.
        motion_ = refined;
      }
    }
    out.ba_ms = MillisecondsSince(t_ba);
  }

  prev_left_ = left.clone();
  out.features = static_cast<int>(features.size());
  prev_features_ = std::move(features);
  prev_stereo_ = std::move(stereo);
  prev_timestamp_ns_ = timestamp_ns;
  ++frame_count_;

  out.pose = pose_;
  out.pose_covariance = pose_covariance_;
  out.total_ms = MillisecondsSince(t_start);
  return out;
}

}  // namespace vio
