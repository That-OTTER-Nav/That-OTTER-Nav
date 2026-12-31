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
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/LU>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include "vio/frontend/PatchFlow.h"

namespace vio {

namespace {
using Clock = std::chrono::steady_clock;

double MillisecondsSince(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}

// A constant-velocity guess is much less certain than a measured motion
constexpr double kConstantVelocityInflation = 100.0;

// Matching twice in a frame costs time, so not on every frame of a poor scene
constexpr int kRefreshFrames = 10;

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
      tracker_(config.vo),
      matcher_(config.camera, config.vo),
      disparity_(
          config.camera,
          {.prior = {config.vo.disparity_offset, config.vo.disparity_slope},
           .prior_sigma = {config.vo.disparity_offset_sigma,
                           config.vo.disparity_slope_sigma}}),
      pnp_(config.camera, PnpConfig(config.vo)) {
  config_.camera.Validate();
  config_.vo.Validate();
  matcher_.SetDisparityError(
      {config_.vo.disparity_offset, config_.vo.disparity_slope});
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
  prev_pyramid_.clear();
  prev_x_ = {};
  landmarks_.clear();
  last_motion_measured_ = false;
  last_refresh_ = 0;
  if (ba_) {
    ba_ = std::make_unique<SlidingWindowBA>(config_.camera, config_.vo);
  }
}

std::vector<cv::Point2f> StereoOdometry::PredictPixels(
    const Pose& motion) const {
  const StereoCamera& cam = config_.camera;
  const Pose T_curr_prev = motion.inverse();
  std::vector<cv::Point2f> out = prev_features_.points;
  for (size_t i = 0; i < out.size(); ++i) {
    // Without a depth, only the rotation counts
    const bool depth = prev_stereo_.HasDepth(i);
    const cv::Point3f& q = prev_stereo_.points_cam[i];
    const Vec3 p =
        depth ? T_curr_prev * Vec3(q.x, q.y, q.z)
              : T_curr_prev.linear() * Vec3((out[i].x - cam.cx) / cam.fx,
                                            (out[i].y - cam.cy) / cam.fy, 1.0);
    if (p.z() < 0.05) continue;
    const cv::Point2f pixel(
        static_cast<float>(cam.fx * p.x() / p.z() + cam.cx),
        static_cast<float>(cam.fy * p.y() / p.z() + cam.cy));
    if (pixel.x < 0 || pixel.y < 0 || pixel.x >= cam.width ||
        pixel.y >= cam.height) {
      continue;
    }
    out[i] = pixel;
  }
  return out;
}

void StereoOdometry::UpdateLandmarks(const Features& features,
                                     const StereoMatches& stereo) {
  constexpr double kGate = 16.3;  // chi-square, 3 dof, p = 0.001
  std::unordered_map<int, Landmark> kept;
  kept.reserve(features.size());
  const Mat3 R = pose_.linear();
  for (size_t i = 0; i < features.size(); ++i) {
    const int id = features.ids[i];
    const auto found = landmarks_.find(id);
    Landmark m;
    if (found != landmarks_.end()) m = found->second;
    if (stereo.HasDepth(i)) {
      const cv::Point3f& q = stereo.points_cam[i];
      const Vec3 p(q.x, q.y, q.z);
      const Mat3 C =
          R *
          PnpMotion::PointCovariance(config_.camera, p,
                                     features.points[i].x - stereo.right_u[i],
                                     config_.vo.pixel_sigma) *
          R.transpose();
      const Vec3 world = pose_ * p;
      const Mat3 information = C.inverse();
      if (found != landmarks_.end()) {
        const Vec3 e = world - m.point;
        const Mat3 S = C + m.information.inverse();
        if (e.dot(S.inverse() * e) > kGate) m = Landmark{};  // start again
      }
      const Mat3 sum = m.information + information;
      m.point = sum.inverse() * (m.information * m.point + information * world);
      m.information = sum;
    } else if (found == landmarks_.end()) {
      continue;
    }
    kept.emplace(id, m);
  }
  landmarks_ = std::move(kept);
}

VoFrame StereoOdometry::Process(int64_t timestamp_ns, const cv::Mat& left_in,
                                const cv::Mat& right_in,
                                const std::optional<Pose>& predicted_motion) {
  if (left_in.empty() || right_in.empty() ||
      left_in.size() != right_in.size()) {
    throw std::invalid_argument(
        "StereoOdometry::Process: empty or mismatched images");
  }
  const auto t_start = Clock::now();
  cv::Mat left = left_in, right = right_in;
  if (config_.vo.clahe) {
    const auto clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    cv::Mat equalized;
    clahe->apply(left_in, equalized);
    left = equalized;
    cv::Mat equalized_right;
    clahe->apply(right_in, equalized_right);
    right = equalized_right;
  }
  const bool share = config_.vo.share_pyramids;
  std::vector<cv::Mat> left_pyramid, right_pyramid;
  if (share) {
    const cv::Size window(config_.vo.klt_window, config_.vo.klt_window);
    // PatchFlow takes its own derivatives, only where it needs them
    const bool derivatives = !config_.vo.patch_flow;
    cv::buildOpticalFlowPyramid(left, left_pyramid, window, 3, derivatives);
    cv::buildOpticalFlowPyramid(right, right_pyramid, window,
                                config_.vo.stereo_levels, derivatives);
  }
  // From the IMU, else constant velocity if the last motion was measured
  std::optional<Pose> prediction = predicted_motion;
  if (!prediction && last_motion_measured_) prediction = motion_;
  VoFrame out;
  out.timestamp_ns = timestamp_ns;
  Features features;
  const Pose pose_prev = pose_;
  std::optional<Pose> ba_motion;  // the motion factor for bundle adjustment

  if (frame_count_ > 0) {
    out.first = false;
    // ---------- 1. track the features into the new image
    std::vector<size_t> source;
    std::vector<cv::Point2f> expected;
    if (config_.vo.predict_flow && prediction) {
      expected = PredictPixels(*prediction);
    }
    features = share ? tracker_.Track(prev_pyramid_, left_pyramid, left.size(),
                                      prev_features_, expected, source)
                     : tracker_.Track(prev_left_, left, left.size(),
                                      prev_features_, expected, source);
    if (xfeat_ && share && config_.vo.patch_flow) {
      Recover(left, left_pyramid, &features, &source);
    }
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
    std::vector<Mat3> covariances;
    const Pose T_prev_world = pose_.inverse();
    std::vector<cv::Point2f> pixels;  // where they are now
    std::vector<size_t> feature_of;   // index into features
    for (size_t i = 0; i < features.size(); ++i) {
      const size_t s = source[i];
      const auto landmark = config_.vo.local_map
                                ? landmarks_.find(features.ids[i])
                                : landmarks_.end();
      if (landmark != landmarks_.end()) {
        const Vec3 p = T_prev_world * landmark->second.point;
        if (p.z() < 0.05) continue;
        prev_points.emplace_back(static_cast<float>(p.x()),
                                 static_cast<float>(p.y()),
                                 static_cast<float>(p.z()));
        covariances.push_back(T_prev_world.linear() *
                              landmark->second.information.inverse() *
                              T_prev_world.linear().transpose());
      } else {
        if (!prev_stereo_.HasDepth(s)) continue;
        const cv::Point3f& q = prev_stereo_.points_cam[s];
        prev_points.push_back(q);
        covariances.push_back(PnpMotion::PointCovariance(
            config_.camera, Vec3(q.x, q.y, q.z),
            prev_features_.points[s].x - prev_stereo_.right_u[s],
            config_.vo.pixel_sigma));
      }
      pixels.push_back(features.points[i]);
      feature_of.push_back(i);
    }
    out.with_depth = static_cast<int>(prev_points.size());

    Pose motion;
    Mat6 motion_cov;
    if (const auto estimate =
            pnp_.Estimate(prev_points, covariances, pixels, prediction)) {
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
      landmarks_.clear();  // they are not in the frame of a guessed pose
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
  const auto match = [&](size_t enough) {
    return share ? matcher_.Match(left_pyramid, right_pyramid, features.points,
                                  enough)
                 : matcher_.Match(left, right, features.points, enough);
  };
  constexpr size_t kAlways = std::numeric_limits<size_t>::max();
  const size_t few = 3 * static_cast<size_t>(config_.vo.pnp_min_inliers);
  StereoMatches stereo =
      match(frame_count_ % config_.vo.stereo_rescue_every == 0 ? kAlways : few);
  if (config_.vo.refresh_depthless &&
      frame_count_ - last_refresh_ >= kRefreshFrames) {
    std::vector<bool> has_depth(features.size());
    for (size_t i = 0; i < features.size(); ++i) {
      has_depth[i] = stereo.HasDepth(i);
    }
    if (std::count(has_depth.begin(), has_depth.end(), true) <
        3 * config_.vo.pnp_min_inliers) {
      features.Filter(has_depth);
      tracker_.TopUp(left, features, config_.vo.features_max);
      stereo = match(kAlways);
      last_refresh_ = frame_count_;
    }
  }
  if (config_.vo.local_map) UpdateLandmarks(features, stereo);

  if (config_.vo.disparity_autocal) {
    // As matched, before the present error was taken off
    std::vector<float> right_u = stereo.right_u;
    for (size_t i = 0; i < right_u.size(); ++i) {
      right_u[i] -= static_cast<float>(
          stereo.disparity_error.At(config_.camera, features.points[i].x));
    }
    disparity_.Update(features, right_u, pose_, out.first || out.pnp_failed);
    matcher_.SetDisparityError(disparity_.error());
  }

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

  last_motion_measured_ = !out.first && !out.pnp_failed;
  if (share) {
    prev_pyramid_ = std::move(left_pyramid);
  } else {
    prev_left_ = left.clone();
  }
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

void StereoOdometry::Recover(const cv::Mat& left,
                             const std::vector<cv::Mat>& left_pyramid,
                             Features* features, std::vector<size_t>* source) {
  constexpr int kReach = 18;            // cells to look at each way
  constexpr float kAlike = 0.75f;       // cosine
  constexpr int kPyramidLevels = 2;     // for what a cell leaves open
  constexpr float kBorder = 8.0f;       // px
  const size_t before = prev_features_.size();
  const size_t lost = before - source->size();
  if (lost == 0 || lost < config_.vo.xfeat_min_lost * before) {
    prev_x_ = {};
    return;
  }
  if (prev_x_.empty()) prev_x_ = xfeat_->Detect(prev_pyramid_[0], 0);
  XFeat::Result now = xfeat_->Detect(left, 0);
  if (prev_x_.empty() || now.empty()) {
    prev_x_ = std::move(now);
    return;
  }

  // The most alike cell near where each was
  std::vector<bool> have(before, false);
  for (const size_t s : *source) have[s] = true;
  std::vector<size_t> found;
  std::vector<cv::Point2f> from, to;
  for (size_t s = 0; s < before; ++s) {
    if (have[s]) continue;
    const cv::Point2f p = prev_features_.points[s];
    float d[XFeat::kSize];
    prev_x_.At(p, d);
    const auto alike = [&](int column, int row) {
      const float* q = now.Cell(column, row);
      return q ? XFeat::Alike(d, q) : -1.0f;
    };
    const int u0 = static_cast<int>(p.x / now.cell);
    const int v0 = static_cast<int>(p.y / now.cell);
    float best = kAlike;
    int u = -1, v = -1;
    for (int row = v0 - kReach; row <= v0 + kReach; ++row) {
      for (int column = u0 - kReach; column <= u0 + kReach; ++column) {
        if (const float a = alike(column, row); a > best) {
          best = a;
          u = column;
          v = row;
        }
      }
    }
    if (u < 0) continue;
    const auto peak = [&](float a, float b) {
      const float bend = a - 2 * best + b;
      return bend < 0 ? std::clamp(0.5f * (a - b) / bend, -0.5f, 0.5f) : 0.0f;
    };
    found.push_back(s);
    from.push_back(p);
    to.push_back(now.Pixel(u + peak(alike(u - 1, v), alike(u + 1, v)),
                           v + peak(alike(u, v - 1), alike(u, v + 1))));
  }
  prev_x_ = std::move(now);
  if (from.empty()) return;

  // To the pixel, there and back, as the tracker does
  const std::vector<cv::Point2f> guess = to;
  std::vector<cv::Point2f> back = from;
  std::vector<uchar> ok, ok_back;
  PatchFlow(prev_pyramid_, left_pyramid, from, to, ok, kPyramidLevels);
  for (size_t i = 0; i < to.size(); ++i) back[i] += to[i] - guess[i];
  PatchFlow(left_pyramid, prev_pyramid_, to, back, ok_back, kPyramidLevels);
  for (size_t i = 0; i < from.size(); ++i) {
    const cv::Point2f& p = to[i];
    if (!ok[i] || !ok_back[i] || p.x < kBorder || p.y < kBorder ||
        p.x >= left.cols - kBorder || p.y >= left.rows - kBorder ||
        cv::norm(back[i] - from[i]) > config_.vo.patch_round_trip_px) {
      continue;
    }
    features->points.push_back(p);
    features->ids.push_back(prev_features_.ids[found[i]]);
    source->push_back(found[i]);
  }
}

}  // namespace vio
