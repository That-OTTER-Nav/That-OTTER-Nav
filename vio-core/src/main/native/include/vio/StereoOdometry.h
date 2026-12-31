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

// Adapted from Stereo_VO (twin_vo/include/twin_vo/stereo_odometry.hpp),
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

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>

#include "vio/StereoConfig.h"
#include "vio/backend/SlidingWindowBA.h"
#include "vio/frontend/DisparityCalibrator.h"
#include "vio/frontend/FeatureTracker.h"
#include "vio/frontend/StereoMatcher.h"
#include "vio/frontend/XFeat.h"
#include "vio/math/Se3.h"
#include "vio/motion/PnpMotion.h"

namespace vio {

// What happened in one frame.
struct VoFrame {
  int64_t timestamp_ns = 0;
  // Left camera pose in the first left camera's frame (optical frames)
  Pose pose = Pose::Identity();
  // Covariance of pose (right perturbation), grows with distance travelled
  Mat6 pose_covariance = Mat6::Zero();
  // Motion since the previous frame (T_prev_curr) and its covariance (right
  // perturbation). Zero motion with zero covariance for the first frame.
  Pose motion = Pose::Identity();
  Mat6 motion_covariance = Mat6::Zero();
  bool first = true;
  bool pnp_failed = false;  // motion came from the constant-velocity model

  int tracked = 0;  // features tracked from the previous frame
  // Median image motion of the tracked features (px), -1 with fewer than 20
  // tracks. Near zero means the camera is still: it needs no stereo depth,
  // so it still works when everything in view is too close for stereo.
  double median_flow_px = -1.0;
  int with_depth = 0;  // ... with stereo depth in the previous frame
  int pnp_inliers = 0;
  int features = 0;  // after topping up
  // Bundle adjustment (VoConfig::bundle_adjustment)
  int stereo_factors = 0;
  int new_landmarks = 0;
  int retired_landmarks = 0;
  std::string ba_error;  // non-empty when the window restarted
  double ba_ms = 0.0;
  double total_ms = 0.0;
};

// Stereo visual odometry (fusion mode a, and the visual part of b and c).
// Per frame k:
//   1. FeatureTracker  follows the features of left image k-1 into image k
//   2. PnpMotion       3D points of frame k-1 + their pixels in frame k ->
//                      motion in metres, with its covariance
//   3. FeatureTracker  tops the features up; StereoMatcher finds them in the
//                      right image
//   4. SlidingWindowBA refines the pose over the last frames (optional:
//                      VoConfig::bundle_adjustment, needs GTSAM)
// Scale comes from the stereo baseline only.
//
// With bundle adjustment, `motion` is the refined relative motion; its
// covariance stays the PnP estimate's (the window's joint covariance is not
// extracted), and `pose_covariance` is the window's, times covariance_scale.
class StereoOdometry {
 public:
  explicit StereoOdometry(const StereoConfig& config);

  // Grayscale, rectified left and right images taken at the same time.
  // Throws std::invalid_argument for empty or mismatched images.
  // `predicted_motion` (T_prev_curr, optical frames) is where the IMU says the
  // camera went; without one, predict_flow and robust_pose assume constant
  // velocity.
  VoFrame Process(int64_t timestamp_ns, const cv::Mat& left,
                  const cv::Mat& right,
                  const std::optional<Pose>& predicted_motion = std::nullopt);

  // The last frame's features and their stereo points, for KeyframeMap
  const Features& features() const { return prev_features_; }
  const StereoMatches& matches() const { return prev_stereo_; }
  StereoMatcher& matcher() { return matcher_; }
  const DisparityCalibrator& disparityCalibrator() const { return disparity_; }

  void Reset();

  // Look for features that the tracker lost by their XFeat descriptors. They
  // are then placed on the image patches as tracked ones are, so this needs
  // share_pyramids and patch_flow. nullptr: no more.
  void RecoverWith(std::shared_ptr<XFeat> xfeat) {
    xfeat_ = std::move(xfeat);
    prev_x_ = {};
  }
  const Pose& pose() const { return pose_; }
  int frameCount() const { return frame_count_; }
  const StereoConfig& config() const { return config_; }

 private:
  // A tracked feature's 3D point (local_map), averaged over its sightings
  struct Landmark {
    Vec3 point = Vec3::Zero();  // in the frame of pose_
    Mat3 information = Mat3::Zero();
  };
  // Where the previous features should appear in the new image
  std::vector<cv::Point2f> PredictPixels(const Pose& motion) const;
  void UpdateLandmarks(const Features& features, const StereoMatches& stereo);

  StereoConfig config_;
  FeatureTracker tracker_;
  StereoMatcher matcher_;
  DisparityCalibrator disparity_;
  PnpMotion pnp_;
  std::unique_ptr<SlidingWindowBA> ba_;

  // Finds the previous image's features that the tracker lost, and adds them
  void Recover(const cv::Mat& left, const std::vector<cv::Mat>& left_pyramid,
               Features* features, std::vector<size_t>* source);
  std::shared_ptr<XFeat> xfeat_;
  XFeat::Result prev_x_;  // empty: not worked out for the previous image

  int frame_count_ = 0;
  Pose pose_ = Pose::Identity();
  Mat6 pose_covariance_ = Mat6::Zero();
  Pose motion_ = Pose::Identity();  // previous motion: constant-velocity model
  Mat6 motion_covariance_ = Mat6::Identity() * 1e-4;
  int64_t prev_timestamp_ns_ = 0;
  cv::Mat prev_left_;
  Features prev_features_;
  StereoMatches prev_stereo_;
  std::vector<cv::Mat> prev_pyramid_;            // share_pyramids
  std::unordered_map<int, Landmark> landmarks_;  // local_map, by track id
  bool last_motion_measured_ = false;
  int last_refresh_ = 0;  // frame_count_ of the last refresh_depthless
};

}  // namespace vio
