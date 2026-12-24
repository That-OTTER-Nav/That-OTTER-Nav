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

// Adapted from Stereo_VO (twin_vo/include/twin_vo/motion/pnp_motion.hpp),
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

#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "vio/StereoConfig.h"
#include "vio/math/Se3.h"

namespace vio {

struct MotionEstimate {
  // Camera motion: the current camera pose in the previous camera frame
  // (optical frames)
  Pose T_prev_curr = Pose::Identity();
  // Its covariance, as a right perturbation T_prev_curr * Exp(delta):
  // [rotation (rad); translation (m)] in the current camera frame. From the
  // inliers' reprojection, with each stereo point's depth uncertainty.
  Mat6 covariance = Mat6::Identity();
  std::vector<int> inliers;  // indices into the input correspondences
};

// Camera motion from 3D-2D correspondences (Perspective-n-Point).
//
// The previous frame's stereo points are known in 3D, in metres; their pixels
// in the current image fix where the current camera must be. RANSAC rejects
// wrong tracks, then Levenberg-Marquardt refines the pose on the inliers.
class PnpMotion {
 public:
  PnpMotion(const StereoCamera& camera, const VoConfig& config);

  // prev_disparity[i] is point i's disparity in the previous frame (px), used
  // for its depth uncertainty. Empty if there are too few correspondences or
  // inliers.
  std::optional<MotionEstimate> Estimate(
      const std::vector<cv::Point3f>& prev_points_cam,
      const std::vector<float>& prev_disparity,
      const std::vector<cv::Point2f>& curr_pixels) const;

  // The same, with each point's 3x3 covariance (m^2, previous optical frame).
  // `predicted` is T_prev_curr from the IMU or constant velocity: robust_pose
  // starts there, and falls back to RANSAC when too few tracks agree with it.
  std::optional<MotionEstimate> Estimate(
      const std::vector<cv::Point3f>& prev_points_cam,
      const std::vector<Mat3>& point_covariances,
      const std::vector<cv::Point2f>& curr_pixels,
      const std::optional<Pose>& predicted) const;

  // Covariance of a stereo point (previous optical frame) from pixel noise of
  // sigma px on u, v (left) and u (right)
  static Mat3 PointCovariance(const StereoCamera& camera, const Vec3& point,
                              double disparity, double sigma);

 private:
  // Robust refinement on every track; false if it does not end with enough
  // inliers
  bool Refine(const std::vector<cv::Point3f>& points,
              const std::vector<Mat3>& covariances,
              const std::vector<cv::Point2f>& pixels, Pose& T_curr_prev,
              std::vector<int>& inliers) const;
  Mat6 Covariance(const std::vector<cv::Point3f>& prev_points,
                  const std::vector<Mat3>& point_covariances,
                  const std::vector<int>& inliers,
                  const Pose& T_curr_prev) const;

  StereoCamera camera_;
  cv::Mat camera_matrix_;
  int min_inliers_;
  double ransac_px_;
  double pixel_sigma_;
  bool robust_;
  double robust_sigma_;
};

}  // namespace vio
