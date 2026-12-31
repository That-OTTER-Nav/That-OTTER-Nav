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

// Adapted from Stereo_VO (twin_vo/include/twin_vo/stereo_config.hpp),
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

#include <string>

#include <opencv2/core.hpp>

namespace vio {

// A rectified stereo pair: both images share these intrinsics, and the right
// camera sits `baseline` metres along the left camera's +x (optical frame).
// StereoRectifier turns two calibrated cameras into this.
struct StereoCamera {
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  double baseline = 0.0;  // metres
  int width = 0, height = 0;

  cv::Mat CameraMatrix() const;  // 3x3, CV_64F
  // Throws std::invalid_argument when a value is missing or out of range
  void Validate() const;
};

// Tuning of the visual odometry front end and motion estimate. Defaults are the
// ablation study's "balanced" stack (devTools/bench/ABLATION.md); StereoVo()
// has the original's. config/*.json files override them.
struct VoConfig {
  double max_depth = 80.0;  // metres; farther stereo points are not used
  int features_min = 150;   // detect new corners below this many tracks
  int features_max = 300;
  int fast_threshold = 20;
  int pnp_min_inliers = 30;
  double ransac_px = 0.5;    // PnP inlier threshold. Stereo_VO: 0.5 px without
                             // bundle adjustment drifts 1.73 % on KITTI 00
                             // against 2.38 % at 2 px.
  double pixel_sigma = 1.0;  // feature position noise (px), for covariance

  // Sliding-window bundle adjustment (vio/backend/SlidingWindowBA.h). Needs a
  // build with GTSAM (HaveBundleAdjustment()); off by default until the
  // EuRoC/KITTI baselines settle the defaults.
  bool bundle_adjustment = false;
  int smoother_lag_frames = 10;   // window length
  int max_stereo_factors = 150;   // stereo observations added per frame
  double landmark_gate_px = 5.0;  // retire a landmark whose estimate projects
                                  // farther than this from a new sighting
                                  // (uL, uR, v together)
  double ba_ransac_px = 2.0;      // PnP inlier threshold with BA on: BA
                                  // refines, so PnP keeps more tracks
  double covariance_scale = 1.0;  // multiplies the BA pose covariance: BA
                                  // alone is overconfident

  // Options measured by the ablation study (devTools/bench/ABLATION.md). Each
  // is independent; the ones worth their cost are on. Several follow ideas in
  // the ORB-SLAM3 paper (Campos et al., 2021); none of its code is used.
  //
  // Learn a small pitch and roll of the right camera from the matches
  // themselves (EpipolarCalibrator): a bumped camera bracket otherwise puts
  // the matches outside max_row_diff
  bool stereo_autocal = true;
  // Learn what the disparities are off by, from errors in the cameras' yaw,
  // image centers and focal lengths, by comparing views (DisparityCalibrator)
  bool disparity_autocal = false;
  // That error (DisparityError) as known at the start, and how well: from an
  // earlier drive, in px of the images VO gets. Without disparity_autocal it
  // stays as it is.
  double disparity_offset = 0.0;
  double disparity_offset_sigma = 0.7;
  double disparity_slope = 0.0;
  double disparity_slope_sigma = 0.7;
  double max_row_diff = 1.5;  // px a stereo match may be off its row
  // Spread new corners over a grid, and accept corners down to
  // fast_threshold_low in cells that have none at fast_threshold
  bool grid_detection = true;
  int fast_threshold_low = 7;
  bool clahe = false;  // local contrast equalization of both images
  // Start the optical flow where the predicted motion (IMU, or constant
  // velocity without one) puts each feature
  bool predict_flow = false;
  // Refine the motion on all tracks with a robust, depth-weighted cost
  // instead of on RANSAC's inliers. From a good prediction, RANSAC is skipped
  bool robust_pose = false;
  double robust_sigma_px = 0.5;  // pixel noise assumed by robust_pose
  // Keep a 3D point per track, averaged over all its stereo sightings, and
  // measure the motion against those instead of the last frame's points
  bool local_map = true;
  // Build each image's pyramid once per frame (same result, less work)
  bool share_pyramids = true;
  // When fewer than 3 x pnp_min_inliers features have depth, replace those
  // without. Otherwise a camera at rest can keep features_min useless tracks,
  // never look for new corners, and lose its motion (EuRoC MH_01).
  bool refresh_depthless = true;
  // Track with PatchFlow (Basalt's method) instead of OpenCV's KLT
  bool patch_flow = true;
  double patch_round_trip_px = 0.5;  // there and back, at most this far off
  // Search again along the row for features the stereo search missed: finds
  // near objects, whose disparity is beyond the reach of optical flow
  bool stereo_rescue = true;
  // but only every so many frames, and whenever fewer than 3 x pnp_min_inliers
  // features have a match. In between, such a feature is tracked by the depth
  // it had (local_map), and one that never had any waits for its first.
  int stereo_rescue_every = 5;
  // With XFeat (StereoOdometry::RecoverWith): look for lost features where at
  // least this share of them was lost
  double xfeat_min_lost = 0.0;
  int grid_cell = 60;     // px, for grid_detection
  int klt_window = 21;    // px, optical flow patch (odd)
  int stereo_levels = 3;  // pyramid levels for the left-right search, 0 to 3

  // Stereo_VO's KITTI settings, with every option above off: the baseline of
  // the ablation study, and what KITTI replays use
  static VoConfig StereoVo();

  // Set a field by its JSON name (bools: 0 or 1). False if there is none.
  bool Set(const std::string& name, double value);

  // Throws std::invalid_argument when a value is out of range
  void Validate() const;
};

struct StereoConfig {
  StereoCamera camera;
  VoConfig vo;

  // Reads a JSON file: {"camera": {"fx", "fy", "cx", "cy", "baseline",
  // "width", "height"}, "vo": {...VoConfig fields, all optional}}. Throws
  // std::runtime_error if it cannot be read or is invalid.
  static StereoConfig Load(const std::string& path);

  // Replace the intrinsics and baseline with a KITTI odometry calib.txt's
  // rectified projection matrices P0 (left) and P1 (right). KITTI recorded
  // with three calibrations (sequences 00-02, 03, 04-21), so each sequence
  // must use its own. Throws std::runtime_error without usable P0 and P1.
  void ApplyKittiCalib(const std::string& calib_txt);
};

}  // namespace vio
