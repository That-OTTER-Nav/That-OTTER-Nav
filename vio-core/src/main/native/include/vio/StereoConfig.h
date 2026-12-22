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

// Tuning of the visual odometry front end and motion estimate. Defaults are
// Stereo_VO's KITTI values; config/*.json files override them.
struct VoConfig {
  double max_depth = 80.0;  // metres; farther stereo points are not used
  int features_min = 300;   // detect new corners below this many tracks
  int features_max = 700;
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
