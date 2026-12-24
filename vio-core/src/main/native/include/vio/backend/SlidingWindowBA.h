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
// (twin_vo/include/twin_vo/backend/sliding_window_ba.hpp),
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

#include <memory>
#include <optional>
#include <string>

#include "vio/StereoConfig.h"
#include "vio/frontend/FeatureTracker.h"
#include "vio/frontend/StereoMatcher.h"
#include "vio/math/Se3.h"

namespace vio {

// True when vio-core was built with GTSAM (VIO_HAVE_GTSAM), which the bundle
// adjustment needs. See vio-core/third_party/build_gtsam.sh.
bool HaveBundleAdjustment();

struct WindowUpdate {
  Pose pose = Pose::Identity();    // refined pose of the newest frame
  Mat6 covariance = Mat6::Zero();  // its covariance (right perturbation,
                                   // [rot; trans]), anchor's included
  int stereo_factors = 0;          // observations added
  int new_landmarks = 0;
  int retired_landmarks = 0;  // landmarks that disagreed with a new sighting
  std::string error;          // non-empty if the window had to be restarted
};

// Sliding-window bundle adjustment over the last smoother_lag_frames frames
// (GTSAM IncrementalFixedLagSmoother). Variables: left camera poses (optical
// frame, in the first camera's frame) and 3D landmarks. Factors: stereo
// reprojections (uL, uR, v) with a Huber loss, and a weak between-factor for
// each frame's motion estimate. A track becomes a landmark at its second
// stereo sighting.
class SlidingWindowBA {
 public:
  // Throws std::runtime_error when vio-core was built without GTSAM.
  SlidingWindowBA(const StereoCamera& camera, const VoConfig& config);
  ~SlidingWindowBA();
  SlidingWindowBA(const SlidingWindowBA&) = delete;
  SlidingWindowBA& operator=(const SlidingWindowBA&) = delete;

  // Start a new window at `frame` with `pose` held by a tight prior.
  // `covariance` is the pose's uncertainty from before the window.
  void Reset(int frame, const Pose& pose,
             const std::optional<Mat6>& covariance = std::nullopt);

  // Frame k: `predicted` is its pose from the motion estimate, `motion`
  // T_{k-1,k} (none for the window's first frame). `features` and `stereo`
  // are frame k's tracks and their right-image matches.
  WindowUpdate AddFrame(int k, const Pose& predicted,
                        const std::optional<Pose>& motion,
                        const Features& features, const StereoMatches& stereo);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace vio
