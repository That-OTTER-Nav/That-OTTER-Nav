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

#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include "vio/frontend/StereoMatcher.h"
#include "vio/frontend/XFeat.h"
#include "vio/fusion/Fusion.h"
#include "vio/math/Se3.h"
#include "vio/motion/PnpMotion.h"

namespace vio {

// Remembers places, so that coming back to one corrects the drift since.
//
// A few times a second it takes ORB features from the left image. Where no
// remembered view is near, it stores them with their stereo depth and the
// current pose (a keyframe). Where an older one is near, it matches against
// it, and PnP gives an absolute pose for the filter, as an AprilTag would.
//
// This is a light stand-in for ORB-SLAM3's place recognition and loop closing:
// candidates come from the pose estimate rather than from appearance, so it
// cannot find a place again once drift exceeds search_m, and past keyframes
// are never corrected.
class KeyframeMap {
 public:
  struct Options {
    int features = 500;
    double period_s = 0.25;     // between runs
    double spacing_m = 0.5;     // store a view farther than this from all
    double spacing_deg = 20.0;  // others, or turned more than this
    double min_age_s = 5.0;     // only match keyframes at least this old
    double search_m = 3.0;
    double search_deg = 45.0;
    int max_candidates = 3;
    // Only match a view if the way here from it was at least this many times
    // the distance to it: driving straight on is no return, and says more
    // about the stereo calibration than about drift. 0: any view. Views
    // closer than spacing_m always count.
    double min_detour = 3.0;
    int min_inliers = 25;
    size_t max_keyframes = 500;
    // Uncertainty of a keyframe's own pose, added to each measurement
    double keyframe_sigma_m = 0.03;
    double keyframe_sigma_rad = 0.01;
  };

  // With `xfeat`, its corners and descriptors instead of ORB's
  KeyframeMap(const StereoCamera& camera, const Options& options,
              std::shared_ptr<XFeat> xfeat = nullptr);

  // Rectified images. T_world_cam is the filter's camera pose now. Returns the
  // camera pose measured against a keyframe; its covariance is a right
  // perturbation in the camera frame.
  std::optional<PoseMeasurement> Process(int64_t timestamp_ns,
                                         const cv::Mat& left,
                                         const cv::Mat& right,
                                         StereoMatcher& matcher,
                                         const Pose& T_world_cam);

  // Process in three parts, so that the slow one can run on another thread:
  //   if (auto job = map.Plan(...)) {
  //     auto found = map.Run(*job, ...);    the slow part
  //     if (found.view) map.Add(...);
  //   }
  // One Run at a time. The others may be called meanwhile, from one thread.
  struct Keyframe {
    int64_t timestamp_ns;
    Pose T_world_cam;
    double path_m = 0.0;  // the way up to it
    cv::Mat descriptors;
    std::vector<cv::Point3f> points;
    std::vector<Mat3> covariances;
  };
  struct Job {
    int64_t timestamp_ns = 0;
    double path_m = 0.0;
    // Older views near this one, nearest first
    std::vector<std::shared_ptr<const Keyframe>> candidates;
    bool store = false;  // no view is this close yet
  };
  struct Found {
    std::optional<PoseMeasurement> measurement;
    // To remember, once its pose is filled in
    std::optional<Keyframe> view;
  };
  // Nothing: not due yet, or nothing to gain here
  std::optional<Job> Plan(int64_t timestamp_ns, const Pose& T_world_cam);
  Found Run(const Job& job, const cv::Mat& left, const cv::Mat& right,
            StereoMatcher& matcher);
  void Add(Keyframe view, const Pose& T_world_cam);

  // Forget everything: the world frame moved
  void Clear() { keyframes_.clear(); }
  size_t size() const { return keyframes_.size(); }

 private:
  StereoCamera camera_;
  Options options_;
  PnpMotion pnp_;
  cv::Ptr<cv::ORB> orb_;
  cv::BFMatcher matcher_;
  std::shared_ptr<XFeat> xfeat_;
  std::vector<std::shared_ptr<const Keyframe>> keyframes_;
  int64_t last_ns_ = 0;
  Vec3 last_at_ = Vec3::Zero();
  double path_m_ = 0.0;
  bool ran_ = false;
};

}  // namespace vio
