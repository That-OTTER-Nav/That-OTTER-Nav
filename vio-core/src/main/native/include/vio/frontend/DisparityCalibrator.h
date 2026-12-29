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

#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "vio/StereoConfig.h"
#include "vio/frontend/FeatureTracker.h"
#include "vio/frontend/StereoMatcher.h"
#include "vio/math/Se3.h"

namespace vio {

// Learns what a stereo calibration leaves wrong in the disparities
// (DisparityError): a small error in the angle between the cameras (yaw), in an
// image center or in a focal length. The error in depth that follows grows with
// the distance: at 5 m, 0.03 deg is about 1 %.
//
// One stereo pair cannot show it, and neither can the match's row
// (EpipolarCalibrator). Two pairs taken some way apart can: the tracked points
// are a rigid scene, and only the right correction puts them all in one place
// in both. Each such pair of frames is a small bundle adjustment over the
// motion, the points and the error.
class DisparityCalibrator {
 public:
  struct Options {
    // What is known before the first frame: 0, or learned on earlier drives
    Eigen::Vector2d prior = Eigen::Vector2d::Zero();  // offset and slope, px
    Eigen::Vector2d prior_sigma = Eigen::Vector2d::Constant(0.7);
    // Two frames are compared once the camera has moved this far, or this
    // share of the tracks is lost
    double min_motion_m = 0.4;
    double min_shared = 0.5;
    int min_tracks = 30;
    double pixel_sigma = 0.4;
    // Tracks slip and matches are biased, in ways that repeat within a pair:
    // each pair counts as this much more uncertain than its noise says
    double inflation = 3.0;

    Eigen::Matrix2d PriorInformation() const;
  };

  explicit DisparityCalibrator(const StereoCamera& camera)
      : DisparityCalibrator(camera, Options{}) {}
  DisparityCalibrator(const StereoCamera& camera, const Options& options);

  // One frame: its features, their matches with no error taken off
  // (`right_u`), and the left camera's pose from VO. `broken`: the pose does
  // not follow from the last one.
  void Update(const Features& features, const std::vector<float>& right_u,
              const Pose& T_world_cam, bool broken);

  // To be taken off
  DisparityError error() const { return {error_.x(), error_.y()}; }
  Eigen::Vector2d sigma() const;  // of its offset and slope, px
  int pairs() const { return pairs_; }

  struct Sighting {
    double u, v, d;
  };
  // The error that two views of the same points agree on, as its information
  // and that times the error; false when they do not settle on one. T_ba: from
  // a to b.
  static bool Solve(const StereoCamera& camera, const Options& options,
                    const std::vector<Sighting>& a,
                    const std::vector<Sighting>& b, Pose T_ba,
                    const Eigen::Vector2d& start, Eigen::Vector2d* weighted,
                    Eigen::Matrix2d* information);

 private:
  StereoCamera camera_;
  Options options_;
  std::unordered_map<int, Sighting> reference_;
  Pose T_world_ref_ = Pose::Identity();
  Eigen::Vector2d error_;
  Eigen::Matrix2d information_ = Eigen::Matrix2d::Zero();
  Eigen::Vector2d weighted_ = Eigen::Vector2d::Zero();
  int pairs_ = 0;
};

}  // namespace vio
