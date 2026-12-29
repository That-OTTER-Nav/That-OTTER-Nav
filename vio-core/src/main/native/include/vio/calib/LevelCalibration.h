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
#include <deque>
#include <string>

#include "vio/Estimator.h"
#include "vio/math/Se3.h"

namespace vio {

struct LevelCalibration {
  // Good enough to use. If not, `problem` says what to do about it.
  bool ok = false;
  std::string problem;
  // The direction in the body (IMU) frame that points up when the robot stands
  // level: EstimatorOptions::level_up
  Vec3 up = Vec3::UnitZ();
  bool at_rest = false;  // from standing still, else from driving
  double seconds = 0.0;  // of standing or driving that went into it
  // How far the robot tilted meanwhile (rad, RMS). Not the error: a sloping
  // floor or a biased accelerometer does not show in it.
  double spread = 0.0;
};

// Which way is up on the robot, learned ahead of time so that VIO can start in
// motion: then the accelerometer shows the robot's own acceleration too.
//
// Takes the filter's own "up", in one of two ways:
//   - standing still on a level floor for kRest_s. The accelerometer shows
//     nothing but gravity then, so this is the quicker and surer one, and wins.
//   - driving on a level floor for kDrive_s: the mean, as a robot rocks about
//     level. Refused if it tilts too much, as when it is carried.
class LevelCalibrator {
 public:
  static constexpr double kRest_s = 3.0;
  static constexpr double kDrive_s = 20.0;
  static constexpr double kMaxTiltSigma = 0.02;  // the filter knows its tilt
  static constexpr double kMaxSpread = 0.0524;   // 3 deg

  // Mode b, every frame in turn
  void AddFrame(const EstimatorFrame& frame);
  void Add(int64_t stamp_ns, const Vec3& up, double tilt_sigma, bool at_rest);
  LevelCalibration Solve() const;
  // Of the way that is further along, 0 to 1
  double progress() const;

 private:
  struct Sample {
    int64_t stamp_ns;
    Vec3 up;
  };
  static LevelCalibration Mean(const std::deque<Sample>& samples);

  std::deque<Sample> rest_;   // since it last came to rest
  std::deque<Sample> drive_;  // the last kDrive_s, whatever it did
  LevelCalibration from_rest_;
};

}  // namespace vio
