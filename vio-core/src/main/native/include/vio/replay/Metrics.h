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
#include <string>
#include <vector>

#include "vio/math/Se3.h"

// Trajectory metrics as the evo tool and the TUM RGB-D benchmark define
// them: absolute trajectory error after a rigid (SE(3), no scale) Umeyama
// alignment, and relative pose error over a fixed time step.
namespace vio {

struct StampedPose {
  int64_t timestamp_ns = 0;
  Pose pose = Pose::Identity();
};
using Trajectory = std::vector<StampedPose>;

struct PosePair {
  Pose estimate, truth;
  int64_t timestamp_ns;
};

// Each estimate with the ground-truth pose nearest in time (within
// max_dt_ns; others dropped). Both trajectories in time order.
std::vector<PosePair> Associate(const Trajectory& estimate,
                                const Trajectory& truth,
                                int64_t max_dt_ns = 5'000'000);

// The rigid transform A minimising sum |truth_p - A * estimate_p|^2
// (Umeyama 1991, without scale)
Pose AlignUmeyama(const std::vector<PosePair>& pairs);

struct ErrorStats {
  double rmse = 0.0, mean = 0.0, median = 0.0, max = 0.0;
  int count = 0;
};
ErrorStats Stats(std::vector<double> values);

// Translation ATE (m) after alignment (align = false: as given)
ErrorStats AbsoluteTrajectoryError(const std::vector<PosePair>& pairs,
                                   bool align = true);

struct RelativeError {
  ErrorStats translation;      // m per step
  ErrorStats rotation;         // rad per step
  double drift_percent = 0.0;  // translation error / distance travelled
};
// RPE over pairs delta_s apart
RelativeError RelativePoseError(const std::vector<PosePair>& pairs,
                                double delta_s = 1.0);

// TUM format: "t tx ty tz qx qy qz qw", t in seconds
void WriteTum(const std::string& path, const Trajectory& trajectory);
Trajectory ReadTum(const std::string& path);

}  // namespace vio
