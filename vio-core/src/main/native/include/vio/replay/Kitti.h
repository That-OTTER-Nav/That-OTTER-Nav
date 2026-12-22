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

#include <string>
#include <vector>

#include "vio/StereoConfig.h"
#include "vio/replay/Metrics.h"
#include "vio/replay/Replay.h"

namespace vio {

// A KITTI odometry sequence, dataset/sequences/NN: image_0 (left) and image_1
// (right) grayscale PNGs, already rectified; calib.txt; times.txt. Ground
// truth, where KITTI publishes it (00-10), is dataset/poses/NN.txt: the left
// camera's pose in the first left camera's frame, which is also vio-core's
// VO frame. KITTI data is CC BY-NC-SA 3.0: benchmarks only.
struct KittiSequence {
  std::string dir;
  StereoCamera camera;
  std::vector<int64_t> timestamps_ns;
  Trajectory ground_truth;  // empty when the sequence has none

  // Throws std::runtime_error when the layout or calibration is incomplete
  static KittiSequence Load(const std::string& sequence_dir);
  static bool IsKitti(const std::string& dir);

  std::string LeftPath(size_t k) const;
  std::string RightPath(size_t k) const;
};

// KittiDrift (vio/replay/Replay.h) of an estimate against the truth, both
// one pose per frame
KittiDrift KittiSegmentError(const std::vector<Pose>& estimate,
                             const std::vector<Pose>& truth);

// Mode a (VO only; KITTI odometry has no IMU) over a KITTI sequence. Fills
// result.kitti and, with ground truth, ATE and RPE as RunReplay does.
ReplayResult RunKittiReplay(const KittiSequence& sequence,
                            const ReplayOptions& options);

}  // namespace vio
