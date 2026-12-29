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

#include <opencv2/core.hpp>

#include "vio/StereoConfig.h"
#include "vio/math/Se3.h"
#include "vio/replay/Euroc.h"

namespace vio {

// Two calibrated cameras (EuRoC/Kalibr sensor.yaml: pinhole with
// radial-tangential or equidistant distortion) to the rectified pair the VO
// expects: undistort-and-rectify maps, the shared intrinsics and baseline,
// and the pose of the rectified left camera in the body frame.
class StereoRectifier {
 public:
  // Throws std::invalid_argument for an unsupported model or a bad
  // calibration (no baseline, right camera not to the right).
  // max_width: a wider rectified pair is made this wide, in proportion (0: as
  // large as the camera's images; else at least kMinWidth).
  StereoRectifier(const EurocSensor& cam0, const EurocSensor& cam1,
                  int max_width = 0);

  static constexpr int kMinWidth = 160;

  const StereoCamera& camera() const { return camera_; }
  // Rectified left optical frame -> body
  const Pose& bodyFromRectifiedLeft() const { return T_B_rect_; }
  // True when the input is already rectified (maps skipped; only shrunk)
  bool passthrough() const { return passthrough_; }

  void Rectify(const cv::Mat& left, const cv::Mat& right, cv::Mat& left_out,
               cv::Mat& right_out) const;

 private:
  StereoCamera camera_;
  Pose T_B_rect_ = Pose::Identity();
  bool passthrough_ = false;
  int shrink_ = 1;  // the raw images are shrunk by this before the maps
  cv::Mat map_lx_, map_ly_, map_rx_, map_ry_;
};

}  // namespace vio
