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

// Adapted from Stereo_VO (twin_vo/src/stereo_config.cpp),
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

#include "vio/StereoConfig.h"

#include <array>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include <wpi/json.h>

namespace vio {

cv::Mat StereoCamera::CameraMatrix() const {
  return (cv::Mat_<double>(3, 3) << fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0);
}

void StereoCamera::Validate() const {
  auto require = [](bool ok, const char* what) {
    if (!ok) throw std::invalid_argument(what);
  };
  require(fx > 0.0 && fy > 0.0 && cx > 0.0 && cy > 0.0,
          "camera needs fx, fy, cx and cy, all > 0");
  require(baseline > 0.0, "camera baseline must be > 0");
  require(width > 0 && height > 0, "camera width and height must be > 0");
}

void VoConfig::Validate() const {
  auto require = [](bool ok, const char* what) {
    if (!ok) throw std::invalid_argument(what);
  };
  require(max_depth > 0.0, "max_depth must be > 0");
  require(features_max > 0 && features_min >= 0 && features_min <= features_max,
          "need 0 <= features_min <= features_max, and features_max > 0");
  require(fast_threshold > 0, "fast_threshold must be > 0");
  require(pnp_min_inliers >= 4, "pnp_min_inliers must be >= 4");
  require(ransac_px > 0.0, "ransac_px must be > 0");
  require(pixel_sigma > 0.0, "pixel_sigma must be > 0");
  require(smoother_lag_frames >= 2, "smoother_lag_frames must be >= 2");
  require(max_stereo_factors > 0, "max_stereo_factors must be > 0");
  require(landmark_gate_px > 0.0, "landmark_gate_px must be > 0");
  require(ba_ransac_px > 0.0, "ba_ransac_px must be > 0");
  require(covariance_scale > 0.0, "covariance_scale must be > 0");
  require(max_row_diff > 0.0, "max_row_diff must be > 0");
  require(disparity_offset_sigma > 0.0, "disparity_offset_sigma must be > 0");
  require(disparity_slope_sigma > 0.0, "disparity_slope_sigma must be > 0");
  require(fast_threshold_low > 0 && fast_threshold_low <= fast_threshold,
          "need 0 < fast_threshold_low <= fast_threshold");
  require(robust_sigma_px > 0.0, "robust_sigma_px must be > 0");
  require(patch_round_trip_px > 0.0, "patch_round_trip_px must be > 0");
  require(grid_cell >= 10, "grid_cell must be >= 10");
  require(klt_window >= 5 && klt_window % 2 == 1,
          "klt_window must be odd and >= 5");
  require(stereo_levels >= 0 && stereo_levels <= 3,
          "stereo_levels must be 0 to 3");
  require(stereo_rescue_every >= 1, "stereo_rescue_every must be >= 1");
}

VoConfig VoConfig::StereoVo() {
  VoConfig c;
  c.features_min = 300;
  c.features_max = 700;
  c.stereo_autocal = false;
  c.grid_detection = false;
  c.local_map = false;
  c.share_pyramids = false;
  c.refresh_depthless = false;
  c.patch_flow = false;
  c.stereo_rescue = false;
  return c;
}

bool VoConfig::Set(const std::string& name, double value) {
  const std::pair<const char*, bool*> flags[] = {
      {"bundle_adjustment", &bundle_adjustment},
      {"stereo_autocal", &stereo_autocal},
      {"disparity_autocal", &disparity_autocal},
      {"grid_detection", &grid_detection},
      {"clahe", &clahe},
      {"predict_flow", &predict_flow},
      {"robust_pose", &robust_pose},
      {"local_map", &local_map},
      {"share_pyramids", &share_pyramids},
      {"refresh_depthless", &refresh_depthless},
      {"patch_flow", &patch_flow},
      {"stereo_rescue", &stereo_rescue},
  };
  const std::pair<const char*, int*> integers[] = {
      {"features_min", &features_min},
      {"features_max", &features_max},
      {"fast_threshold", &fast_threshold},
      {"fast_threshold_low", &fast_threshold_low},
      {"pnp_min_inliers", &pnp_min_inliers},
      {"smoother_lag_frames", &smoother_lag_frames},
      {"max_stereo_factors", &max_stereo_factors},
      {"klt_window", &klt_window},
      {"grid_cell", &grid_cell},
      {"stereo_levels", &stereo_levels},
      {"stereo_rescue_every", &stereo_rescue_every},
  };
  const std::pair<const char*, double*> numbers[] = {
      {"xfeat_min_lost", &xfeat_min_lost},
      {"max_depth", &max_depth},
      {"ransac_px", &ransac_px},
      {"pixel_sigma", &pixel_sigma},
      {"landmark_gate_px", &landmark_gate_px},
      {"ba_ransac_px", &ba_ransac_px},
      {"covariance_scale", &covariance_scale},
      {"max_row_diff", &max_row_diff},
      {"disparity_offset", &disparity_offset},
      {"disparity_offset_sigma", &disparity_offset_sigma},
      {"disparity_slope", &disparity_slope},
      {"disparity_slope_sigma", &disparity_slope_sigma},
      {"robust_sigma_px", &robust_sigma_px},
      {"patch_round_trip_px", &patch_round_trip_px},
  };
  for (const auto& [key, field] : flags) {
    if (name == key) return *field = value != 0.0, true;
  }
  for (const auto& [key, field] : integers) {
    if (name == key) return *field = static_cast<int>(value), true;
  }
  for (const auto& [key, field] : numbers) {
    if (name == key) return *field = value, true;
  }
  return false;
}

StereoConfig StereoConfig::Load(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot read stereo config " + path);
  StereoConfig c;
  try {
    const wpi::json j = wpi::json::parse(file);
    const wpi::json& cam = j.at("camera");
    c.camera.fx = cam.at("fx").get<double>();
    c.camera.fy = cam.at("fy").get<double>();
    c.camera.cx = cam.at("cx").get<double>();
    c.camera.cy = cam.at("cy").get<double>();
    c.camera.baseline = cam.at("baseline").get<double>();
    c.camera.width = cam.at("width").get<int>();
    c.camera.height = cam.at("height").get<int>();
    if (j.contains("vo")) {
      const wpi::json& vo = j.at("vo");
      // Unknown keys are ignored
      for (const auto& [key, value] : vo.items()) {
        if (value.is_boolean()) {
          c.vo.Set(key, value.get<bool>() ? 1.0 : 0.0);
        } else if (value.is_number()) {
          c.vo.Set(key, value.get<double>());
        } else if (VoConfig().Set(key, 0.0)) {
          throw std::runtime_error("vo." + key + " must be a number or bool");
        }
      }
    }
    c.camera.Validate();
    c.vo.Validate();
  } catch (const std::exception& e) {
    throw std::runtime_error(path + ": " + e.what());
  }
  return c;
}

void StereoConfig::ApplyKittiCalib(const std::string& calib_txt) {
  std::ifstream file(calib_txt);
  if (!file) throw std::runtime_error("cannot read " + calib_txt);
  std::array<double, 12> P0{}, P1{};
  bool has0 = false, has1 = false;
  std::string line;
  while (std::getline(file, line)) {
    const bool is0 = line.rfind("P0:", 0) == 0;
    const bool is1 = line.rfind("P1:", 0) == 0;
    if (!is0 && !is1) continue;
    std::istringstream values(line.substr(3));
    auto& P = is0 ? P0 : P1;
    bool ok = true;
    for (double& v : P) ok = ok && static_cast<bool>(values >> v);
    (is0 ? has0 : has1) = ok;
  }
  // P0 = [fx 0 cx 0; 0 fy cy 0; 0 0 1 0]; P1 is the same with -fx * baseline
  // in its first row
  if (!has0 || !has1 || P0[0] <= 0.0 || P0[5] <= 0.0 || P1[0] <= 0.0 ||
      P1[3] >= 0.0) {
    throw std::runtime_error(calib_txt +
                             ": needs P0 and P1 lines of 12 numbers, with "
                             "P1[0,3] < 0");
  }
  camera.fx = P0[0];
  camera.cx = P0[2];
  camera.fy = P0[5];
  camera.cy = P0[6];
  camera.baseline = -P1[3] / P1[0];
}

}  // namespace vio
