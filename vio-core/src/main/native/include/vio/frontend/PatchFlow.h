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

#include <vector>

#include <opencv2/core.hpp>

namespace vio {

// Sparse optical flow in the manner of Basalt (Usenko et al., "Visual-Inertial
// Mapping with Non-Linear Factor Recovery", RA-L 2020, section IV-A), written
// from the paper:
//
//   - each patch is 52 pixels, and may turn as well as shift;
//   - each patch is divided by its own mean brightness, so exposure or gain
//     differences between the images cancel;
//   - the derivatives come from the first image (inverse compositional), so
//     they are computed once and an iteration only samples the second image.
//
// Takes the place of cv::calcOpticalFlowPyrLK, which compares a 441-pixel
// window over up to 30 iterations.
//
// Images are 8-bit, or pyramids from cv::buildOpticalFlowPyramid with at least
// `levels` levels above the full image. `to` holds where to start looking and
// receives the result; ok[i] is 0 where the patch left the image or has too
// little texture.
void PatchFlow(cv::InputArray from_image, cv::InputArray to_image,
               const std::vector<cv::Point2f>& from,
               std::vector<cv::Point2f>& to, std::vector<uchar>& ok,
               int levels);

// Where a stereo search should start: for each left point, the column of the
// right image (same row) whose patch looks most alike, at a quarter of the
// size, over disparities from 0 to max_disparity. Optical flow alone reaches
// disparities of about 60 px, and misses anything nearer than that. A point
// too close to the border keeps its own position.
std::vector<cv::Point2f> ScanRows(cv::InputArray left, cv::InputArray right,
                                  const std::vector<cv::Point2f>& points,
                                  float max_disparity);

}  // namespace vio
