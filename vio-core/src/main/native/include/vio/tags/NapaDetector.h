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

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

struct napa_detector;

namespace vio {

// NAPA's AprilTag detector (third_party/napa, Copyright (c) 2026 Zachary
// Wilson): it samples the image instead of thresholding all of it, so it takes
// about a hundredth of the AprilTag library's time. One per thread.
class NapaDetector {
 public:
  struct Tag {
    int id = -1;
    int hamming = 0;
    // As the AprilTag library's: the mean distance of the payload's white or
    // black cells from the threshold, the smaller of the two
    double decision_margin = 0.0;
    // In the AprilTag library's order (from the tag's bottom left, counter-
    // clockwise as printed), pixel centers at integers as in OpenCV
    std::array<cv::Point2d, 4> corners;
  };

  // The smallest tag it is sure to look for (px, side of the black square)
  static constexpr int kMinTagPx = 16;

  // family: "tag36h11" or "tag16h5"; throws for another
  explicit NapaDetector(const std::string& family, int max_hamming = 0);
  ~NapaDetector();

  NapaDetector(const NapaDetector&) = delete;
  NapaDetector& operator=(const NapaDetector&) = delete;

  // Tags in an 8-bit grayscale image; throws for another type
  std::vector<Tag> Detect(const cv::Mat& gray);

 private:
  struct Destroy {
    void operator()(napa_detector* d) const;
  };
  std::unique_ptr<napa_detector, Destroy> detector_;
  int max_hamming_;
};

}  // namespace vio
