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

#include "vio/tags/NapaDetector.h"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include "napa_core.h"

namespace vio {

void NapaDetector::Destroy::operator()(napa_detector* d) const {
  napa_destroy(d);
}

NapaDetector::NapaDetector(const std::string& family, int max_hamming)
    : detector_(napa_create_family(family.c_str())),
      max_hamming_(std::clamp(max_hamming, 0, 3)) {
  if (!detector_) throw std::runtime_error("NAPA has no tag family " + family);
}

NapaDetector::~NapaDetector() = default;

std::vector<NapaDetector::Tag> NapaDetector::Detect(const cv::Mat& gray) {
  if (gray.type() != CV_8UC1) {
    throw std::runtime_error("tag detection needs an 8-bit grayscale image");
  }
  napa_params params{};
  params.min_tag_px = kMinTagPx;
  params.max_hamming = max_hamming_;
  // The defaults of NAPA's own Python wrapper
  params.min_contrast = 20;
  params.min_border_cells = NAPA_DEFAULT_MIN_BORDER_CELLS;
  params.sharpening_x100 = 25;
  params.split_touching = 2;
  std::vector<napa_detection> found(64);
  int n = 0;
  for (;;) {
    n = napa_detect(detector_.get(), gray.data, gray.cols, gray.rows,
                    static_cast<int>(gray.step[0]), &params, found.data(),
                    static_cast<int>(found.size()));
    if (n < static_cast<int>(found.size()) || found.size() >= 1024) break;
    found.resize(1024);  // a full buffer may have dropped some
  }
  if (n < 0) {
    throw std::runtime_error("NAPA refused the image: status " +
                             std::to_string(n));
  }
  std::vector<Tag> tags(n);
  for (int i = 0; i < n; ++i) {
    tags[i].id = found[i].id;
    tags[i].hamming = found[i].hamming;
    tags[i].decision_margin = found[i].decision_margin;
    // OpenCV's order starts at the top left and goes the other way around
    constexpr int kFrom[4] = {1, 0, 3, 2};
    for (int k = 0; k < 4; ++k) {
      const double* c = found[i].corners + 2 * kFrom[k];
      tags[i].corners[k] = {c[0], c[1]};
    }
  }
  return tags;
}

}  // namespace vio
