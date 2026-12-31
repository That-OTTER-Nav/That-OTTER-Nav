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

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace vio {

// XFeat (Potje et al., CVPR 2024; https://github.com/verlab/accelerated_features,
// Apache-2.0): corners and descriptors from a small neural network, which knows
// a place again where image patches no longer look alike. It runs on the NPU of
// an RK3588 or RK3588S (third_party/rcdl), in about 14 ms.
class XFeat {
 public:
  static constexpr int kWidth = 640, kHeight = 480;  // the network's image
  static constexpr int kCell = 8;   // of its pixels: a descriptor for each cell
  static constexpr int kSize = 64;  // numbers in a descriptor
  static constexpr int kAllCores = -1;  // of the NPU

  struct Result {
    std::vector<cv::Point2f> points;  // corners, best first
    cv::Mat descriptors;              // a unit row for each, CV_32F
    cv::Mat dense;                    // a unit row for each cell, CV_32F
    int columns = 0, rows = 0;        // cells
    float cell = kCell;               // their size in pixels of the image

    bool empty() const { return dense.empty(); }
    // The descriptor at any pixel
    void At(const cv::Point2f& p, float* out) const;
    // The descriptor of a cell; nullptr outside the image
    const float* Cell(int column, int row) const {
      return column < 0 || row < 0 || column >= columns || row >= rows
                 ? nullptr
                 : dense.ptr<float>(row * columns + column);
    }
    // The middle of a cell, or of a place between cells
    cv::Point2f Pixel(float column, float row) const {
      return {(column + 0.5f) * cell - 0.5f, (row + 0.5f) * cell - 0.5f};
    }
  };

  // `model`: the network compiled for the NPU (models/xfeat.rnpu). Any other
  // file: results worked out beforehand, for replays on other computers
  // (devTools/xfeat). Images it lacks are added to <model>.missing and have no
  // result. `core`: 0 to 2, of the NPU, or kAllCores for the shortest wait.
  // Throws std::runtime_error, with a message for the user, where it cannot run.
  explicit XFeat(const std::string& model, int core = 0);
  ~XFeat();

  // An 8-bit gray image of any size; larger ones are shrunk to fit. Empty
  // where the network failed: see problem(). max_points 0: the cells alone.
  // One call at a time.
  Result Detect(const cv::Mat& image, int max_points);

  // How alike two descriptors are: the cosine
  static float Alike(const float* a, const float* b) {
    // In lanes, for the compiler to do side by side
    constexpr int kLanes = 16;
    float sums[kLanes] = {};
    for (int i = 0; i < kSize; i += kLanes) {
      for (int k = 0; k < kLanes; ++k) sums[k] += a[i + k] * b[i + k];
    }
    float sum = 0;
    for (const float s : sums) sum += s;
    return sum;
  }

  // Why it has stopped; empty while it works. From any thread.
  std::string problem() const;

  // What the network's three outputs mean, for an image of rows x cols within
  // its 480 x 640. Channel by channel: 64 x 60 x 80, 65 x 60 x 80, 60 x 80.
  static Result Decode(const float* features, const float* keypoints,
                       const float* reliability, int rows, int cols,
                       int max_points);

 private:
  struct Backend;
  struct Npu;
  struct Recorded;
  std::unique_ptr<Backend> backend_;
  int failures_ = 0;  // in a row
  mutable std::mutex mutex_;
  std::string problem_;
};

// Pairs (row of a, row of b) that are each other's best match, at least this
// alike (cosine)
std::vector<cv::Point> MutualMatches(const cv::Mat& a, const cv::Mat& b,
                                     float min_cosine = 0.82f);

}  // namespace vio
