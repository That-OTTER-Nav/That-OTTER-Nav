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

#include "vio/frontend/PatchFlow.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <opencv2/imgproc.hpp>

namespace vio {

namespace {
constexpr int kSize = 52;
constexpr int kIterations = 5;
constexpr float kMargin = 2.0f;  // px, for sampling and gradients

using Patch = Eigen::Array<float, kSize, 1>;
using Jacobian = Eigen::Matrix<float, kSize, 3>;

// Every second pixel of a 15 x 15 square without its corners
struct Pattern {
  Patch x, y;
  Pattern() {
    int n = 0;
    for (int v = -7; v <= 7; v += 2) {
      for (int u = -7; u <= 7; u += 2) {
        if (std::abs(u) + std::abs(v) > 10) continue;
        x[n] = static_cast<float>(u);
        y[n] = static_cast<float>(v);
        ++n;
      }
    }
    CV_Assert(n == kSize);
  }
};
const Pattern kPattern;

// One level of a pyramid
std::vector<cv::Mat> Levels(cv::InputArray image, int levels) {
  std::vector<cv::Mat> out;
  if (image.isMatVector()) {
    std::vector<cv::Mat> all;
    image.getMatVector(all);
    // Derivatives, if any, follow each level
    const size_t step = all.size() > 1 && all[1].channels() == 2 ? 2 : 1;
    for (size_t i = 0; i < all.size(); i += step) out.push_back(all[i]);
    if (static_cast<int>(out.size()) > levels + 1) out.resize(levels + 1);
  } else {
    out.push_back(image.getMat());
    for (int l = 0; l < levels; ++l) {
      cv::Mat half;
      cv::pyrDown(out.back(), half);
      out.push_back(half);
    }
  }
  return out;
}

// Bilinear samples at (x, y); false if any is too near the border
bool Sample(const cv::Mat& image, const Patch& x, const Patch& y, Patch& value,
            Patch* gx = nullptr, Patch* gy = nullptr) {
  if (!(x.minCoeff() >= kMargin && y.minCoeff() >= kMargin &&
        x.maxCoeff() < image.cols - 1 - kMargin &&
        y.maxCoeff() < image.rows - 1 - kMargin)) {
    return false;  // also when not finite
  }
  const auto step = static_cast<std::ptrdiff_t>(image.step[0]);
  for (int i = 0; i < kSize; ++i) {
    const int u = static_cast<int>(x[i]);
    const int v = static_cast<int>(y[i]);
    const float a = x[i] - u;
    const float b = y[i] - v;
    const uchar* p = image.data + v * step + u;
    const float w00 = (1 - a) * (1 - b), w01 = a * (1 - b);
    const float w10 = (1 - a) * b, w11 = a * b;
    const auto at = [&](const uchar* q) {
      return w00 * q[0] + w01 * q[1] + w10 * q[step] + w11 * q[step + 1];
    };
    value[i] = at(p);
    if (gx) {
      (*gx)[i] = 0.5f * (at(p + 1) - at(p - 1));
      (*gy)[i] = 0.5f * (at(p + step) - at(p - step));
    }
  }
  return true;
}

// Refine (x, y, angle) at one level. False if the patch cannot be compared.
bool Align(const cv::Mat& from, const cv::Mat& to, const cv::Point2f& centre,
           float& x, float& y, float& angle) {
  Patch t, gx, gy;
  if (!Sample(from, kPattern.x + centre.x, kPattern.y + centre.y, t, &gx,
              &gy)) {
    return false;
  }
  const float mean = t.mean();
  if (mean < 1.0f) return false;
  // Shift along x, shift along y, turn
  Jacobian J;
  J.col(0) = gx;
  J.col(1) = gy;
  J.col(2) = gy * kPattern.x - gx * kPattern.y;
  // The derivative of t / mean(t)
  t /= mean;
  for (int c = 0; c < 3; ++c) {
    const float g = J.col(c).mean();
    J.col(c) = (J.col(c).array() - t * g) / mean;
  }
  const Eigen::Matrix3f H = J.transpose() * J;
  const Eigen::LDLT<Eigen::Matrix3f> solver(H);
  if (solver.info() != Eigen::Success ||
      !(solver.vectorD().minCoeff() > 1e-6f)) {
    return false;
  }

  for (int k = 0; k < kIterations; ++k) {
    const float c = std::cos(angle), s = std::sin(angle);
    Patch value;
    if (!Sample(to, c * kPattern.x - s * kPattern.y + x,
                s * kPattern.x + c * kPattern.y + y, value)) {
      return false;
    }
    const float m = value.mean();
    if (m < 1.0f) return false;
    const Eigen::Vector3f step =
        -solver.solve(J.transpose() * (value / m - t).matrix());
    x += c * step.x() - s * step.y();
    y += s * step.x() + c * step.y();
    angle += step.z();
    if (step.head<2>().squaredNorm() < 1e-4f) break;
  }
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(angle);
}
}  // namespace

void PatchFlow(cv::InputArray from_image, cv::InputArray to_image,
               const std::vector<cv::Point2f>& from,
               std::vector<cv::Point2f>& to, std::vector<uchar>& ok,
               int levels) {
  CV_Assert(to.size() == from.size());
  ok.assign(from.size(), 0);
  if (from.empty()) return;
  const std::vector<cv::Mat> a = Levels(from_image, levels);
  const std::vector<cv::Mat> b = Levels(to_image, levels);
  CV_Assert(a.size() == b.size() && a[0].type() == CV_8UC1 &&
            b[0].type() == CV_8UC1);
  cv::parallel_for_(
      cv::Range(0, static_cast<int>(from.size())), [&](const cv::Range& range) {
        for (int i = range.start; i < range.end; ++i) {
          float x = to[i].x, y = to[i].y, angle = 0.0f;
          bool good = false;
          for (int l = static_cast<int>(a.size()) - 1; l >= 0; --l) {
            const float scale = 1.0f / static_cast<float>(1 << l);
            float lx = x * scale, ly = y * scale, la = angle;
            good = Align(a[l], b[l], from[i] * scale, lx, ly, la);
            // A coarse level may fail near the border: go on from where it
            // started. The full image may not.
            if (good) {
              x = lx / scale;
              y = ly / scale;
              angle = la;
            }
          }
          if (!good) continue;
          to[i] = cv::Point2f(x, y);
          ok[i] = 1;
        }
      });
}

std::vector<cv::Point2f> ScanRows(cv::InputArray left, cv::InputArray right,
                                  const std::vector<cv::Point2f>& points,
                                  float max_disparity) {
  constexpr int kLevel = 2;
  constexpr float kScale = 1 << kLevel;
  std::vector<cv::Point2f> out = points;
  if (points.empty()) return out;
  const cv::Mat a = Levels(left, kLevel).back();
  const cv::Mat b = Levels(right, kLevel).back();
  const auto read = [](const cv::Mat& image, int u, int v, Patch& patch) {
    for (int i = 0; i < kSize; ++i) {
      patch[i] = image.ptr<uchar>(
          v +
          static_cast<int>(kPattern.y[i]))[u + static_cast<int>(kPattern.x[i])];
    }
    const float mean = patch.mean();
    if (mean < 1.0f) return false;
    patch /= mean;
    return true;
  };
  cv::parallel_for_(
      cv::Range(0, static_cast<int>(points.size())),
      [&](const cv::Range& range) {
        for (int i = range.start; i < range.end; ++i) {
          const int u = cvRound(points[i].x / kScale);
          const int v = cvRound(points[i].y / kScale);
          Patch t, s;
          if (u < 7 || v < 7 || u >= a.cols - 7 || v >= a.rows - 7 ||
              !read(a, u, v, t)) {
            continue;
          }
          const int last = std::max(7, u - cvFloor(max_disparity / kScale));
          float best = std::numeric_limits<float>::max();
          int best_u = u;
          for (int c = u; c >= last; --c) {
            if (!read(b, c, v, s)) continue;
            const float cost = (s - t).square().sum();
            if (cost < best) {
              best = cost;
              best_u = c;
            }
          }
          out[i].x = points[i].x - kScale * static_cast<float>(u - best_u);
        }
      });
  return out;
}

}  // namespace vio
