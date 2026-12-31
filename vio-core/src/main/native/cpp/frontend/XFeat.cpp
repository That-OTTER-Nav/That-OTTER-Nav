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
#include "vio/frontend/XFeat.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>

#if defined(__linux__) && defined(__aarch64__)
#define VIO_HAVE_RKNPU
#include <npu/cpu_ops.h>
#include <rcdl/npu/device.h>
#include <rcdl/npu/model.h>
#include <rcdl/npu/program.h>
#endif

namespace vio {

namespace {
constexpr int kColumns = XFeat::kWidth / XFeat::kCell;
constexpr int kRows = XFeat::kHeight / XFeat::kCell;
constexpr float kMinScore = 0.05f;  // of a corner, as in XFeat's own code
constexpr int kMaxFailures = 5;

uint64_t Hash(const cv::Mat& image) {
  uint64_t h = 1469598103934665603ull;
  for (int y = 0; y < image.rows; ++y) {
    const uchar* p = image.ptr(y);
    for (int x = 0; x < image.cols; ++x) h = (h ^ p[x]) * 1099511628211ull;
  }
  return h;
}

void Normalize(float* d) {
  const float scale = 1.0f / std::max(std::sqrt(XFeat::Alike(d, d)), 1e-9f);
  for (int i = 0; i < XFeat::kSize; ++i) d[i] *= scale;
}

// Where the top of a parabola through three neighbors is, from the middle one
float Peak(float before, float at, float after) {
  const float bend = before - 2 * at + after;
  return bend < 0 ? std::clamp(0.5f * (before - after) / bend, -0.5f, 0.5f)
                  : 0.0f;
}
}  // namespace

struct XFeat::Backend {
  virtual ~Backend() = default;
  virtual Result Run(const cv::Mat& image, int max_points) = 0;
};

#ifdef VIO_HAVE_RKNPU
struct XFeat::Npu : Backend {
  Npu(const std::string& model, int core)
      : device(rcdl::npu::Device::open()),
        net(device, model, core == kAllCores ? rcdl::npu::kAllCores : core) {
    // The little that is left for the CPU runs on the calling thread
    rcdl::npu::cpu::setThreads(1);
    const auto check = [](const rcdl::npu::ModelTensorInfo& t, int64_t size) {
      int64_t n = 1;
      for (const int64_t d : t.shape) n *= d;
      if (n != size || t.u8) throw std::runtime_error("not XFeat's network");
    };
    if (net.inputCount() != 2 || net.outputCount() != 3) {
      throw std::runtime_error("not XFeat's network");
    }
    check(net.inputInfo(0), kWidth * kHeight);
    check(net.inputInfo(1), kWidth * kHeight);
    check(net.outputInfo(0), kSize * kRows * kColumns);
    check(net.outputInfo(1), (kCell * kCell + 1) * kRows * kColumns);
    check(net.outputInfo(2), kRows * kColumns);
  }

  Result Run(const cv::Mat& image, int max_points) override {
    // Brightness and contrast out of it, from the image alone; then the same
    // pixels once more, sorted by their place in the cell
    cv::Scalar mean, deviation;
    cv::meanStdDev(image, mean, deviation);
    const double scale =
        1.0 / std::sqrt(deviation[0] * deviation[0] + 1e-5);
    cv::Mat whole;
    cv::copyMakeBorder(image, whole, 0, kHeight - image.rows, 0,
                       kWidth - image.cols, cv::BORDER_REPLICATE);
    cv::Mat plain(kHeight, kWidth, CV_32F, net.inputPointer(0));
    whole.convertTo(plain, CV_32F, scale, -mean[0] * scale);
    auto* cells = static_cast<float*>(net.inputPointer(1));
    for (int y = 0; y < kHeight; ++y) {
      const float* row = plain.ptr<float>(y);
      for (int x = 0; x < kWidth; ++x) {
        const int channel = (y % kCell) * kCell + x % kCell;
        cells[(channel * kRows + y / kCell) * kColumns + x / kCell] = row[x];
      }
    }
    net.run();
    return Decode(net.outputData(0), net.outputData(1), net.outputData(2),
                  image.rows, image.cols, max_points);
  }

  rcdl::npu::Device device;
  rcdl::npu::Model net;
};
#endif

// For each image: its hash (8 bytes), the numbers of points, rows and columns
// of cells (4 each), the points (2 floats each), their descriptors and those of
// the cells (a byte for each number, of 127)
struct XFeat::Recorded : Backend {
  explicit Recorded(std::string path) : file(std::move(path)) {
    std::ifstream in(file, std::ios::binary);
    uint64_t key;
    int32_t head[3];
    while (in.read(reinterpret_cast<char*>(&key), 8)) {
      const int64_t at = in.tellg();
      in.read(reinterpret_cast<char*>(head), 12);
      in.seekg(int64_t{head[0]} * (8 + kSize) +
                   int64_t{head[1]} * head[2] * kSize,
               std::ios::cur);
      if (in) known[key] = at;
    }
  }

  Result Run(const cv::Mat& image, int max_points) override {
    Result r;
    const uint64_t key = Hash(image);
    const auto it = known.find(key);
    if (it == known.end()) {
      std::ofstream out(file + ".missing", std::ios::binary | std::ios::app);
      const int32_t size[] = {image.rows, image.cols};
      out.write(reinterpret_cast<const char*>(&key), 8);
      out.write(reinterpret_cast<const char*>(size), 8);
      for (int y = 0; y < image.rows; ++y) {
        out.write(reinterpret_cast<const char*>(image.ptr(y)), image.cols);
      }
      return r;
    }
    std::ifstream in(file, std::ios::binary);
    in.seekg(it->second);
    int32_t head[3];
    in.read(reinterpret_cast<char*>(head), 12);
    r.rows = head[1];
    r.columns = head[2];
    r.points.resize(head[0]);
    cv::Mat points(head[0], kSize, CV_8S);
    cv::Mat cells(r.rows * r.columns, kSize, CV_8S);
    in.read(reinterpret_cast<char*>(r.points.data()), int64_t{head[0]} * 8);
    in.read(reinterpret_cast<char*>(points.data), int64_t{head[0]} * kSize);
    in.read(reinterpret_cast<char*>(cells.data),
            static_cast<std::streamsize>(cells.total()));
    if (!in) throw std::runtime_error("XFeat results cut short: " + file);
    const int n = std::min(head[0], max_points);
    r.points.resize(n);
    points.rowRange(0, n).convertTo(r.descriptors, CV_32F, 1.0 / 127);
    cells.convertTo(r.dense, CV_32F, 1.0 / 127);
    return r;
  }

  std::string file;
  std::unordered_map<uint64_t, int64_t> known;  // where each result is
};

XFeat::XFeat(const std::string& model, int core) {
  if (!model.ends_with(".rnpu")) {
    backend_ = std::make_unique<Recorded>(model);
    return;
  }
#ifdef VIO_HAVE_RKNPU
  try {
    backend_ = std::make_unique<Npu>(model, core);
  } catch (const std::exception& e) {
    throw std::runtime_error(
        std::string("XFeat could not use this device's NPU: ") + e.what());
  }
#else
  static_cast<void>(core);
  throw std::runtime_error(
      "XFeat needs the NPU of an RK3588, such as the Orange Pi 5's.");
#endif
}

XFeat::~XFeat() = default;

std::string XFeat::problem() const {
  const std::scoped_lock lock(mutex_);
  return problem_;
}

XFeat::Result XFeat::Detect(const cv::Mat& image, int max_points) {
  if (failures_ >= kMaxFailures) return {};
  const double scale =
      std::min({1.0, static_cast<double>(kWidth) / image.cols,
                static_cast<double>(kHeight) / image.rows});
  Result r;
  try {
    if (scale < 1.0) {
      cv::Mat small;
      cv::resize(image, small,
                 cv::Size(std::min(cvRound(image.cols * scale), +kWidth),
                          std::min(cvRound(image.rows * scale), +kHeight)),
                 0, 0, cv::INTER_AREA);
      r = backend_->Run(small, max_points);
    } else {
      r = backend_->Run(image, max_points);
    }
    failures_ = 0;
  } catch (const std::exception& e) {
    if (++failures_ >= kMaxFailures) {
      const std::scoped_lock lock(mutex_);
      problem_ = std::string("XFeat has stopped: ") + e.what();
    }
    return {};
  }
  if (scale < 1.0) {
    const float k = static_cast<float>(1.0 / scale);
    r.cell = kCell * k;
    for (auto& p : r.points) {
      p = {(p.x + 0.5f) * k - 0.5f, (p.y + 0.5f) * k - 0.5f};
    }
  }
  return r;
}

void XFeat::Result::At(const cv::Point2f& p, float* out) const {
  const float x =
      std::clamp((p.x + 0.5f) / cell - 0.5f, 0.0f, columns - 1.001f);
  const float y = std::clamp((p.y + 0.5f) / cell - 0.5f, 0.0f, rows - 1.001f);
  const int u = static_cast<int>(x), v = static_cast<int>(y);
  const float a = x - u, b = y - v;
  const float* p00 = dense.ptr<float>(v * columns + u);
  const float* p10 = p00 + static_cast<ptrdiff_t>(columns) * kSize;
  for (int i = 0; i < kSize; ++i) {
    out[i] = (1 - b) * ((1 - a) * p00[i] + a * p00[i + kSize]) +
             b * ((1 - a) * p10[i] + a * p10[i + kSize]);
  }
  Normalize(out);
}

XFeat::Result XFeat::Decode(const float* features, const float* keypoints,
                            const float* reliability, int rows, int cols,
                            int max_points) {
  constexpr int kPlane = kRows * kColumns;
  Result r;
  r.rows = (rows + kCell - 1) / kCell;
  r.columns = (cols + kCell - 1) / kCell;
  r.dense.create(r.rows * r.columns, kSize, CV_32F);
  for (int v = 0; v < r.rows; ++v) {
    float* d = r.dense.ptr<float>(v * r.columns);
    for (int i = 0; i < kSize; ++i) {
      const float* f = features + i * kPlane + v * kColumns;
      for (int u = 0; u < r.columns; ++u) d[u * kSize + i] = f[u];
    }
    for (int u = 0; u < r.columns; ++u) Normalize(d + u * kSize);
  }
  if (max_points <= 0) return r;

  // How likely each pixel is a corner: among the 64 of its cell and none
  cv::Mat score = cv::Mat::zeros(r.rows * kCell, r.columns * kCell, CV_32F);
  constexpr int kChoices = kCell * kCell + 1;
  for (int v = 0; v < r.rows; ++v) {
    for (int u = 0; u < r.columns; ++u) {
      const float* k = keypoints + v * kColumns + u;
      float e[kChoices], top = k[0], sum = 0;
      for (int i = 1; i < kChoices; ++i) top = std::max(top, k[i * kPlane]);
      for (int i = 0; i < kChoices; ++i) {
        e[i] = std::exp(k[i * kPlane] - top);
        sum += e[i];
      }
      for (int i = 0; i < kCell * kCell; ++i) {
        score.at<float>(v * kCell + i / kCell, u * kCell + i % kCell) =
            e[i] / sum;
      }
    }
  }
  cv::Mat around;
  cv::dilate(score, around, cv::Mat::ones(5, 5, CV_8U));
  const auto trust = [&](int x, int y) {
    const float gx =
        std::clamp((x + 0.5f) / kCell - 0.5f, 0.0f, r.columns - 1.001f);
    const float gy =
        std::clamp((y + 0.5f) / kCell - 0.5f, 0.0f, r.rows - 1.001f);
    const int u = static_cast<int>(gx), v = static_cast<int>(gy);
    const float a = gx - u, b = gy - v;
    const float* h = reliability + v * kColumns + u;
    return (1 - b) * ((1 - a) * h[0] + a * h[1]) +
           b * ((1 - a) * h[kColumns] + a * h[kColumns + 1]);
  };
  struct Corner {
    float value;
    int x, y;
  };
  std::vector<Corner> corners;
  for (int y = 1; y + 1 < rows; ++y) {
    const float* s = score.ptr<float>(y);
    const float* m = around.ptr<float>(y);
    for (int x = 1; x + 1 < cols; ++x) {
      if (s[x] > kMinScore && s[x] == m[x]) {
        corners.push_back({s[x] * trust(x, y), x, y});
      }
    }
  }
  const size_t n = std::min(corners.size(), static_cast<size_t>(max_points));
  std::partial_sort(
      corners.begin(), corners.begin() + static_cast<ptrdiff_t>(n),
      corners.end(),
      [](const Corner& a, const Corner& b) { return a.value > b.value; });
  r.descriptors.create(static_cast<int>(n), kSize, CV_32F);
  for (size_t i = 0; i < n; ++i) {
    const auto [value, x, y] = corners[i];
    r.At(cv::Point2f(static_cast<float>(x), static_cast<float>(y)),
         r.descriptors.ptr<float>(static_cast<int>(i)));
    const auto at = [&](int dx, int dy) {
      return score.at<float>(y + dy, x + dx);
    };
    r.points.emplace_back(x + Peak(at(-1, 0), at(0, 0), at(1, 0)),
                          y + Peak(at(0, -1), at(0, 0), at(0, 1)));
  }
  return r;
}

std::vector<cv::Point> MutualMatches(const cv::Mat& a, const cv::Mat& b,
                                     float min_cosine) {
  std::vector<cv::Point> out;
  if (a.empty() || b.empty()) return out;
  const cv::Mat alike = a * b.t();
  std::vector<int> best_a(b.rows, 0);
  for (int j = 0; j < alike.cols; ++j) {
    for (int i = 1; i < alike.rows; ++i) {
      if (alike.at<float>(i, j) > alike.at<float>(best_a[j], j)) best_a[j] = i;
    }
  }
  for (int i = 0; i < alike.rows; ++i) {
    const float* p = alike.ptr<float>(i);
    const int j = static_cast<int>(std::max_element(p, p + alike.cols) - p);
    if (p[j] >= min_cosine && best_a[j] == i) out.emplace_back(i, j);
  }
  return out;
}

}  // namespace vio
