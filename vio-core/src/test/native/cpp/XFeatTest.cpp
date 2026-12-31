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

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "vio/Estimator.h"
#include "vio/StereoOdometry.h"
#include "vio/map/KeyframeMap.h"

using namespace vio;

namespace {
namespace stdfs = std::filesystem;
constexpr int kW = 640, kH = 400;
constexpr int kDisparity = 24;

// A wall straight ahead, seen from `at` pixels to its right
cv::Mat Wall(int at) {
  static const cv::Mat wall = [] {
    cv::Mat m(kH, 2000, CV_8U);
    cv::theRNG().state = 5;
    cv::randu(m, 0, 256);
    cv::GaussianBlur(m, m, cv::Size(), 1.2);
    cv::normalize(m, m, 0, 255, cv::NORM_MINMAX);
    return m;
  }();
  return wall(cv::Rect(at, 0, kW, kH)).clone();
}

// A results file: written in two steps, as devTools/xfeat does. The network it
// stands in for knows every place on the wall.
class Results {
 public:
  explicit Results(const std::string& name)
      : path_((stdfs::temp_directory_path() /
               (name + std::to_string(std::random_device{}())))
                  .string()) {}
  ~Results() {
    std::error_code e;
    stdfs::remove(path_, e);
    stdfs::remove(path_ + ".missing", e);
  }
  const std::string& path() const { return path_; }

  void Add(int at) {
    XFeat(path_).Detect(Wall(at), 0);  // asks for it
    std::ifstream asked(path_ + ".missing", std::ios::binary);
    uint64_t key = 0;
    int32_t size[2] = {};
    asked.read(reinterpret_cast<char*>(&key), 8);
    asked.read(reinterpret_cast<char*>(size), 8);
    asked.close();
    ASSERT_EQ(size[0], kH);
    ASSERT_EQ(size[1], kW);
    stdfs::remove(path_ + ".missing");

    std::ofstream out(path_, std::ios::binary | std::ios::app);
    const int32_t head[] = {2, kH / 8, kW / 8};
    const float points[] = {100.25f, 50, 200, 60.5f};
    out.write(reinterpret_cast<const char*>(&key), 8);
    out.write(reinterpret_cast<const char*>(head), 12);
    out.write(reinterpret_cast<const char*>(points), 16);
    Describe(at / 8 + 12, 6, &out);
    Describe(at / 8 + 25, 7, &out);
    for (int v = 0; v < kH / 8; ++v) {
      for (int u = 0; u < kW / 8; ++u) Describe(at / 8 + u, v, &out);
    }
  }

 private:
  static void Describe(int u, int v, std::ofstream* out) {
    std::mt19937 random(static_cast<unsigned>(1000 * u + v));
    std::normal_distribution<double> normal;
    double d[XFeat::kSize], sum = 0;
    for (double& x : d) {
      x = normal(random);
      sum += x * x;
    }
    for (const double x : d) {
      const auto b = static_cast<int8_t>(std::lround(127 * x / std::sqrt(sum)));
      out->write(reinterpret_cast<const char*>(&b), 1);
    }
  }
  std::string path_;
};

StereoConfig Config() {
  StereoConfig c;
  c.camera = StereoCamera{400, 400, kW / 2.0, kH / 2.0, 0.12, kW, kH};
  return c;
}
}  // namespace

TEST(XFeatTest, SaysWhyItCannotRun) {
  EXPECT_THROW(XFeat("no such file.rnpu"), std::runtime_error);
}

TEST(XFeatTest, DecodesCorners) {
  constexpr int kCells = 60 * 80;
  std::vector<float> feats(64 * kCells, 0.0f), keys(65 * kCells, 0.0f),
      heat(kCells, 1.0f);
  for (int c = 0; c < kCells; ++c) {
    keys[64 * kCells + c] = 12;  // no corner here
    feats[(c % 64) * kCells + c] = 3;
  }
  // One at x 83, y 42, leaning to the right, and a weaker one at 300, 200
  const auto corner = [&](int x, int y, float value) {
    keys[((y % 8) * 8 + x % 8) * kCells + (y / 8) * 80 + x / 8] = value;
  };
  corner(83, 42, 15);
  corner(84, 42, 14);
  corner(300, 200, 11);
  // Outside the image
  corner(300, 440, 15);

  auto r = XFeat::Decode(feats.data(), keys.data(), heat.data(), 400, 640, 10);
  EXPECT_EQ(r.columns, 80);
  EXPECT_EQ(r.rows, 50);
  EXPECT_FLOAT_EQ(r.Cell(5, 0)[5], 1.0f);
  EXPECT_EQ(r.Cell(80, 0), nullptr);
  EXPECT_EQ(r.Cell(0, -1), nullptr);
  ASSERT_EQ(r.points.size(), 2u);
  EXPECT_GT(r.points[0].x, 83.1f);
  EXPECT_LT(r.points[0].x, 83.6f);
  EXPECT_NEAR(r.points[0].y, 42, 0.01);
  EXPECT_NEAR(r.points[1].x, 300, 0.01);
  EXPECT_NEAR(cv::norm(r.descriptors.row(0)), 1, 1e-5);

  r = XFeat::Decode(feats.data(), keys.data(), heat.data(), 400, 640, 1);
  EXPECT_EQ(r.points.size(), 1u);
  r = XFeat::Decode(feats.data(), keys.data(), heat.data(), 400, 640, 0);
  EXPECT_TRUE(r.points.empty());
  EXPECT_FALSE(r.empty());
}

TEST(XFeatTest, ReadsResultsAndAsksForMissingOnes) {
  Results results("xfeat-results");
  results.Add(0);
  XFeat x(results.path());
  const auto r = x.Detect(Wall(0), 1);
  ASSERT_EQ(r.points.size(), 1u);
  EXPECT_FLOAT_EQ(r.points[0].x, 100.25f);
  EXPECT_EQ(r.descriptors.rows, 1);
  EXPECT_EQ(r.dense.rows, 50 * 80);
  // The middle of a cell has that cell's own descriptor
  float d[XFeat::kSize];
  r.At(r.Pixel(12, 6), d);
  for (int i = 0; i < XFeat::kSize; ++i) EXPECT_NEAR(d[i], r.Cell(12, 6)[i], 0.02);
  EXPECT_TRUE(x.Detect(Wall(8), 1).empty());
  EXPECT_TRUE(stdfs::exists(results.path() + ".missing"));
  EXPECT_EQ(x.problem(), "");
}

// Twice the size: shrunk for the network, and the results grown again
TEST(XFeatTest, TakesLargerImages) {
  Results results("xfeat-large");
  XFeat x(results.path());
  cv::Mat large;
  cv::resize(Wall(0), large, cv::Size(), 2, 2);
  x.Detect(large, 0);
  std::ifstream asked(results.path() + ".missing", std::ios::binary);
  int32_t size[2] = {};
  asked.seekg(8);
  asked.read(reinterpret_cast<char*>(size), 8);
  EXPECT_EQ(size[0], kH);
  EXPECT_EQ(size[1], kW);
}

// A jump of 120 px, more than the tracker follows
TEST(XFeatTest, FindsLostFeatures) {
  Results results("xfeat-lost");
  for (const int at : {200, 320}) results.Add(at);
  const auto drive = [&](std::shared_ptr<XFeat> x) {
    StereoOdometry vo(Config());
    vo.RecoverWith(std::move(x));
    // The right camera sees what is farther to the right
    vo.Process(1, Wall(200), Wall(200 + kDisparity));
    return vo.Process(50'000'001, Wall(320), Wall(320 + kDisparity));
  };
  const VoFrame without = drive(nullptr);
  const VoFrame with = drive(std::make_shared<XFeat>(results.path()));
  EXPECT_LT(without.tracked, 60);
  EXPECT_GT(with.tracked, 150);
  EXPECT_FALSE(with.pnp_failed);
  // 120 px of a wall 2 m away: 0.6 m to the right
  EXPECT_NEAR(with.pose.translation().x(), 0.6, 0.02);
}

TEST(XFeatTest, TheEstimatorGoesOnWithoutIt) {
  EurocSensor left, right;
  left.width = right.width = kW;
  left.height = right.height = kH;
  left.intrinsics = right.intrinsics = {400, 400, kW / 2.0, kH / 2.0};
  left.distortion_coefficients = right.distortion_coefficients = {0, 0, 0, 0};
  right.T_BS.translation().x() = 0.12;
  EstimatorOptions options;
  options.xfeat_model = "no such file.rnpu";
  EXPECT_EQ(Estimator(left, right, options).xfeatProblem(), "");
  options.xfeat_recover = options.xfeat_places = true;
  Estimator estimator(left, right, options);
  EXPECT_NE(estimator.xfeatProblem(), "");
  ASSERT_TRUE(estimator.Start(1));
  estimator.Process(1, Wall(0), Wall(kDisparity));
  const auto e = estimator.Process(50'000'001, Wall(4), Wall(4 + kDisparity));
  EXPECT_FALSE(e.vo.pnp_failed);
}
