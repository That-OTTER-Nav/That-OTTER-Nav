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

#include "vio/replay/Kitti.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "vio/StereoOdometry.h"

namespace vio {

namespace stdfs = std::filesystem;

namespace {
std::string ImageName(size_t k) {
  char name[16];
  std::snprintf(name, sizeof(name), "%06zu.png", k);
  return name;
}
}  // namespace

bool KittiSequence::IsKitti(const std::string& dir) {
  const stdfs::path d(dir);
  return stdfs::exists(d / "calib.txt") && stdfs::exists(d / "times.txt") &&
         stdfs::is_directory(d / "image_0");
}

KittiSequence KittiSequence::Load(const std::string& sequence_dir) {
  if (!IsKitti(sequence_dir)) {
    throw std::runtime_error(sequence_dir +
                             ": not a KITTI odometry sequence (needs "
                             "calib.txt, times.txt, image_0, image_1)");
  }
  KittiSequence s;
  s.dir = sequence_dir;
  const stdfs::path d(sequence_dir);
  StereoConfig config;
  config.ApplyKittiCalib((d / "calib.txt").string());
  s.camera = config.camera;

  std::ifstream times((d / "times.txt").string());
  double t;
  while (times >> t) s.timestamps_ns.push_back(std::llround(t * 1e9));
  if (s.timestamps_ns.empty()) {
    throw std::runtime_error(sequence_dir + ": empty times.txt");
  }
  const cv::Mat first = cv::imread(s.LeftPath(0), cv::IMREAD_GRAYSCALE);
  if (first.empty()) throw std::runtime_error("cannot read " + s.LeftPath(0));
  s.camera.width = first.cols;
  s.camera.height = first.rows;
  s.camera.Validate();

  // dataset/sequences/NN -> dataset/poses/NN.txt
  const stdfs::path poses = d.parent_path().parent_path() / "poses" /
                            (d.filename().string() + ".txt");
  if (stdfs::exists(poses)) {
    std::ifstream file(poses.string());
    std::string line;
    size_t k = 0;
    while (std::getline(file, line) && k < s.timestamps_ns.size()) {
      std::istringstream values(line);
      Eigen::Matrix<double, 3, 4> P;
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 4; ++c) values >> P(r, c);
      }
      if (!values) throw std::runtime_error("bad line in " + poses.string());
      Pose T = Pose::Identity();
      T.linear() = P.leftCols<3>();
      T.translation() = P.col(3);
      s.ground_truth.push_back({s.timestamps_ns[k++], Rigid(T)});
    }
  }
  return s;
}

std::string KittiSequence::LeftPath(size_t k) const {
  return (stdfs::path(dir) / "image_0" / ImageName(k)).string();
}
std::string KittiSequence::RightPath(size_t k) const {
  return (stdfs::path(dir) / "image_1" / ImageName(k)).string();
}

KittiDrift KittiSegmentError(const std::vector<Pose>& estimate,
                             const std::vector<Pose>& truth) {
  const size_t n = std::min(estimate.size(), truth.size());
  std::vector<double> dist(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    dist[i] = dist[i - 1] +
              (truth[i].translation() - truth[i - 1].translation()).norm();
  }
  KittiDrift out;
  double t_sum = 0.0, r_sum = 0.0;
  for (size_t first = 0; first < n; first += 10) {
    for (int len = 100; len <= 800; len += 100) {
      size_t last = first;
      while (last < n && dist[last] <= dist[first] + len) ++last;
      if (last >= n) continue;
      const Pose dt = truth[first].inverse() * truth[last];
      const Pose de = estimate[first].inverse() * estimate[last];
      const Pose err = dt.inverse() * de;
      t_sum += err.translation().norm() / len;
      r_sum += LogSO3(err.linear()).norm() / len;
      ++out.segments;
    }
  }
  if (out.segments > 0) {
    out.translation_percent = 100.0 * t_sum / out.segments;
    out.rotation_deg_per_100m = 100.0 * r_sum / out.segments * 180.0 / std::numbers::pi;
  }
  return out;
}

ReplayResult RunKittiReplay(const KittiSequence& sequence,
                            const ReplayOptions& options) {
  if (options.mode != ReplayOptions::Mode::kVo) {
    throw std::runtime_error("KITTI odometry has no IMU: use mode vo");
  }
  StereoConfig config;
  config.camera = sequence.camera;
  config.vo = options.vo;
  StereoOdometry vo(config);

  ReplayResult result;
  size_t n = sequence.timestamps_ns.size();
  if (options.max_frames > 0)
    n = std::min(n, static_cast<size_t>(options.max_frames));
  double total_ms = 0.0, ba_ms = 0.0;
  for (size_t k = 0; k < n; ++k) {
    const cv::Mat left = cv::imread(sequence.LeftPath(k), cv::IMREAD_GRAYSCALE);
    const cv::Mat right =
        cv::imread(sequence.RightPath(k), cv::IMREAD_GRAYSCALE);
    if (left.empty() || right.empty()) {
      throw std::runtime_error("cannot read frame " + std::to_string(k));
    }
    const auto t_start = std::chrono::steady_clock::now();
    const VoFrame r = vo.Process(sequence.timestamps_ns[k], left, right);
    total_ms += std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_start)
                    .count();
    if (r.pnp_failed) ++result.pnp_failures;
    if (!r.ba_error.empty()) ++result.ba_restarts;
    ba_ms += r.ba_ms;
    result.mean_stereo_factors += r.stereo_factors;
    result.mean_new_landmarks += r.new_landmarks;
    result.mean_retired_landmarks += r.retired_landmarks;
    result.trajectory.push_back({sequence.timestamps_ns[k], r.pose});
    if (options.progress)
      options.progress(static_cast<int>(k + 1), static_cast<int>(n));
  }
  result.frames = static_cast<int>(n);
  result.mean_frame_ms = total_ms / n;
  result.mean_ba_ms = ba_ms / n;
  result.mean_stereo_factors /= n;
  result.mean_new_landmarks /= n;
  result.mean_retired_landmarks /= n;

  if (!sequence.ground_truth.empty()) {
    result.has_ground_truth = true;
    const auto pairs = Associate(result.trajectory, sequence.ground_truth);
    result.ate = AbsoluteTrajectoryError(pairs);
    result.rpe = RelativePoseError(pairs);
    std::vector<Pose> est, truth;
    for (const auto& p : pairs) {
      est.push_back(p.estimate);
      truth.push_back(p.truth);
    }
    result.kitti = KittiSegmentError(est, truth);
    result.has_kitti = true;
  }
  return result;
}

}  // namespace vio
