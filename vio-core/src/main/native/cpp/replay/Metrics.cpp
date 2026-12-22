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

#include "vio/replay/Metrics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/SVD>

namespace vio {

std::vector<PosePair> Associate(const Trajectory& estimate,
                                const Trajectory& truth, int64_t max_dt_ns) {
  std::vector<PosePair> out;
  size_t j = 0;
  for (const auto& e : estimate) {
    while (j + 1 < truth.size() &&
           std::llabs(truth[j + 1].timestamp_ns - e.timestamp_ns) <=
               std::llabs(truth[j].timestamp_ns - e.timestamp_ns)) {
      ++j;
    }
    if (j < truth.size() &&
        std::llabs(truth[j].timestamp_ns - e.timestamp_ns) <= max_dt_ns) {
      out.push_back({e.pose, truth[j].pose, e.timestamp_ns});
    }
  }
  return out;
}

Pose AlignUmeyama(const std::vector<PosePair>& pairs) {
  Pose A = Pose::Identity();
  if (pairs.size() < 3) {
    if (!pairs.empty()) A = pairs[0].truth * pairs[0].estimate.inverse();
    return A;
  }
  Vec3 mu_e = Vec3::Zero(), mu_t = Vec3::Zero();
  for (const auto& p : pairs) {
    mu_e += p.estimate.translation();
    mu_t += p.truth.translation();
  }
  mu_e /= static_cast<double>(pairs.size());
  mu_t /= static_cast<double>(pairs.size());
  Mat3 C = Mat3::Zero();
  for (const auto& p : pairs) {
    C += (p.truth.translation() - mu_t) *
         (p.estimate.translation() - mu_e).transpose();
  }
  Eigen::JacobiSVD<Mat3> svd(C, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat3 S = Mat3::Identity();
  if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0) {
    S(2, 2) = -1.0;
  }
  A.linear() = svd.matrixU() * S * svd.matrixV().transpose();
  A.translation() = mu_t - A.linear() * mu_e;
  return A;
}

ErrorStats Stats(std::vector<double> v) {
  ErrorStats s;
  s.count = static_cast<int>(v.size());
  if (v.empty()) return s;
  double sum = 0.0, sum2 = 0.0;
  for (double x : v) {
    sum += x;
    sum2 += x * x;
    s.max = std::max(s.max, x);
  }
  s.mean = sum / v.size();
  s.rmse = std::sqrt(sum2 / v.size());
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  s.median = v[v.size() / 2];
  return s;
}

ErrorStats AbsoluteTrajectoryError(const std::vector<PosePair>& pairs,
                                   bool align) {
  const Pose A = align ? AlignUmeyama(pairs) : Pose::Identity();
  std::vector<double> e;
  e.reserve(pairs.size());
  for (const auto& p : pairs) {
    e.push_back((p.truth.translation() - A * p.estimate.translation()).norm());
  }
  return Stats(std::move(e));
}

RelativeError RelativePoseError(const std::vector<PosePair>& pairs,
                                double delta_s) {
  RelativeError out;
  std::vector<double> te, re;
  double distance = 0.0, error_sum = 0.0;
  const int64_t delta_ns = static_cast<int64_t>(delta_s * 1e9);
  size_t j = 0;
  for (size_t i = 0; i < pairs.size(); ++i) {
    while (j < pairs.size() &&
           pairs[j].timestamp_ns < pairs[i].timestamp_ns + delta_ns) {
      ++j;
    }
    if (j >= pairs.size()) break;
    const Pose de = pairs[i].estimate.inverse() * pairs[j].estimate;
    const Pose dt = pairs[i].truth.inverse() * pairs[j].truth;
    const Pose err = dt.inverse() * de;
    te.push_back(err.translation().norm());
    re.push_back(LogSO3(err.linear()).norm());
    distance += dt.translation().norm();
    error_sum += te.back();
  }
  out.translation = Stats(std::move(te));
  out.rotation = Stats(std::move(re));
  out.drift_percent = distance > 0.0 ? 100.0 * error_sum / distance : 0.0;
  return out;
}

void WriteTum(const std::string& path, const Trajectory& trajectory) {
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot write " + path);
  for (const auto& s : trajectory) {
    const Eigen::Quaterniond q(s.pose.linear());
    const Vec3 p = s.pose.translation();
    char buf[256];
    std::snprintf(buf, sizeof(buf), "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n",
                  static_cast<double>(s.timestamp_ns) * 1e-9, p.x(), p.y(),
                  p.z(), q.x(), q.y(), q.z(), q.w());
    out << buf;
  }
}

Trajectory ReadTum(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path);
  Trajectory out;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    double t, x, y, z, qx, qy, qz, qw;
    if (!(ss >> t >> x >> y >> z >> qx >> qy >> qz >> qw)) {
      throw std::runtime_error(path + ": bad line: " + line);
    }
    StampedPose s;
    s.timestamp_ns = std::llround(t * 1e9);
    s.pose.linear() =
        Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
    s.pose.translation() = Vec3(x, y, z);
    out.push_back(s);
  }
  return out;
}

}  // namespace vio
