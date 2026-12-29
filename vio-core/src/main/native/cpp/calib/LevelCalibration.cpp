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

#include "vio/calib/LevelCalibration.h"

#include <algorithm>
#include <cmath>

namespace vio {

namespace {

// Without frames for longer than this, what came before does not count
constexpr int64_t kGap_ns = 500'000'000;

template <typename Samples>
double Seconds(const Samples& s) {
  return s.empty() ? 0.0 : (s.back().stamp_ns - s.front().stamp_ns) * 1e-9;
}

}  // namespace

void LevelCalibrator::AddFrame(const EstimatorFrame& frame) {
  Add(frame.timestamp_ns,
      frame.T_world_body.linear().transpose() * Vec3::UnitZ(), frame.tilt_sigma,
      frame.at_rest);
}

void LevelCalibrator::Add(int64_t stamp_ns, const Vec3& up, double tilt_sigma,
                          bool at_rest) {
  const bool gap =
      !drive_.empty() && stamp_ns - drive_.back().stamp_ns > kGap_ns;
  const bool known = up.allFinite() && tilt_sigma <= kMaxTiltSigma;
  if (gap || !known) {
    rest_.clear();
    drive_.clear();
  }
  if (!known) return;
  drive_.push_back({stamp_ns, up.normalized()});
  while (drive_.size() > 2 &&
         (stamp_ns - drive_[1].stamp_ns) * 1e-9 >= kDrive_s) {
    drive_.pop_front();
  }
  if (!at_rest) {
    rest_.clear();
    return;
  }
  rest_.push_back(drive_.back());
  while (rest_.size() > 2 && (stamp_ns - rest_[1].stamp_ns) * 1e-9 >= kRest_s) {
    rest_.pop_front();
  }
  if (Seconds(rest_) < kRest_s) return;
  LevelCalibration c = Mean(rest_);
  if (c.spread > kMaxSpread) return;
  c.ok = c.at_rest = true;
  from_rest_ = c;
}

LevelCalibration LevelCalibrator::Mean(const std::deque<Sample>& samples) {
  LevelCalibration c;
  Vec3 sum = Vec3::Zero();
  for (const Sample& s : samples) sum += s.up;
  c.up = sum.normalized();
  double squares = 0.0;
  for (const Sample& s : samples) {
    const double angle = std::atan2(s.up.cross(c.up).norm(), s.up.dot(c.up));
    squares += angle * angle;
  }
  c.spread = std::sqrt(squares / samples.size());
  c.seconds = Seconds(samples);
  return c;
}

LevelCalibration LevelCalibrator::Solve() const {
  if (from_rest_.ok) return from_rest_;
  LevelCalibration c;
  if (drive_.empty()) {
    c.problem = "Finding out which way is up. Stand still, or drive around.";
    return c;
  }
  c = Mean(drive_);
  if (c.spread > kMaxSpread) {
    c.problem =
        "The robot tilts too much. Put it on a level floor and stand still.";
  } else if (c.seconds < kDrive_s) {
    c.problem = "Keep standing still, or go on driving on a level floor.";
  } else {
    c.ok = true;
  }
  return c;
}

double LevelCalibrator::progress() const {
  if (from_rest_.ok) return 1.0;
  return std::min(
      1.0, std::max(Seconds(rest_) / kRest_s, Seconds(drive_) / kDrive_s));
}

}  // namespace vio
