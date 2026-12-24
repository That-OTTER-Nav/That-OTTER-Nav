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

#include "vio/map/KeyframeMap.h"

#include <algorithm>
#include <numbers>
#include <utility>
#include <vector>

namespace vio {

namespace {
VoConfig PnpConfig(const KeyframeMap::Options& options) {
  VoConfig vo;
  vo.ransac_px = 2.0;
  vo.pnp_min_inliers = options.min_inliers;
  vo.robust_pose = true;
  vo.robust_sigma_px = 1.0;  // corners found again, partly at coarse scales
  return vo;
}

double Degrees(const Pose& a, const Pose& b) {
  return LogSO3(a.linear().transpose() * b.linear()).norm() * 180.0 /
         std::numbers::pi;
}
}  // namespace

KeyframeMap::KeyframeMap(const StereoCamera& camera, const Options& options)
    : camera_(camera),
      options_(options),
      pnp_(camera, PnpConfig(options)),
      orb_(cv::ORB::create(options.features)),
      matcher_(cv::NORM_HAMMING) {}

std::optional<PoseMeasurement> KeyframeMap::Process(int64_t timestamp_ns,
                                                    const cv::Mat& left,
                                                    const cv::Mat& right,
                                                    StereoMatcher& matcher,
                                                    const Pose& T_world_cam) {
  if (ran_ &&
      timestamp_ns - last_ns_ < static_cast<int64_t>(options_.period_s * 1e9)) {
    return std::nullopt;
  }
  ran_ = true;
  last_ns_ = timestamp_ns;

  // Nearest keyframes that are old enough to hold a different drift
  bool crowded = false;
  std::vector<std::pair<double, const Keyframe*>> candidates;
  for (const auto& k : keyframes_) {
    const double metres =
        (k.T_world_cam.translation() - T_world_cam.translation()).norm();
    const double degrees = Degrees(k.T_world_cam, T_world_cam);
    if (metres < options_.spacing_m && degrees < options_.spacing_deg) {
      crowded = true;
    }
    if (timestamp_ns - k.timestamp_ns <
        static_cast<int64_t>(options_.min_age_s * 1e9)) {
      continue;
    }
    if (metres < options_.search_m && degrees < options_.search_deg) {
      candidates.emplace_back(
          metres / options_.search_m + degrees / options_.search_deg, &k);
    }
  }
  if (candidates.empty() && crowded) return std::nullopt;

  std::vector<cv::KeyPoint> corners;
  cv::Mat descriptors;
  orb_->detectAndCompute(left, cv::noArray(), corners, descriptors);
  if (static_cast<int>(corners.size()) < options_.min_inliers) {
    return std::nullopt;
  }

  const size_t tries =
      std::min(candidates.size(), static_cast<size_t>(options_.max_candidates));
  std::partial_sort(
      candidates.begin(), candidates.begin() + tries, candidates.end(),
      [](const auto& a, const auto& b) { return a.first < b.first; });
  for (size_t c = 0; c < tries; ++c) {
    const Keyframe& k = *candidates[c].second;
    std::vector<std::vector<cv::DMatch>> matches;
    matcher_.knnMatch(descriptors, k.descriptors, matches, 2);
    std::vector<cv::Point3f> points;
    std::vector<Mat3> covariances;
    std::vector<cv::Point2f> pixels;
    for (const auto& m : matches) {
      if (m.size() < 2 || m[0].distance > 64.0f ||
          m[0].distance > 0.8f * m[1].distance) {
        continue;
      }
      points.push_back(k.points[m[0].trainIdx]);
      covariances.push_back(k.covariances[m[0].trainIdx]);
      pixels.push_back(corners[m[0].queryIdx].pt);
    }
    const auto motion =
        pnp_.Estimate(points, covariances, pixels, std::nullopt);
    if (!motion) continue;
    PoseMeasurement out;
    out.timestamp_ns = timestamp_ns;
    out.T_world_body = Rigid(k.T_world_cam * motion->T_prev_curr);
    out.covariance = motion->covariance;
    out.covariance.diagonal().head<3>().array() +=
        options_.keyframe_sigma_rad * options_.keyframe_sigma_rad;
    out.covariance.diagonal().tail<3>().array() +=
        options_.keyframe_sigma_m * options_.keyframe_sigma_m;
    return out;
  }

  if (!crowded && keyframes_.size() < options_.max_keyframes) {
    std::vector<cv::Point2f> pixels;
    cv::KeyPoint::convert(corners, pixels);
    const StereoMatches stereo = matcher.Match(left, right, pixels);
    Keyframe k{timestamp_ns, T_world_cam, {}, {}, {}};
    for (size_t i = 0; i < pixels.size(); ++i) {
      if (!stereo.HasDepth(i)) continue;
      const cv::Point3f& q = stereo.points_cam[i];
      k.points.push_back(q);
      k.covariances.push_back(PnpMotion::PointCovariance(
          camera_, Vec3(q.x, q.y, q.z), pixels[i].x - stereo.right_u[i], 1.0));
      k.descriptors.push_back(descriptors.row(static_cast<int>(i)));
    }
    if (static_cast<int>(k.points.size()) >= 2 * options_.min_inliers) {
      keyframes_.push_back(std::move(k));
    }
  }
  return std::nullopt;
}

}  // namespace vio
