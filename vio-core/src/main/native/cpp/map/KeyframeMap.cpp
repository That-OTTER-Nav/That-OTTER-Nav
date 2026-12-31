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
#include <memory>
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

KeyframeMap::KeyframeMap(const StereoCamera& camera, const Options& options,
                         std::shared_ptr<XFeat> xfeat)
    : camera_(camera),
      options_(options),
      pnp_(camera, PnpConfig(options)),
      orb_(cv::ORB::create(options.features)),
      matcher_(cv::NORM_HAMMING),
      xfeat_(std::move(xfeat)) {}

std::optional<PoseMeasurement> KeyframeMap::Process(int64_t timestamp_ns,
                                                    const cv::Mat& left,
                                                    const cv::Mat& right,
                                                    StereoMatcher& matcher,
                                                    const Pose& T_world_cam) {
  const auto job = Plan(timestamp_ns, T_world_cam);
  if (!job) return std::nullopt;
  Found found = Run(*job, left, right, matcher);
  if (found.view) Add(std::move(*found.view), T_world_cam);
  return found.measurement;
}

std::optional<KeyframeMap::Job> KeyframeMap::Plan(int64_t timestamp_ns,
                                                  const Pose& T_world_cam) {
  if (ran_ &&
      timestamp_ns - last_ns_ < static_cast<int64_t>(options_.period_s * 1e9)) {
    return std::nullopt;
  }
  if (ran_) path_m_ += (T_world_cam.translation() - last_at_).norm();
  last_at_ = T_world_cam.translation();
  ran_ = true;
  last_ns_ = timestamp_ns;

  // Nearest keyframes that are old enough to hold a different drift
  bool crowded = false;
  std::vector<std::pair<double, std::shared_ptr<const Keyframe>>> candidates;
  for (const auto& k : keyframes_) {
    const double metres =
        (k->T_world_cam.translation() - T_world_cam.translation()).norm();
    const double degrees = Degrees(k->T_world_cam, T_world_cam);
    if (metres < options_.spacing_m && degrees < options_.spacing_deg) {
      crowded = true;
    }
    if (timestamp_ns - k->timestamp_ns <
        static_cast<int64_t>(options_.min_age_s * 1e9)) {
      continue;
    }
    if (metres > options_.spacing_m &&
        path_m_ - k->path_m < options_.min_detour * metres) {
      continue;
    }
    if (metres < options_.search_m && degrees < options_.search_deg) {
      candidates.emplace_back(
          metres / options_.search_m + degrees / options_.search_deg, k);
    }
  }
  if (candidates.empty() && crowded) return std::nullopt;

  const size_t tries =
      std::min(candidates.size(), static_cast<size_t>(options_.max_candidates));
  std::partial_sort(
      candidates.begin(), candidates.begin() + tries, candidates.end(),
      [](const auto& a, const auto& b) { return a.first < b.first; });
  Job job;
  job.timestamp_ns = timestamp_ns;
  job.path_m = path_m_;
  for (size_t c = 0; c < tries; ++c) {
    job.candidates.push_back(std::move(candidates[c].second));
  }
  job.store = !crowded && keyframes_.size() < options_.max_keyframes;
  return job;
}

KeyframeMap::Found KeyframeMap::Run(const Job& job, const cv::Mat& left,
                                    const cv::Mat& right,
                                    StereoMatcher& matcher) {
  Found found;
  std::vector<cv::KeyPoint> corners;
  cv::Mat descriptors;
  if (xfeat_) {
    const XFeat::Result r = xfeat_->Detect(left, options_.features);
    cv::KeyPoint::convert(r.points, corners);
    descriptors = r.descriptors;
    // Without it, go on as if it had never been: ORB, and new views
    if (!xfeat_->problem().empty()) xfeat_.reset();
  } else {
    orb_->detectAndCompute(left, cv::noArray(), corners, descriptors);
  }
  if (static_cast<int>(corners.size()) < options_.min_inliers) {
    return found;
  }

  for (const auto& candidate : job.candidates) {
    const Keyframe& k = *candidate;
    if (k.descriptors.type() != descriptors.type()) continue;
    std::vector<std::vector<cv::DMatch>> matches;
    if (descriptors.type() == CV_32F) {
      // Its best matches need no second best to compare with
      for (const cv::Point& m : MutualMatches(descriptors, k.descriptors)) {
        matches.push_back({cv::DMatch(m.x, m.y, 0), cv::DMatch(m.x, m.y, 1)});
      }
    } else {
      matcher_.knnMatch(descriptors, k.descriptors, matches, 2);
    }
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
    PoseMeasurement& out = found.measurement.emplace();
    out.timestamp_ns = job.timestamp_ns;
    out.T_world_body = Rigid(k.T_world_cam * motion->T_prev_curr);
    out.covariance = motion->covariance;
    out.covariance.diagonal().head<3>().array() +=
        options_.keyframe_sigma_rad * options_.keyframe_sigma_rad;
    out.covariance.diagonal().tail<3>().array() +=
        options_.keyframe_sigma_m * options_.keyframe_sigma_m;
    return found;
  }

  if (job.store) {
    std::vector<cv::Point2f> pixels;
    cv::KeyPoint::convert(corners, pixels);
    const StereoMatches stereo = matcher.Match(left, right, pixels);
    Keyframe k{job.timestamp_ns, Pose::Identity(), job.path_m, {}, {}, {}};
    for (size_t i = 0; i < pixels.size(); ++i) {
      if (!stereo.HasDepth(i)) continue;
      const cv::Point3f& q = stereo.points_cam[i];
      k.points.push_back(q);
      k.covariances.push_back(PnpMotion::PointCovariance(
          camera_, Vec3(q.x, q.y, q.z), pixels[i].x - stereo.right_u[i], 1.0));
      k.descriptors.push_back(descriptors.row(static_cast<int>(i)));
    }
    if (static_cast<int>(k.points.size()) >= 2 * options_.min_inliers) {
      found.view = std::move(k);
    }
  }
  return found;
}

void KeyframeMap::Add(Keyframe view, const Pose& T_world_cam) {
  view.T_world_cam = T_world_cam;
  keyframes_.push_back(std::make_shared<const Keyframe>(std::move(view)));
}

}  // namespace vio
