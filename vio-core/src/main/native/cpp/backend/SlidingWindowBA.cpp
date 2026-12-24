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

// Adapted from Stereo_VO (twin_vo/src/backend/sliding_window_ba.cpp),
// https://github.com/Tim-HW/Stereo_VO, under the MIT License:
//
// Copyright (c) 2026 Timothée Fréville
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to
// deal in the Software without restriction, including without limitation the
// rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
// sell copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
// IN THE SOFTWARE.

#include "vio/backend/SlidingWindowBA.h"

#include <stdexcept>

#ifndef VIO_HAVE_GTSAM

namespace vio {

bool HaveBundleAdjustment() { return false; }

struct SlidingWindowBA::Impl {};

SlidingWindowBA::SlidingWindowBA(const StereoCamera&, const VoConfig&) {
  throw std::runtime_error(
      "bundle adjustment needs vio-core built with GTSAM "
      "(vio-core/third_party/build_gtsam.sh)");
}
SlidingWindowBA::~SlidingWindowBA() = default;
void SlidingWindowBA::Reset(int, const Pose&, const std::optional<Mat6>&) {}
WindowUpdate SlidingWindowBA::AddFrame(int, const Pose&,
                                       const std::optional<Pose>&,
                                       const Features&, const StereoMatches&) {
  return {};
}

}  // namespace vio

#else

#include <cmath>
#include <map>
#include <memory>
#include <utility>

#include <gtsam/geometry/Cal3_S2Stereo.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/StereoCamera.h>
#include <gtsam/geometry/StereoPoint2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/linear/linearExceptions.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/StereoFactor.h>

namespace vio {

namespace {

using gtsam::symbol_shorthand::L;  // landmark (Point3)
using gtsam::symbol_shorthand::X;  // camera pose (Pose3)

gtsam::Pose3 ToGtsam(const Pose& T) {
  return gtsam::Pose3(gtsam::Rot3(T.linear()), T.translation());
}

Pose FromGtsam(const gtsam::Pose3& T) {
  Pose out = Pose::Identity();
  out.linear() = T.rotation().matrix();
  out.translation() = T.translation();
  return out;
}

}  // namespace

bool HaveBundleAdjustment() { return true; }

struct SlidingWindowBA::Impl {
  struct Observation {
    int frame;
    float uL, uR, v;
  };

  VoConfig config;
  gtsam::Cal3_S2Stereo::shared_ptr K;
  gtsam::noiseModel::Base::shared_ptr stereo_noise;
  gtsam::noiseModel::Diagonal::shared_ptr motion_noise;
  gtsam::noiseModel::Diagonal::shared_ptr prior_noise;
  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother;
  gtsam::Pose3 anchor_pose;  // first pose of the window
  gtsam::Matrix6 anchor_covariance = gtsam::Matrix6::Zero();
  gtsam::Matrix6 covariance = gtsam::Matrix6::Zero();  // newest pose's
  std::map<int, int> track_landmark;      // track id -> landmark id
  std::map<int, Observation> first_seen;  // waiting for a second sighting
  int next_landmark_id = 0;

  gtsam::Matrix6 MarginalCovariance(gtsam::Key pose) const;
};

SlidingWindowBA::SlidingWindowBA(const StereoCamera& camera,
                                 const VoConfig& config)
    : impl_(std::make_unique<Impl>()) {
  camera.Validate();
  config.Validate();
  Impl& m = *impl_;
  m.config = config;
  m.K = std::make_shared<gtsam::Cal3_S2Stereo>(
      camera.fx, camera.fy, 0.0, camera.cx, camera.cy, camera.baseline);
  // 1 px on (uL, uR, v), Huber against bad matches that survive the checks
  m.stereo_noise = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(1.345),
      gtsam::noiseModel::Isotropic::Sigma(3, 1.0));
  // Weak, so the stereo factors do the real work
  gtsam::Vector6 motion_sigmas;
  motion_sigmas << 0.05, 0.05, 0.05, 0.3, 0.3, 0.3;  // rad, m
  m.motion_noise = gtsam::noiseModel::Diagonal::Sigmas(motion_sigmas);
  // Anchors the first pose of a window
  m.prior_noise =
      gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector6::Constant(0.001));
}

SlidingWindowBA::~SlidingWindowBA() = default;

void SlidingWindowBA::Reset(int frame, const Pose& pose_in,
                            const std::optional<Mat6>& covariance) {
  Impl& m = *impl_;
  gtsam::ISAM2Params params;
  params.relinearizeThreshold = 0.1;
  params.relinearizeSkip = 10;
  // Reuse the slots of marginalized factors. Otherwise the factor list grows
  // by about 150 empty slots per frame and every update gets slower.
  params.findUnusedFactorSlots = true;
  m.smoother = std::make_unique<gtsam::IncrementalFixedLagSmoother>(
      static_cast<double>(m.config.smoother_lag_frames), params);
  m.track_landmark.clear();
  m.first_seen.clear();

  const gtsam::Pose3 pose = ToGtsam(pose_in);
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  gtsam::FixedLagSmoother::KeyTimestampMap stamps;
  // A prior as loose as the carried covariance would leave the new window as
  // badly conditioned as the one that just failed.
  graph.addPrior(X(frame), pose, m.prior_noise);
  m.anchor_pose = pose;
  m.anchor_covariance = covariance.value_or(Mat6::Zero());
  m.covariance = m.anchor_covariance + m.prior_noise->covariance();
  values.insert(X(frame), pose);
  stamps[X(frame)] = static_cast<double>(frame);
  m.smoother->update(graph, values, stamps);
}

WindowUpdate SlidingWindowBA::AddFrame(int k, const Pose& predicted_in,
                                       const std::optional<Pose>& motion,
                                       const Features& features,
                                       const StereoMatches& stereo) {
  Impl& m = *impl_;
  if (!m.smoother) Reset(k, predicted_in);
  WindowUpdate out;
  const gtsam::Pose3 predicted = ToGtsam(predicted_in);
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  gtsam::FixedLagSmoother::KeyTimestampMap stamps;
  const double t_k = static_cast<double>(k);

  if (motion) {
    values.insert(X(k), predicted);
    stamps[X(k)] = t_k;
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3> >(
        X(k - 1), X(k), ToGtsam(*motion), m.motion_noise);
  }

  auto add_stereo_factor = [&](int frame, float uL, float uR, float v,
                               gtsam::Key landmark) {
    graph.emplace_shared<
        gtsam::GenericStereoFactor<gtsam::Pose3, gtsam::Point3> >(
        gtsam::StereoPoint2(uL, uR, v), m.stereo_noise, X(frame), landmark,
        m.K);
    ++out.stereo_factors;
  };

  // Does the landmark's estimate, seen from the predicted pose, land near
  // this sighting?
  const gtsam::StereoCamera camera(predicted, m.K);
  auto agrees = [&](gtsam::Key landmark, float uL, float uR, float v) {
    try {
      const gtsam::StereoPoint2 p = camera.project(
          m.smoother->calculateEstimate<gtsam::Point3>(landmark));
      return std::hypot(p.uL() - uL, p.uR() - uR, p.v() - v) <=
             m.config.landmark_gate_px;
    } catch (const gtsam::StereoCheiralityException&) {
      return false;  // behind the camera
    }
  };

  const auto& alive = m.smoother->timestamps();  // keys inside the window
  std::map<int, int> track_landmark;  // rebuilt each frame: live tracks only
  std::map<int, Impl::Observation> first_seen;  // likewise
  // Surviving tracks come first (oldest first) and new corners last, so the
  // cap keeps the long tracks that constrain the window best.
  for (size_t i = 0; i < features.size(); ++i) {
    if (!stereo.HasDepth(i)) continue;
    if (out.stereo_factors >= m.config.max_stereo_factors) break;
    const int track = features.ids[i];
    const float uL = features.points[i].x, uR = stereo.right_u[i],
                v = features.points[i].y;

    // Known landmark: one more observation, if the landmark agrees with it
    auto it = m.track_landmark.find(track);
    if (it != m.track_landmark.end() && alive.count(L(it->second))) {
      if (agrees(L(it->second), uL, uR, v)) {
        add_stereo_factor(k, uL, uR, v, L(it->second));
        stamps[L(it->second)] = t_k;
        track_landmark[track] = it->second;
        continue;
      }
      // Retire the landmark; this sighting starts a new one (below)
      ++out.retired_landmarks;
    }

    // Second stereo sighting: create the landmark with both observations
    auto first = m.first_seen.find(track);
    if (first != m.first_seen.end() && alive.count(X(first->second.frame))) {
      const Impl::Observation& o = first->second;
      const int id = m.next_landmark_id++;
      const cv::Point3f& p = stereo.points_cam[i];
      values.insert(L(id),
                    predicted.transformFrom(gtsam::Point3(p.x, p.y, p.z)));
      add_stereo_factor(o.frame, o.uL, o.uR, o.v, L(id));
      add_stereo_factor(k, uL, uR, v, L(id));
      stamps[L(id)] = t_k;
      track_landmark[track] = id;
      ++out.new_landmarks;
      continue;
    }

    // First sighting: wait for the next frame
    first_seen[track] = Impl::Observation{k, uL, uR, v};
  }

  try {
    m.smoother->update(graph, values, stamps);
    const gtsam::Pose3 pose = m.smoother->calculateEstimate<gtsam::Pose3>(X(k));
    // The anchor's uncertainty moved to this pose (pose_k = anchor * T, so a
    // tangent error d at the anchor is Ad(T^-1) d here), plus the window's.
    const gtsam::Matrix6 Ad = pose.between(m.anchor_pose).AdjointMap();
    m.covariance =
        Ad * m.anchor_covariance * Ad.transpose() + m.MarginalCovariance(X(k));
    out.pose = FromGtsam(pose);
    out.covariance = m.covariance;
    m.track_landmark = std::move(track_landmark);
    m.first_seen = std::move(first_seen);
    return out;
  } catch (const gtsam::IndeterminateSystemException& e) {
    out.error = "indeterminant linear system near " +
                gtsam::DefaultKeyFormatter(e.nearbyVariable());
  } catch (const std::exception& e) {
    out.error = e.what();
  }
  // Restart the window from the prediction, so the trajectory stays
  // continuous, and keep the last uncertainty rather than claim a perfect
  // pose.
  out.pose = predicted_in;
  out.covariance = m.covariance;
  const gtsam::Matrix6 carried = m.covariance;
  Reset(k, predicted_in, carried);
  // This frame's sightings start the new window's landmarks. Without them the
  // next frame is tied to the anchor only by the weak motion factor.
  for (size_t i = 0; i < features.size(); ++i) {
    if (stereo.HasDepth(i)) {
      m.first_seen[features.ids[i]] = Impl::Observation{
          k, features.points[i].x, stereo.right_u[i], features.points[i].y};
    }
  }
  return out;
}

gtsam::Matrix6 SlidingWindowBA::Impl::MarginalCovariance(
    gtsam::Key pose) const {
  // The Bayes tree holds the square-root information R of the window
  // (H = R^T R), so the covariance is R^-1 R^-T and the pose's block of it is
  // Z^T Z, with R^T Z = E the identity columns at the pose. Z is non-zero only
  // on the path from the pose's clique to the root: one triangular solve along
  // that path instead of GTSAM's marginalCovariance, which eliminates the
  // large, dense root clique again (about 15 ms per frame on KITTI).
  const gtsam::ISAM2& isam = smoother->getISAM2();
  gtsam::GaussianBayesNet path;  // conditionals from the pose's clique up
  gtsam::Ordering ordering;      // their frontal variables, in order
  size_t offset = 0, column = 0;
  for (auto clique = isam[pose]; clique; clique = clique->parent()) {
    const auto& conditional = clique->conditional();
    path.push_back(conditional);
    for (auto it = conditional->beginFrontals();
         it != conditional->endFrontals(); ++it) {
      if (*it == pose) column = offset;
      ordering.push_back(*it);
      offset += conditional->getDim(it);
    }
  }
  const gtsam::Matrix R =
      gtsam::GaussianFactorGraph(path).jacobian(ordering).first;
  gtsam::Matrix E = gtsam::Matrix::Zero(R.rows(), 6);
  E.block<6, 6>(column, 0).setIdentity();
  const gtsam::Matrix Z = R.transpose().triangularView<Eigen::Lower>().solve(E);
  return Z.transpose() * Z;
}

}  // namespace vio

#endif  // VIO_HAVE_GTSAM
