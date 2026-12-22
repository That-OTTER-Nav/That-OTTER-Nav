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

#include "vio/backend/SlidingWindowBA.h"

#include <cmath>
#include <cstdio>
#include <optional>
#include <random>
#include <vector>

#include <gtest/gtest.h>

namespace vio {
namespace {

// Known landmarks seen by a stereo camera moving forward and turning; each
// frame gets the exact projections and a motion off by 0.2 degrees and 2 mm
// per axis (a poor PnP estimate), which also makes the predicted pose. The
// window must pull the poses back to the truth, keeping every landmark.
// (With 1 degree errors, predictions land beyond landmark_gate_px and
// landmarks get retired, as designed.)
TEST(SlidingWindowBATest, RecoversPosesFromExactProjections) {
  if (!HaveBundleAdjustment()) GTEST_SKIP() << "vio-core built without GTSAM";
  StereoCamera cam{250.0, 250.0, 188.0, 120.0, 0.12, 376, 240};
  VoConfig cfg;
  cfg.bundle_adjustment = true;
  SlidingWindowBA ba(cam, cfg);

  std::mt19937 rng(7);
  std::uniform_real_distribution<double> ux(-4.0, 4.0), uy(-2.0, 2.0),
      uz(2.0, 12.0);
  std::normal_distribution<double> n(0.0, 1.0);
  std::vector<Vec3> world;
  for (int i = 0; i < 400; ++i) world.emplace_back(ux(rng), uy(rng), uz(rng));

  auto truth = [](int k) {  // optical frame: z forward, turning about y
    Pose T = Pose::Identity();
    T.linear() = ExpSO3(Vec3(0.0, 0.01 * k, 0.0));
    T.translation() = Vec3(0.0, 0.0, 0.05 * k);
    return T;
  };
  auto perturb = [&](const Pose& T, double rot, double trans) {
    Vec6 xi;
    xi << rot * n(rng), rot * n(rng), rot * n(rng), trans * n(rng),
        trans * n(rng), trans * n(rng);
    return Pose(T * ExpSE3(xi));
  };

  double sq_pred = 0.0, sq_ba = 0.0, rot_pred = 0.0, rot_ba = 0.0;
  int counted = 0, retired = 0, created = 0;
  Pose prev_est = truth(0);
  ba.Reset(0, truth(0));
  for (int k = 0; k < 40; ++k) {
    const Pose T = truth(k);
    Features f;
    StereoMatches s;
    for (int i = 0; i < static_cast<int>(world.size()); ++i) {
      const Vec3 p = T.inverse() * world[i];
      if (p.z() < 0.5) continue;
      const double uL = cam.fx * p.x() / p.z() + cam.cx;
      const double v = cam.fy * p.y() / p.z() + cam.cy;
      const double uR = uL - cam.fx * cam.baseline / p.z();
      if (uL < 0 || uL >= cam.width || uR < 0 || v < 0 || v >= cam.height) {
        continue;
      }
      f.points.emplace_back(static_cast<float>(uL), static_cast<float>(v));
      f.ids.push_back(i);
      s.right_u.push_back(static_cast<float>(uR));
      s.points_cam.emplace_back(static_cast<float>(p.x()),
                                static_cast<float>(p.y()),
                                static_cast<float>(p.z()));
    }
    std::optional<Pose> motion;
    Pose predicted = T;
    if (k > 0) {
      motion = perturb(truth(k - 1).inverse() * T, 0.002, 0.002);
      predicted = perturb(prev_est * *motion, 0.0, 0.0);
    }
    const WindowUpdate u = ba.AddFrame(k, predicted, motion, f, s);
    ASSERT_TRUE(u.error.empty()) << u.error;
    prev_est = u.pose;
    retired += u.retired_landmarks;
    created += u.new_landmarks;
    if (k >= 5) {
      sq_pred += (predicted.translation() - T.translation()).squaredNorm();
      sq_ba += (u.pose.translation() - T.translation()).squaredNorm();
      rot_pred += LogSO3(predicted.linear().transpose() * T.linear()).norm();
      rot_ba += LogSO3(u.pose.linear().transpose() * T.linear()).norm();
      ++counted;
    }
  }
  const double rms_pred = std::sqrt(sq_pred / counted);
  const double rms_ba = std::sqrt(sq_ba / counted);
  std::printf(
      "predicted: RMS %.4f m, mean %.3f deg; refined: RMS %.4f m, mean %.3f "
      "deg\n",
      rms_pred, rot_pred / counted * 57.29578, rms_ba,
      rot_ba / counted * 57.29578);
  std::printf("landmarks created %d, retired %d\n", created, retired);
  EXPECT_GT(rms_pred, 0.002);
  EXPECT_LT(rms_ba, 0.001);
  EXPECT_LT(rot_ba / counted * 57.29578, 0.01);
  EXPECT_EQ(retired, 0);
}

}  // namespace
}  // namespace vio
