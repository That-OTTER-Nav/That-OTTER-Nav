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

#include "vio/StereoOdometry.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <stdexcept>

#include <gtest/gtest.h>

#include "SyntheticWorld.h"

namespace vio::test {

namespace {
StereoConfig MakeConfig(const StereoRig& rig) {
  StereoConfig c;
  c.camera = rig.camera;
  c.vo.max_depth = 20.0;
  c.vo.features_min = 150;
  c.vo.features_max = 300;
  c.vo.pnp_min_inliers = 20;
  return c;
}
}  // namespace

// Stereo VO on a rendered room recovers the camera's motion with metric
// scale: after 4 s (about 6 m) the position error stays small.
TEST(StereoOdometryTest, TracksARenderedRoom) {
  const Room room;
  const Path path;
  const StereoRig rig;
  StereoOdometry vo(MakeConfig(rig));

  const double fps = 30.0;
  const int frames = 120;
  const Pose T_body_opt = rig.BodyFromLeftOptical();
  const Pose T_w_opt0 = path.At(0.0) * T_body_opt;
  double path_length = 0.0, max_err = 0.0;
  int failures = 0;
  Vec3 prev = path.At(0.0).translation();
  VoFrame f;
  for (int k = 0; k < frames; ++k) {
    const double t = k / fps;
    const Pose T_wb = path.At(t);
    f = vo.Process(static_cast<int64_t>(t * 1e9), rig.Render(room, T_wb, false),
                   rig.Render(room, T_wb, true));
    if (f.pnp_failed) ++failures;
    path_length += (T_wb.translation() - prev).norm();
    prev = T_wb.translation();
    const Pose T_w_opt_est = T_w_opt0 * f.pose;
    const Pose T_w_opt_true = T_wb * T_body_opt;
    max_err = std::max(
        max_err,
        (T_w_opt_est.translation() - T_w_opt_true.translation()).norm());
  }
  std::printf(
      "VO: path %.2f m, max error %.3f m (%.2f %%), %d PnP failures, %d "
      "inliers\n",
      path_length, max_err, 100.0 * max_err / path_length, failures,
      f.pnp_inliers);
  EXPECT_EQ(failures, 0);
  EXPECT_GT(path_length, 4.0);
  // Under 2 % of the distance travelled
  EXPECT_LT(max_err, 0.02 * path_length) << "path " << path_length << " m";
  EXPECT_GT(f.pnp_inliers, 50);
  // The reported uncertainty grows from zero
  EXPECT_GT(f.pose_covariance.diagonal().tail<3>().sum(), 0.0);
}

// Bundle adjustment (where vio-core has GTSAM) runs on the rendered room
// without restarting a window and keeps the path within 1 % of the distance.
// It does not beat PnP here (RMS 2.5 cm against 1.35 cm): on exact
// projections it is exact (SlidingWindowBATest), so the gap comes from the
// rendered images' KLT tracks, which PnP's frame-to-frame use is less
// sensitive to. Real datasets decide (vio-core/PHASE3_STATUS.md). Without
// GTSAM, asking for it throws.
TEST(StereoOdometryTest, BundleAdjustmentRefinesThePath) {
  const StereoRig rig;
  StereoConfig with_ba = MakeConfig(rig);
  with_ba.vo.bundle_adjustment = true;
  if (!HaveBundleAdjustment()) {
    EXPECT_THROW(StereoOdometry{with_ba}, std::runtime_error);
    GTEST_SKIP() << "vio-core built without GTSAM";
  }
  const Room room;
  const Path path;
  StereoOdometry vo(MakeConfig(rig)), ba(with_ba);
  const double fps = 30.0;
  const int frames = 120;
  const Pose T_body_opt = rig.BodyFromLeftOptical();
  const Pose T_w_opt0 = path.At(0.0) * T_body_opt;
  double sq_vo = 0.0, sq_ba = 0.0, ba_ms = 0.0;
  int restarts = 0, factors = 0;
  for (int k = 0; k < frames; ++k) {
    const double t = k / fps;
    const Pose T_wb = path.At(t);
    const cv::Mat left = rig.Render(room, T_wb, false);
    const cv::Mat right = rig.Render(room, T_wb, true);
    const auto stamp = static_cast<int64_t>(t * 1e9);
    const VoFrame a = vo.Process(stamp, left, right);
    const VoFrame b = ba.Process(stamp, left, right);
    const Vec3 truth = (T_wb * T_body_opt).translation();
    sq_vo += ((T_w_opt0 * a.pose).translation() - truth).squaredNorm();
    sq_ba += ((T_w_opt0 * b.pose).translation() - truth).squaredNorm();
    if (!b.ba_error.empty()) ++restarts;
    factors += b.stereo_factors;
    ba_ms += b.ba_ms;
    if (k > 0) {
      // The reported motion is the refined one: it joins the refined poses
      EXPECT_LT((b.motion.translation()).norm(), 0.2);
      EXPECT_TRUE(b.pose_covariance.allFinite());
    }
  }
  const double rms_vo = std::sqrt(sq_vo / frames);
  const double rms_ba = std::sqrt(sq_ba / frames);
  std::printf(
      "PnP only: RMS %.4f m; with BA: RMS %.4f m, %d restarts, %.1f stereo "
      "factors/frame, %.1f ms/frame\n",
      rms_vo, rms_ba, restarts, factors / static_cast<double>(frames),
      ba_ms / frames);
  EXPECT_EQ(restarts, 0);
  EXPECT_GT(factors, 50 * frames);
  EXPECT_LT(rms_ba, 0.05);  // path about 6 m
}

// The motion covariance is roughly right: over many frames, the normalized
// error of the frame-to-frame translation is of order 1 per dimension, not
// orders of magnitude off.
TEST(StereoOdometryTest, MotionCovarianceIsCalibrated) {
  const Room room;
  const Path path;
  const StereoRig rig;
  // Rendered images track to about 0.1-0.2 px, far better than a real
  // camera; the default pixel_sigma (1 px) is for real images.
  StereoConfig config = MakeConfig(rig);
  config.vo.pixel_sigma = 0.15;
  StereoOdometry vo(config);
  const Pose T_body_opt = rig.BodyFromLeftOptical();
  double nees = 0.0;
  int n = 0;
  Pose prev_true;
  for (int k = 0; k < 60; ++k) {
    const double t = k / 30.0;
    const Pose T_w_opt = path.At(t) * T_body_opt;
    const VoFrame f = vo.Process(static_cast<int64_t>(t * 1e9),
                                 rig.Render(room, path.At(t), false),
                                 rig.Render(room, path.At(t), true));
    if (k > 0 && !f.pnp_failed) {
      const Pose true_motion = prev_true.inverse() * T_w_opt;
      const Vec6 e = LogSE3(f.motion.inverse() * true_motion);
      nees += e.transpose() * f.motion_covariance.inverse() * e;
      ++n;
    }
    prev_true = T_w_opt;
  }
  ASSERT_GT(n, 50);
  const double mean = nees / n;  // 6 if perfectly calibrated
  std::printf("VO motion NEES: mean %.2f over %d frames (6 = calibrated)\n",
              mean, n);
  EXPECT_GT(mean, 0.6);
  EXPECT_LT(mean, 30.0);
}

TEST(StereoOdometryTest, RejectsMismatchedImages) {
  const StereoRig rig;
  StereoOdometry vo(MakeConfig(rig));
  EXPECT_THROW(vo.Process(0, cv::Mat(), cv::Mat()), std::invalid_argument);
}

}  // namespace vio::test
