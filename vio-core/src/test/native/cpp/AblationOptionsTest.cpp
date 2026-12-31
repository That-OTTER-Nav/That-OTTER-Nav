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

// The VoConfig options the ablation study switches (devTools/bench/ABLATION.md)

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include "SyntheticWorld.h"
#include "vio/StereoOdometry.h"
#include "vio/frontend/PatchFlow.h"
#include "vio/map/KeyframeMap.h"

namespace vio::test {

namespace {
// Every option off, so that each test sees only the one it turns on
StereoConfig MakeConfig(const StereoRig& rig) {
  StereoConfig c;
  c.vo = VoConfig::StereoVo();
  c.camera = rig.camera;
  c.vo.max_depth = 20.0;
  c.vo.features_min = 150;
  c.vo.features_max = 300;
  c.vo.pnp_min_inliers = 20;
  return c;
}

// Largest position error over a run in the rendered room, and PnP failures
struct Outcome {
  double max_err = 0.0;
  int failures = 0;
  Pose last = Pose::Identity();
};
Outcome Drive(const StereoConfig& config, int frames, int row_offset = 0) {
  const Room room;
  const Path path;
  const StereoRig rig;
  StereoOdometry vo(config);
  const Pose X = rig.BodyFromLeftOptical();
  const Pose start = path.At(0.0) * X;
  Outcome out;
  for (int k = 0; k < frames; ++k) {
    const double t = k / 30.0;
    const Pose truth = path.At(t) * X;
    cv::Mat right = rig.Render(room, path.At(t), true);
    if (row_offset != 0) {
      const cv::Mat shift =
          (cv::Mat_<double>(2, 3) << 1, 0, 0, 0, 1, row_offset);
      cv::warpAffine(right.clone(), right, shift, right.size(),
                     cv::INTER_NEAREST, cv::BORDER_REPLICATE);
    }
    const VoFrame f = vo.Process(static_cast<int64_t>(t * 1e9),
                                 rig.Render(room, path.At(t), false), right);
    if (f.pnp_failed) ++out.failures;
    out.last = f.pose;
    out.max_err =
        std::max(out.max_err,
                 ((start * f.pose).translation() - truth.translation()).norm());
  }
  return out;
}
}  // namespace

TEST(AblationOptionsTest, SetFindsEveryKindOfField) {
  VoConfig c;
  EXPECT_TRUE(c.Set("stereo_autocal", 1));
  EXPECT_TRUE(c.stereo_autocal);
  EXPECT_TRUE(c.Set("klt_window", 15));
  EXPECT_EQ(c.klt_window, 15);
  EXPECT_TRUE(c.Set("ransac_px", 1.25));
  EXPECT_EQ(c.ransac_px, 1.25);
  EXPECT_FALSE(c.Set("no_such_field", 1));
  c.klt_window = 14;
  EXPECT_THROW(c.Validate(), std::invalid_argument);
}

TEST(AblationOptionsTest, StereoVoTurnsEveryOptionOff) {
  const VoConfig c = VoConfig::StereoVo();
  c.Validate();
  EXPECT_EQ(c.features_min, 300);
  EXPECT_EQ(c.features_max, 700);
  EXPECT_FALSE(c.stereo_autocal || c.grid_detection || c.clahe ||
               c.predict_flow || c.robust_pose || c.local_map ||
               c.share_pyramids || c.refresh_depthless || c.patch_flow ||
               c.stereo_rescue || c.bundle_adjustment);
}

// Known pitch and roll, with noise and a tenth of the matches wrong
TEST(AblationOptionsTest, EpipolarCalibratorFindsPitchAndRoll) {
  StereoCamera camera{450, 450, 376, 240, 0.11, 752, 480};
  const double pitch = 0.004, roll = -0.002;
  EpipolarCalibrator calibrator(camera);
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> x(20, 730), y(20, 460), wrong(-10, 10);
  std::normal_distribution<float> noise(0, 0.2f);
  for (int frame = 0; frame < 20; ++frame) {
    std::vector<cv::Point2f> left, right;
    for (int i = 0; i < 100; ++i) {
      const cv::Point2f r(x(rng), y(rng));
      const double u = (r.x - camera.cx) / camera.fx;
      const double v = (r.y - camera.cy) / camera.fy;
      const double dv = camera.fy * (pitch * (1 + v * v) + roll * u);
      left.emplace_back(r.x + 20, r.y + static_cast<float>(dv) + noise(rng) +
                                      (i % 10 == 0 ? wrong(rng) : 0.0f));
      right.push_back(r);
    }
    calibrator.Update(left, right);
  }
  EXPECT_NEAR(calibrator.pitch(), pitch, 1e-4);
  EXPECT_NEAR(calibrator.roll(), roll, 1e-4);
}

// A right image 3 px low (a bumped camera) ruins plain stereo; autocal keeps
// it working
TEST(AblationOptionsTest, AutocalSurvivesABumpedCamera) {
  StereoConfig config = MakeConfig(StereoRig{});
  const Outcome plain = Drive(config, 60, 3);
  config.vo.stereo_autocal = true;
  const Outcome fixed = Drive(config, 60, 3);
  EXPECT_GT(plain.failures, 30);
  EXPECT_EQ(fixed.failures, 0);
  EXPECT_LT(fixed.max_err, 0.06);
}

TEST(AblationOptionsTest, SharedPyramidsChangeNothing) {
  StereoConfig config = MakeConfig(StereoRig{});
  const Outcome plain = Drive(config, 40);
  config.vo.share_pyramids = true;
  const Outcome shared = Drive(config, 40);
  EXPECT_LT((plain.last.matrix() - shared.last.matrix()).norm(), 1e-12);
}

TEST(AblationOptionsTest, EachOptionTracksTheRoom) {
  for (const std::string name : {"grid_detection", "clahe", "predict_flow",
                                 "robust_pose", "local_map", "patch_flow"}) {
    StereoConfig config = MakeConfig(StereoRig{});
    ASSERT_TRUE(config.vo.Set(name, 1));
    const Outcome run = Drive(config, 120);
    std::printf("%s: max error %.4f m\n", name.c_str(), run.max_err);
    EXPECT_EQ(run.failures, 0) << name;
    EXPECT_LT(run.max_err, 0.12) << name;
  }
}

// A camera at rest whose first corners all lie where the right image is blank:
// enough tracks survive that no new corners are looked for, and none has depth
TEST(AblationOptionsTest, RefreshReplacesTracksWithoutDepth) {
  const Room room;
  const Path path;
  const StereoRig rig;
  const cv::Mat left = rig.Render(room, path.At(0.0), false);
  cv::Mat right = rig.Render(room, path.At(0.0), true);
  right.colRange(0, 200).setTo(cv::mean(right));
  cv::Mat first = left.clone();
  first.colRange(180, first.cols).setTo(cv::mean(left));
  for (const bool refresh : {false, true}) {
    StereoConfig config = MakeConfig(rig);
    config.vo.features_min = 50;
    config.vo.refresh_depthless = refresh;
    StereoOdometry vo(config);
    vo.Process(0, first, right);
    int failures = 0;
    for (int k = 1; k <= 30; ++k) {
      if (vo.Process(k * 33'000'000LL, left, right).pnp_failed) ++failures;
    }
    if (refresh) {
      EXPECT_LE(failures, 11);  // refreshed by frame 10
    } else {
      EXPECT_EQ(failures, 30);
    }
  }
}

// A shift, a turn and a darker second image all at once
TEST(AblationOptionsTest, PatchFlowFollowsShiftTurnAndGain) {
  cv::Mat image(480, 640, CV_8UC1);
  cv::RNG rng(5);
  rng.fill(image, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(image, image, cv::Size(0, 0), 3.0);
  cv::normalize(image, image, 20, 235, cv::NORM_MINMAX);
  const cv::Mat warp =
      (cv::Mat_<double>(2, 3) << std::cos(0.05), -std::sin(0.05), 14.3,
       std::sin(0.05), std::cos(0.05), -9.6);
  cv::Mat moved;
  cv::warpAffine(image, moved, warp, image.size(), cv::INTER_LINEAR,
                 cv::BORDER_REFLECT);
  moved.convertTo(moved, CV_8UC1, 0.6);
  std::vector<cv::Point2f> from;
  for (float y = 100; y < 400; y += 40) {
    for (float x = 100; x < 560; x += 40) from.emplace_back(x + 0.3f, y);
  }
  std::vector<cv::Point2f> to = from, truth;
  cv::transform(from, truth, warp);
  std::vector<uchar> ok;
  PatchFlow(image, moved, from, to, ok, 3);
  std::vector<double> error;
  for (size_t i = 0; i < from.size(); ++i) {
    error.push_back(ok[i] ? cv::norm(to[i] - truth[i]) : 1e9);
  }
  std::sort(error.begin(), error.end());
  EXPECT_LT(error[error.size() / 2], 0.05);
  EXPECT_LT(error[error.size() * 9 / 10], 0.2);

  // Off the image and without texture: refused, not guessed
  std::vector<cv::Point2f> edge{{3, 3}};
  std::vector<cv::Point2f> found = edge;
  PatchFlow(image, moved, edge, found, ok, 0);
  EXPECT_EQ(ok[0], 0);
  const cv::Mat flat(480, 640, CV_8UC1, cv::Scalar(90));
  found = from;
  PatchFlow(flat, flat, from, found, ok, 3);
  EXPECT_EQ(cv::countNonZero(ok), 0);
}

// 130 px of disparity: 0.38 m away on EuRoC's cameras
TEST(AblationOptionsTest, RescueFindsNearObjects) {
  cv::Mat left(480, 752, CV_8UC1);
  cv::RNG rng(9);
  rng.fill(left, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(left, left, cv::Size(0, 0), 3.0);
  cv::normalize(left, left, 20, 235, cv::NORM_MINMAX);
  cv::Mat right;
  const cv::Mat shift = (cv::Mat_<double>(2, 3) << 1, 0, -130, 0, 1, 0);
  cv::warpAffine(left, right, shift, left.size(), cv::INTER_LINEAR,
                 cv::BORDER_REFLECT);
  std::vector<cv::Point2f> points;
  for (float y = 60; y < 420; y += 30) {
    for (float x = 220; x < 700; x += 30) points.emplace_back(x, y);
  }
  const StereoCamera camera{450, 450, 376, 240, 0.11, 752, 480};
  for (const bool patch : {false, true}) {
    VoConfig config;
    config.patch_flow = patch;
    const auto count = [&](bool rescue, size_t enough = 1000) {
      config.stereo_rescue = rescue;
      const StereoMatches m =
          StereoMatcher(camera, config).Match(left, right, points, enough);
      int right_ones = 0;
      for (size_t i = 0; i < points.size(); ++i) {
        if (std::abs(points[i].x - m.right_u[i] - 130) < 0.5) ++right_ones;
      }
      return right_ones;
    };
    const int all = static_cast<int>(points.size());
    EXPECT_LT(count(false), all / 4) << "patch_flow " << patch;
    EXPECT_GT(count(true), all * 9 / 10) << "patch_flow " << patch;
    // Not when it has enough without
    EXPECT_EQ(count(true, 0), count(false)) << "patch_flow " << patch;
    EXPECT_EQ(count(true, all / 4), count(true)) << "patch_flow " << patch;
  }
}

// Seen again after min_age_s with a drifted estimate, a stored view gives the
// true pose back
TEST(AblationOptionsTest, KeyframeMapCorrectsDrift) {
  const Room room;
  const Path path;
  const StereoRig rig;
  StereoMatcher matcher(rig.camera, 80.0);
  KeyframeMap map(rig.camera, KeyframeMap::Options{});
  const Pose X = rig.BodyFromLeftOptical();
  const Pose first = path.At(0.0) * X;
  EXPECT_FALSE(map.Process(0, rig.Render(room, path.At(0.0), false),
                           rig.Render(room, path.At(0.0), true), matcher,
                           first));
  ASSERT_EQ(map.size(), 1u);

  const Pose now = path.At(0.1);
  Pose drifted = now * X;
  drifted.translation() += Vec3(0.3, -0.2, 0.1);
  const cv::Mat left = rig.Render(room, now, false);
  const cv::Mat right = rig.Render(room, now, true);
  // Too soon: a young keyframe holds the same drift
  EXPECT_FALSE(map.Process(1'000'000'000, left, right, matcher, drifted));
  const auto m = map.Process(10'000'000'000, left, right, matcher, drifted);
  ASSERT_TRUE(m);
  EXPECT_LT((m->T_world_body.translation() - (now * X).translation()).norm(),
            0.03);
  EXPECT_LT(
      LogSO3(m->T_world_body.linear().transpose() * (now * X).linear()).norm(),
      0.01);
}

// With min_detour, driving straight on is no reason to look a view up, and
// coming back is.
TEST(AblationOptionsTest, KeyframeMapWaitsForAReturn) {
  const StereoRig rig;
  for (const double min_detour : {0.0, 3.0}) {
    KeyframeMap::Options options;
    options.min_detour = min_detour;
    KeyframeMap map(rig.camera, options);
    int64_t t = 0;
    const auto candidates = [&](double x) {
      t += 10'000'000'000;
      Pose T = Pose::Identity();
      T.translation().x() = x;
      const auto job = map.Plan(t, T);
      return job ? job->candidates.size() : 0;
    };
    EXPECT_EQ(candidates(0.0), 0u);
    map.Add({t, Pose::Identity(), 0.0, {}, {}, {}}, Pose::Identity());
    EXPECT_EQ(candidates(0.2), 1u);  // still there
    EXPECT_EQ(candidates(1.0), min_detour > 0.0 ? 0u : 1u);
    EXPECT_EQ(candidates(2.5), min_detour > 0.0 ? 0u : 1u);
    EXPECT_EQ(candidates(0.8), 1u);  // 4.2 m of way, 0.8 m from it
  }
}

}  // namespace vio::test
