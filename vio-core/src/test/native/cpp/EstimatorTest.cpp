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

#include "vio/Estimator.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>

#include "SyntheticWorld.h"

namespace vio {
namespace {

using Mode = EstimatorOptions::Mode;

constexpr double kFps = 30.0;
constexpr int kFrames = 40;
constexpr double kTagSize = 0.6;
constexpr int64_t kSecond_ns = 1'000'000'000;

int64_t Ns(double t) {
  return kSecond_ns + static_cast<int64_t>(std::llround(t * 1e9));
}

// The robot's drive through the room, with a tag that hangs ahead of it in
// chosen frames only. It is off its place on the map, so that using it shows.
struct Scene {
  test::Room room;
  test::Path path;
  test::StereoRig rig;
  Pose T_world_tag = Pose::Identity();
  std::vector<cv::Mat> left, right;
  cv::Mat marker;

  Scene() {
    // 2.5 m ahead of the camera in the middle of the run, facing it
    const Pose cam = path.At(kFrames / 2 / kFps) * rig.T_body_camera;
    T_world_tag.linear() =
        cam.linear() * ExpSO3(Vec3(0, 0, 3.14159265358979 + 0.4));
    T_world_tag.translation() = cam * Vec3(2.5, 0, 0);
    cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11)
        .generateImageMarker(3, 80, marker, 1);
    // OpenCV draws this family upside down from the AprilTag library's view
    cv::rotate(marker, marker, cv::ROTATE_180);
    cv::copyMakeBorder(marker, marker, 10, 10, 10, 10, cv::BORDER_CONSTANT,
                       cv::Scalar(255));
    for (int k = 0; k < kFrames; ++k) {
      left.push_back(rig.Render(room, path.At(k / kFps), false));
      right.push_back(rig.Render(room, path.At(k / kFps), true));
    }
  }

  // The left image of frame k, with the tag
  cv::Mat WithTag(int k) const {
    const Pose T_cam_tag =
        (path.At(k / kFps) * rig.BodyFromLeftOptical()).inverse() * T_world_tag;
    const double h = kTagSize / 2 * 100 / 80;  // with the white border
    // The marker's corners from the top left on, seen from its front
    const Vec3 corners[4] = {Vec3(0, -h, h), Vec3(0, h, h), Vec3(0, h, -h),
                             Vec3(0, -h, -h)};
    std::vector<cv::Point2f> to;
    for (const Vec3& c : corners) {
      const Vec3 p = T_cam_tag * c;
      to.emplace_back(
          static_cast<float>(rig.camera.fx * p.x() / p.z() + rig.camera.cx),
          static_cast<float>(rig.camera.fy * p.y() / p.z() + rig.camera.cy));
    }
    const std::vector<cv::Point2f> from = {
        {-0.5f, -0.5f}, {99.5f, -0.5f}, {99.5f, 99.5f}, {-0.5f, 99.5f}};
    cv::Mat image = left[k].clone();
    cv::warpPerspective(marker, image, cv::getPerspectiveTransform(from, to),
                        image.size(), cv::INTER_LINEAR, cv::BORDER_TRANSPARENT);
    return image;
  }

  EurocSensor Camera(bool is_right) const {
    EurocSensor s;
    const StereoCamera& c = rig.camera;
    s.sensor_type = "camera";
    s.width = c.width;
    s.height = c.height;
    s.intrinsics = {c.fx, c.fy, c.cx, c.cy};
    s.distortion_coefficients = {0, 0, 0, 0};
    s.T_BS = rig.BodyFromLeftOptical();
    if (is_right) {
      s.T_BS.translation() += s.T_BS.linear() * Vec3(c.baseline, 0, 0);
    }
    return s;
  }

  std::unique_ptr<Estimator> Make(
      Mode mode, EstimatorOptions::Background background,
      bool map_reuse = false, int tracking_width = 0,
      const InertialWindow::Options* tight = nullptr) const {
    EstimatorOptions o;
    o.mode = mode;
    o.vo.pixel_sigma = 0.15;
    o.map_reuse = map_reuse;
    o.tracking_width = tracking_width;
    o.background = background;
    o.tight = tight != nullptr;
    if (tight) o.window = *tight;
    Pose on_map = T_world_tag;
    on_map.translation() += Vec3(0.05, -0.04, 0.0);
    auto e = std::make_unique<Estimator>(
        Camera(false), Camera(true), o,
        std::make_unique<TagLocalizer>(std::map<int, Pose>{{3, on_map}},
                                       kTagSize, Camera(false)));
    const Pose start = path.At(0);
    e->StartAt(
        Ns(0), start,
        (path.At(1e-3).translation() - path.At(-1e-3).translation()) / 2e-3);
    e->SetFieldPose(start, 0.1, 0.05);
    return e;
  }

  void AddImu(Estimator* e, int k) const {
    // Readings from the last frame's time to this one's
    for (int i = (k - 1) * 10 + 1; i <= k * 10; ++i) {
      const double t = i / (10 * kFps);
      ImuSample s;
      s.timestamp_ns = Ns(t);
      s.has_gyro = s.has_accel = true;
      s.gyro = path.AngularVelocityBody(t);
      s.accel = SpecificForce(path.At(t).linear(), path.AccelerationWorld(t));
      e->AddImu(s);
    }
  }
};

const Scene& TheScene() {
  static const Scene scene;
  return scene;
}

struct Outcome {
  std::vector<EstimatorFrame> frames;
  int applied = 0;
};

Outcome Drive(Estimator* e, const std::set<int>& tag_frames, Mode mode) {
  const Scene& s = TheScene();
  Outcome run;
  for (int k = 0; k < kFrames; ++k) {
    if (mode == Mode::kVio) s.AddImu(e, k);
    cv::Mat left = tag_frames.contains(k) ? s.WithTag(k) : s.left[k].clone();
    cv::Mat right = s.right[k].clone();
    run.frames.push_back(e->Process(Ns(k / kFps), left, right));
    // The caller's images are its own again
    left.setTo(0);
    right.setTo(0);
    const auto& tags = run.frames.back().tags;
    if (tags && tags->update == UpdateResult::kApplied) ++run.applied;
  }
  return run;
}

double Metres(const EstimatorFrame& a, const EstimatorFrame& b) {
  return (a.T_world_body.translation() - b.T_world_body.translation()).norm();
}

// A tag that comes in late must leave the filter where it would have been with
// the tag on time, and until then nothing may know of it
TEST(EstimatorTest, ALateTagCountsLikeOneOnTime) {
  // 90 ms: three frames late, and one frame in three is looked at
  const std::set<int> tag_frames = {15, 18, 21, 24};
  for (const Mode mode : {Mode::kVo, Mode::kVio}) {
    const Outcome on_time =
        Drive(TheScene().Make(mode, {}).get(), tag_frames, mode);
    const Outcome late =
        Drive(TheScene().Make(mode, {true, 90.0, 0.0}).get(), tag_frames, mode);
    const Outcome never = Drive(TheScene().Make(mode, {}).get(), {}, mode);
    ASSERT_EQ(on_time.applied, 4);
    EXPECT_EQ(late.applied, 4);
    // Mode b also steers the tracker by the filter, so by the late tag: its
    // tracks differ a little
    const double same = mode == Mode::kVo ? 1e-9 : 2e-3;
    EXPECT_LT(Metres(late.frames[14], never.frames[14]), same);
    EXPECT_GT(Metres(on_time.frames[17], never.frames[17]), 0.01);
    // The tag is part of the images from frame 15 on, so of VO too, but the
    // filter does not use it before frame 18
    EXPECT_LT(Metres(late.frames[17], never.frames[17]),
              0.5 * Metres(on_time.frames[17], never.frames[17]));
    ASSERT_TRUE(late.frames[18].tags);
    EXPECT_EQ(late.frames[18].tags->stamp_ns, Ns(15 / kFps));
    for (int k = 27; k < kFrames; ++k) {
      EXPECT_LT(Metres(late.frames[k], on_time.frames[k]), same) << k;
      EXPECT_LT(
          (late.frames[k].covariance - on_time.frames[k].covariance).norm(),
          0.01 * on_time.frames[k].covariance.norm() + same * same)
          << k;
    }
  }
}

// Tags that someone else found count like its own, and are not looked for again
TEST(EstimatorTest, GivenTagsCountLikeItsOwn) {
  const Scene& s = TheScene();
  const std::set<int> tag_frames = {15, 18, 21, 24};
  const TagLocalizer finder({{3, s.T_world_tag}}, kTagSize, s.Camera(false));
  for (const Mode mode : {Mode::kVo, Mode::kVio}) {
    const Outcome on_time = Drive(s.Make(mode, {}).get(), tag_frames, mode);
    // Before their image, and four images after it
    for (const int late : {0, 4}) {
      auto e = s.Make(mode, {true, 30.0, 0.0});
      int applied = 0;
      for (int k = 0; k < kFrames; ++k) {
        if (mode == Mode::kVio) s.AddImu(e.get(), k);
        const int seen = k - late;
        if (seen >= 0 && seen % 3 == 0) {
          // Nothing found counts as an answer too
          e->AddTags(Ns(seen / kFps), tag_frames.contains(seen)
                                          ? finder.Detect(s.WithTag(seen))
                                          : std::vector<TagDetection>{});
        }
        const EstimatorFrame f =
            e->Process(Ns(k / kFps),
                       tag_frames.contains(k) ? s.WithTag(k) : s.left[k],
                       s.right[k]);
        if (f.tags && f.tags->update == UpdateResult::kApplied) {
          ++applied;
          EXPECT_EQ(f.tags->stamp_ns, Ns(seen / kFps));
          EXPECT_EQ(f.tags->detect_ms, 0.0) << "looked for it itself";
        }
        if (k >= 24 + late) {
          EXPECT_LT(Metres(f, on_time.frames[k]),
                    mode == Mode::kVo ? 1e-9 : 2e-3)
              << late << " " << k;
        }
      }
      EXPECT_EQ(applied, 4) << late;
    }
  }
}

// When they stop coming, it looks for tags itself again
TEST(EstimatorTest, LooksForTagsWhenNoneAreGiven) {
  const Scene& s = TheScene();
  auto e = s.Make(Mode::kVo, {true, 30.0, 0.0});
  e->AddTags(Ns(0), {});
  int before = 0, after = 0;
  for (int k = 0; k < kFrames; ++k) {
    const EstimatorFrame f =
        e->Process(Ns(k / kFps), s.WithTag(k), s.right[k]);
    if (!f.tags || f.tags->detections.empty()) continue;
    ++(Ns(k / kFps) <= Estimator::kTagsLate_ns ? before : after);
  }
  EXPECT_EQ(before, 0);
  EXPECT_GT(after, 0);
}

// The tracking's size is its own: the tags are found as in the full image
// A tag in the first image comes in after the next images have shown that the
// start was in motion: going back to it must not lose that
TEST(EstimatorTest, ALateTagKeepsTheStartInMotion) {
  const Scene& s = TheScene();
  auto run = [&](EstimatorOptions::Background background, double tilt) {
    EstimatorOptions o;
    o.mode = Mode::kVio;
    o.vo.pixel_sigma = 0.15;
    o.map_reuse = false;
    o.background = background;
    o.imu.moving_start_tilt = tilt;
    Estimator e(
        s.Camera(false), s.Camera(true), o,
        std::make_unique<TagLocalizer>(std::map<int, Pose>{{3, s.T_world_tag}},
                                       kTagSize, s.Camera(false)));
    for (int k = -6; k <= 0; ++k) s.AddImu(&e, k);
    EXPECT_TRUE(e.Start(Ns(0)));
    std::vector<EstimatorFrame> frames;
    for (int k = 0; k < 12; ++k) {
      if (k > 0) s.AddImu(&e, k);
      frames.push_back(e.Process(
          Ns(k / kFps), k == 0 ? s.WithTag(0) : s.left[k], s.right[k]));
    }
    return frames;
  };
  const auto on_time = run({}, 0.2);
  const auto late = run({true, 90.0, 0.0}, 0.2);
  const auto off = run({}, 0.0);
  ASSERT_EQ(on_time[0].tags->update, UpdateResult::kRelocalized);
  ASSERT_TRUE(late[3].tags);
  ASSERT_EQ(late[3].tags->update, UpdateResult::kRelocalized);
  EXPECT_GT(on_time[1].tilt_sigma, 0.15);
  EXPECT_LT(off[1].tilt_sigma, 0.1);
  for (int k = 3; k < 12; ++k) {
    EXPECT_NEAR(late[k].tilt_sigma, on_time[k].tilt_sigma,
                0.02 * on_time[k].tilt_sigma)
        << k;
    EXPECT_LT(Metres(late[k], on_time[k]), 5e-3) << k;
  }
}

// Starting in motion on a slope, "level" is wrong. A tag seen before that shows
// keeps its say, also when it comes in late.
TEST(EstimatorTest, ATagKnowsTheSlopeBetterThanTheLevel) {
  const Scene& s = TheScene();
  const Vec3 true_up = s.path.At(1 / kFps).linear().transpose() * Vec3::UnitZ();
  const Vec3 level = ExpSO3(0.26 * true_up.unitOrthogonal()) * true_up;
  auto tilt_error = [&](EstimatorOptions::Background background, bool tag,
                        int frame) {
    EstimatorOptions o;
    o.mode = Mode::kVio;
    o.vo.pixel_sigma = 0.15;
    o.map_reuse = false;
    o.background = background;
    o.level_up = level;
    Estimator e(
        s.Camera(false), s.Camera(true), o,
        std::make_unique<TagLocalizer>(std::map<int, Pose>{{3, s.T_world_tag}},
                                       kTagSize, s.Camera(false)));
    for (int k = -6; k <= 0; ++k) s.AddImu(&e, k);
    EXPECT_TRUE(e.Start(Ns(0)));
    EstimatorFrame f;
    for (int k = 0; k <= frame; ++k) {
      if (k > 0) s.AddImu(&e, k);
      f = e.Process(Ns(k / kFps), k == 0 && tag ? s.WithTag(0) : s.left[k],
                    s.right[k]);
    }
    const Vec3 up = f.T_world_body.linear().transpose() * Vec3::UnitZ();
    const Vec3 truth =
        s.path.At(frame / kFps).linear().transpose() * Vec3::UnitZ();
    return std::atan2(up.cross(truth).norm(), up.dot(truth));
  };
  EXPECT_NEAR(tilt_error({}, false, 1), 0.26, 0.03);
  EXPECT_LT(tilt_error({}, true, 1), 0.06);
  EXPECT_LT(tilt_error({true, 90.0, 0.0}, true, 3), 0.06);
}

TEST(EstimatorTest, TracksOnSmallImagesWithTagsAtFullSize) {
  const std::set<int> tag_frames = {15, 18, 21, 24};
  for (const Mode mode : {Mode::kVo, Mode::kVio}) {
    auto e = TheScene().Make(mode, {}, false, 188);
    EXPECT_EQ(e->rectifier().camera().width, 188);
    const Outcome half = Drive(e.get(), tag_frames, mode);
    const Outcome full =
        Drive(TheScene().Make(mode, {}).get(), tag_frames, mode);
    EXPECT_EQ(half.applied, 4);
    for (const int k : tag_frames) {
      const auto& a = half.frames[k].tags;
      const auto& b = full.frames[k].tags;
      ASSERT_TRUE(a && b);
      ASSERT_EQ(a->detections.size(), 1u);
      ASSERT_EQ(b->detections.size(), 1u);
      EXPECT_EQ(a->detections[0].corners, b->detections[0].corners);
    }
    // The tag's place on the map is off by 6 cm
    EXPECT_LT(Metres(half.frames.back(), full.frames.back()), 0.05);
  }
}

// Threads that take as long as they do: nothing hangs, breaks or drifts
TEST(EstimatorTest, RunsBesideItsThreads) {
  const Scene& s = TheScene();
  std::set<int> tag_frames;
  for (int k = 10; k < 30; ++k) tag_frames.insert(k);
  for (const Mode mode : {Mode::kVo, Mode::kVio}) {
    const InertialWindow::Options w;
    auto e = s.Make(mode, {true, 0.0, 0.0}, true, 0,
                    mode == Mode::kVio ? &w : nullptr);
    const Outcome run = Drive(e.get(), tag_frames, mode);
    EXPECT_LT((run.frames.back().T_world_body.translation() -
               s.path.At((kFrames - 1) / kFps).translation())
                  .norm(),
              0.12);
    EXPECT_GE(e->mapSize(), 1u);
    e.reset();  // with work still going on
  }
}

// The window's motions arrive late, between tags: the filter must end up where
// it would have with both on time
TEST(EstimatorTest, ALateTightSolveCountsLikeOneOnTime) {
  const std::set<int> tag_frames = {15, 18, 21, 24};
  InertialWindow::Options w;
  w.after_tags_s = 0.0;  // with tags too
  const auto run = [&](EstimatorOptions::Background background,
                       const InertialWindow::Options* tight) {
    return Drive(TheScene().Make(Mode::kVio, background, false, 0, tight).get(),
                 tag_frames, Mode::kVio);
  };
  const auto solves = [](const Outcome& o) {
    return std::count_if(o.frames.begin(), o.frames.end(),
                         [](const EstimatorFrame& f) { return f.tight; });
  };
  const Outcome on_time = run({}, &w);
  const Outcome late = run({true, 30.0, 0.0, 60.0}, &w);
  const Outcome loose = run({}, nullptr);
  EXPECT_GE(solves(on_time), 5);
  EXPECT_GE(solves(late), 5);
  EXPECT_EQ(solves(loose), 0);
  EXPECT_EQ(on_time.applied, 4);
  EXPECT_EQ(late.applied, 4);
  EXPECT_GT(Metres(on_time.frames.back(), loose.frames.back()), 1e-6);
  for (int k = 0; k < kFrames; ++k) {
    EXPECT_FALSE(on_time.frames[k].tight_refused) << k;
    if (k < 27) continue;  // the last tag is still on its way
    EXPECT_LT(Metres(late.frames[k], on_time.frames[k]), 5e-3) << k;
  }

  // Left to itself, it rests from the first tag on, and begins again once none
  // has been seen for a while
  w.after_tags_s = 0.1;
  for (const EstimatorOptions::Background& background :
       {EstimatorOptions::Background{},
        EstimatorOptions::Background{true, 30.0, 0.0, 60.0}}) {
    const Outcome rests = run(background, &w);
    const auto any = [&](int from, int to) {
      return std::any_of(rests.frames.begin() + from, rests.frames.begin() + to,
                         [](const EstimatorFrame& f) { return f.tight; });
    };
    EXPECT_TRUE(any(0, 15)) << background.on;
    EXPECT_FALSE(any(17, 27)) << background.on;
    EXPECT_TRUE(any(27, kFrames)) << background.on;
  }
  w.after_tags_s = 0.0;

  // One that is never believed changes nothing
  w.max_turn_error_dps = w.max_speed_error = 0.0;
  const Outcome refused = run({}, &w);
  EXPECT_EQ(solves(refused), 0);
  EXPECT_TRUE(std::any_of(refused.frames.begin(), refused.frames.end(),
                          [](const auto& f) { return f.tight_refused; }));
  EXPECT_LT(Metres(refused.frames.back(), loose.frames.back()), 1e-9);
}

// What was found before the filter was placed anew says nothing about it now
TEST(EstimatorTest, ANewPlaceDropsWhatIsStillBeingLookedFor) {
  const Scene& s = TheScene();
  auto e = s.Make(Mode::kVo, {true, 90.0, 60.0}, true);
  Pose elsewhere = Pose::Identity();
  elsewhere.translation() = Vec3(20, 10, 0);
  Pose last = elsewhere;
  for (int k = 0; k < 24; ++k) {
    if (k == 17) e->SetFieldPose(elsewhere, 0.05, 0.02);
    const EstimatorFrame f = e->Process(
        Ns(k / kFps), k == 15 ? s.WithTag(k) : s.left[k], s.right[k]);
    if (k < 17) continue;
    EXPECT_FALSE(f.tags && f.tags->update) << k;
    EXPECT_LT((f.T_world_body.translation() - last.translation()).norm(), 0.15);
    last = f.T_world_body;
  }
}

// The views a filter remembers correct it the same way from another thread
TEST(EstimatorTest, RemembersViewsBesideVio) {
  const Scene& s = TheScene();
  for (const bool background : {false, true}) {
    auto e = s.Make(Mode::kVo, {background, 30.0, 60.0, 0.0, {0}}, true);
    int updates = 0;
    // The same second of driving, back and forth
    for (int i = 0; i < 260; ++i) {
      const int phase = i % 60;
      const int k = phase < 30 ? phase : 60 - phase;
      const EstimatorFrame f = e->Process(Ns(i / kFps), s.left[k], s.right[k]);
      if (f.map_update == UpdateResult::kApplied) ++updates;
      EXPECT_LT(
          (f.T_world_body.translation() - s.path.At(k / kFps).translation())
              .norm(),
          0.1)
          << background << i;
    }
    EXPECT_GT(updates, 3) << background;
  }
}

}  // namespace
}  // namespace vio
