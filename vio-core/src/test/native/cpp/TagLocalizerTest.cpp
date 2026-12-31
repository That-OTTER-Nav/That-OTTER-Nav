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

#include "vio/tags/TagLocalizer.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>

#include "vio/Frames.h"

using namespace vio;

namespace {

constexpr double kSize = 0.1651;

// A tag on a wall at x = x0 facing -x (toward a camera on the -x side)
Pose WallTag(double x0, double y, double z, double yaw_deg = 0.0) {
  Pose T = Pose::Identity();
  T.linear() = Eigen::AngleAxisd((180.0 + yaw_deg) * std::numbers::pi / 180.0,
                                 Vec3::UnitZ())
                   .toRotationMatrix();
  T.translation() = Vec3(x0, y, z);
  return T;
}

// Camera looking along world +x from `p`, turned by yaw about z
Pose CameraAt(const Vec3& p, double yaw_deg) {
  Mat3 R;
  R.col(0) = -Vec3::UnitY();  // image right
  R.col(1) = -Vec3::UnitZ();  // image down
  R.col(2) = Vec3::UnitX();   // optical axis
  Pose T = Pose::Identity();
  T.linear() =
      Eigen::AngleAxisd(yaw_deg * std::numbers::pi / 180.0, Vec3::UnitZ())
          .toRotationMatrix() *
      R;
  T.translation() = p;
  return T;
}

EurocSensor Camera(const std::string& model) {
  EurocSensor c;
  c.sensor_type = "camera";
  c.width = 752;
  c.height = 480;
  c.intrinsics = {460.0, 458.0, 367.0, 248.0};
  c.distortion_model = model;
  c.distortion_coefficients =
      model == "equidistant" ? std::vector<double>{0.01, -0.005, 0.002, 0}
                             : std::vector<double>{-0.28, 0.07, 2e-4, 2e-5};
  // Camera 5 cm right of and 3 cm above the body origin, turned 2 deg
  c.T_BS = Pose::Identity();
  c.T_BS.linear() = Eigen::AngleAxisd(0.035, Vec3(0.2, 1, 0.1).normalized())
                        .toRotationMatrix();
  c.T_BS.translation() = Vec3(0.02, -0.05, 0.03);
  return c;
}

std::vector<TagDetection> Project(const TagLocalizer& loc, const Pose& T_wc,
                                  const EurocSensor& cam,
                                  const std::vector<int>& ids) {
  const cv::Matx33d K(cam.intrinsics[0], 0, cam.intrinsics[2], 0,
                      cam.intrinsics[1], cam.intrinsics[3], 0, 0, 1);
  const Pose T_cw = T_wc.inverse();
  std::vector<TagDetection> out;
  for (int id : ids) {
    std::vector<cv::Point3d> pc;
    for (const Vec3& p : loc.Corners(id)) {
      const Vec3 q = T_cw * p;
      pc.emplace_back(q.x(), q.y(), q.z());
    }
    std::vector<cv::Point2d> uv;
    const cv::Mat z = cv::Mat::zeros(3, 1, CV_64F);
    if (cam.distortion_model == "equidistant") {
      cv::fisheye::projectPoints(pc, uv, z, z, K, cam.distortion_coefficients);
    } else {
      cv::projectPoints(pc, z, z, K, cam.distortion_coefficients, uv);
    }
    TagDetection d;
    d.id = id;
    for (int i = 0; i < 4; ++i) d.corners[i] = uv[i];
    out.push_back(d);
  }
  return out;
}

void ExpectPose(const Pose& got, const Pose& want, double tol_m,
                double tol_rad) {
  EXPECT_LT((got.translation() - want.translation()).norm(), tol_m);
  EXPECT_LT(LogSO3(want.linear().transpose() * got.linear()).norm(), tol_rad);
}

std::map<int, Pose> Wall() {
  return {{1, WallTag(3.0, -0.8, 1.2)},
          {2, WallTag(3.0, 0.4, 0.9, 20.0)},
          {3, WallTag(3.0, 1.0, 1.5, -15.0)}};
}

}  // namespace

// Tags exactly where the map says
TagLocalizer::Options CornerNoiseOnly() {
  TagLocalizer::Options o;
  o.tag_sigma_m = o.tag_sigma_rad = 0.0;
  return o;
}

TEST(TagLocalizerTest, MultiTagPoseFromProjectedCorners) {
  for (const std::string model : {"radial-tangential", "equidistant"}) {
    const EurocSensor cam = Camera(model);
    TagLocalizer loc(Wall(), kSize, cam);
    const Pose T_wc = CameraAt(Vec3(0.2, 0.1, 1.1), 8.0);
    const auto dets = Project(loc, T_wc, cam, {1, 2, 3});
    const auto r = loc.Localize(5, dets);
    ASSERT_TRUE(r.measurement) << model << ": " << r.rejected;
    EXPECT_EQ(r.known, 3);
    EXPECT_LT(r.rms_px, 1e-3);
    ExpectPose(r.measurement->T_world_body, T_wc * cam.T_BS.inverse(), 1e-5,
               1e-5);
    const Mat6& P = r.measurement->covariance;
    EXPECT_TRUE(P.isApprox(P.transpose()));
    EXPECT_GT(P.ldlt().vectorD().minCoeff(), 0.0);
  }
}

TEST(TagLocalizerTest, CovarianceMatchesCornerNoise) {
  // 0.5 px corner noise (the floor), 400 trials: the spread of the poses
  // matches the covariance the localizer reports (NEES ~ 6)
  const EurocSensor cam = Camera("radial-tangential");
  TagLocalizer loc(Wall(), kSize, cam, CornerNoiseOnly());
  const Pose T_wc = CameraAt(Vec3(0.2, 0.1, 1.1), 8.0);
  const Pose truth = T_wc * cam.T_BS.inverse();
  const auto clean = Project(loc, T_wc, cam, {1, 2, 3});
  cv::RNG rng(3);
  double nees = 0.0;
  int n = 0;
  for (int k = 0; k < 400; ++k) {
    auto dets = clean;
    for (auto& d : dets) {
      for (auto& c : d.corners) {
        c.x += rng.gaussian(0.5);
        c.y += rng.gaussian(0.5);
      }
    }
    const auto r = loc.Localize(5, dets);
    if (!r.measurement) continue;
    const Vec6 e = LogSE3(r.measurement->T_world_body.inverse() * truth);
    nees += e.dot(r.measurement->covariance.ldlt().solve(e));
    ++n;
  }
  ASSERT_GT(n, 390);
  EXPECT_GT(nees / n, 4.5);
  EXPECT_LT(nees / n, 8.0);
}

// Two tags 13 m away on one wall, as at the start of a match. Poses found from
// their corners alone land meters off, mostly turned to one side. Solved near
// the filter's pose, with its tilt, they do not lean to either side.
TEST(TagLocalizerTest, FarTagsSolvedNearTheFilterDoNotLeanToOneSide) {
  const EurocSensor cam = Camera("radial-tangential");
  TagLocalizer loc(
      {{1, WallTag(13.0, -0.3, 1.4)}, {2, WallTag(13.0, 0.3, 1.4)}}, kSize, cam,
      CornerNoiseOnly());
  const Pose T_wc = CameraAt(Vec3(0.0, 1.0, 0.5), 6.0);
  const Pose truth = T_wc * cam.T_BS.inverse();
  const auto clean = Project(loc, T_wc, cam, {1, 2});
  Mat6 prior = Mat6::Zero();  // as gravity and a first fix give it
  prior.diagonal() << 1e-4, 1e-4, 0.03, 1.0, 1.0, 0.01;
  // The tilt is about the world's axes
  prior.topLeftCorner<3, 3>() =
      truth.linear().transpose() * prior.topLeftCorner<3, 3>() * truth.linear();
  cv::RNG rng(3);
  double free_sum = 0.0, near_sum = 0.0, nees = 0.0;
  int n = 0;
  for (int k = 0; k < 400; ++k) {
    auto dets = clean;
    for (auto& d : dets) {
      for (auto& c : d.corners) {
        c.x += rng.gaussian(0.3);
        c.y += rng.gaussian(0.3);
      }
    }
    const auto r = loc.Localize(5, dets);
    if (!r.measurement) continue;
    const auto m = loc.LocalizeNear(5, dets, truth, 0.3);
    ASSERT_TRUE(m);
    const Vec6 e = LogSE3(truth.inverse() * m->T_world_body);
    // What a filter at the true pose makes of it
    const Mat6 K = prior * (prior + m->covariance).inverse();
    const Pose fused = truth * ExpSE3(K * e);
    const auto off = [&](const Pose& T) {
      return Yaw(truth.linear().transpose() * T.linear());
    };
    free_sum += off(r.measurement->T_world_body);
    near_sum += off(fused);
    nees += e.dot(m->covariance.ldlt().solve(e));
    ++n;
  }
  ASSERT_GT(n, 300);
  EXPECT_LT(std::abs(near_sum / n), 0.01);
  EXPECT_GT(std::abs(free_sum / n), 3.0 * std::abs(near_sum / n));
  EXPECT_NEAR(nees / n, 6.0, 1.0);
}

TEST(TagLocalizerTest, SolvedNearIsNothingBehindTheCamera) {
  const EurocSensor cam = Camera("radial-tangential");
  TagLocalizer loc(Wall(), kSize, cam);
  const Pose T_wc = CameraAt(Vec3(0.2, 0.1, 1.1), 8.0);
  const auto dets = Project(loc, T_wc, cam, {1, 2, 3});
  const Pose away = CameraAt(Vec3(0.2, 0.1, 1.1), 188.0);
  EXPECT_FALSE(loc.LocalizeNear(5, dets, away * cam.T_BS.inverse(), 0.5));
  // From half a meter off, a few rounds end where the corners say
  const Pose truth = T_wc * cam.T_BS.inverse();
  Pose T = truth;
  T.translation() += Vec3(0.3, -0.3, 0.2);
  for (int i = 0; i < 5; ++i) {
    const auto m = loc.LocalizeNear(5, dets, T, 0.5);
    ASSERT_TRUE(m);
    T = m->T_world_body;
  }
  ExpectPose(T, truth, 1e-4, 1e-4);
}

TEST(TagLocalizerTest, SingleTagUsesTheRightSquareFrame) {
  // One tag seen obliquely (no pose ambiguity): IPPE solves in the tag's
  // square frame, which must map onto WPILib's tag frame corner by corner
  const EurocSensor cam = Camera("radial-tangential");
  TagLocalizer loc(Wall(), kSize, cam);
  const Pose T_wc = CameraAt(Vec3(1.6, -0.2, 1.0), -25.0);
  const auto dets = Project(loc, T_wc, cam, {2});
  const auto r = loc.Localize(5, dets);
  ASSERT_TRUE(r.measurement) << r.rejected;
  EXPECT_LT(r.ambiguity, 0.2);
  ExpectPose(r.measurement->T_world_body, T_wc * cam.T_BS.inverse(), 1e-5,
             1e-5);
}

TEST(TagLocalizerTest, PositionWithAKnownRotation) {
  // One tag seen almost head-on: its full pose is ambiguous, but with the
  // rotation known the position is not
  for (const std::string model : {"radial-tangential", "equidistant"}) {
    const EurocSensor cam = Camera(model);
    TagLocalizer loc(Wall(), kSize, cam, CornerNoiseOnly());
    const Pose T_wc = CameraAt(Vec3(0.2, -0.7, 1.1), 2.0);
    const Pose truth = T_wc * cam.T_BS.inverse();
    const auto clean = Project(loc, T_wc, cam, {1});
    const auto m = loc.LocalizePosition(5, clean, truth.linear());
    ASSERT_TRUE(m) << model;
    EXPECT_EQ(m->timestamp_ns, 5);
    EXPECT_LT((m->p_world_body - truth.translation()).norm(), 1e-5);

    // d_rotation: solving with a slightly wrong rotation moves the position
    // by that much
    const Vec3 dth(0.002, -0.001, 0.003);
    const auto turned =
        loc.LocalizePosition(5, clean, truth.linear() * ExpSO3(dth));
    ASSERT_TRUE(turned);
    const Vec3 moved = turned->p_world_body - m->p_world_body;
    EXPECT_GT(moved.norm(), 5e-3);
    EXPECT_LT((moved - m->d_rotation * dth).norm(), 0.02 * moved.norm());

    // 0.5 px corner noise: the spread matches the covariance (3 dof)
    cv::RNG rng(4);
    double nees = 0.0;
    int n = 0, ambiguous = 0;
    for (int k = 0; k < 400; ++k) {
      auto dets = clean;
      for (auto& c : dets[0].corners) {
        c.x += rng.gaussian(0.5);
        c.y += rng.gaussian(0.5);
      }
      ambiguous += loc.Localize(5, dets).rejected == "ambiguous";
      const auto noisy = loc.LocalizePosition(5, dets, truth.linear());
      if (!noisy) continue;
      const Vec3 e = noisy->p_world_body - truth.translation();
      nees += e.dot(noisy->covariance.ldlt().solve(e));
      ++n;
    }
    EXPECT_GT(ambiguous, 200);
    ASSERT_GT(n, 390);
    EXPECT_GT(nees / n, 2.0);
    EXPECT_LT(nees / n, 4.0);
  }
}

TEST(TagLocalizerTest, CovarianceCoversMisplacedTags) {
  // Tags hung 1 cm and 1 deg off the map, which the localizer doesn't know:
  // the poses' spread matches the covariance once it is told how well they
  // are hung, and is far outside it without
  const EurocSensor cam = Camera("radial-tangential");
  const Pose T_wc = CameraAt(Vec3(0.2, 0.1, 1.1), 8.0);
  const Pose truth = T_wc * cam.T_BS.inverse();
  constexpr double kM = 0.01, kRad = 0.01745;
  TagLocalizer::Options told;
  told.tag_sigma_m = kM;
  told.tag_sigma_rad = kRad;
  told.max_ambiguity = 1.0;
  const TagLocalizer::Options untold = CornerNoiseOnly();
  const TagLocalizer map(Wall(), kSize, cam, told);
  const TagLocalizer naive(Wall(), kSize, cam, untold);
  cv::RNG rng(9);
  auto noise = [&rng](double s) {
    return Vec3(rng.gaussian(s), rng.gaussian(s), rng.gaussian(s));
  };
  double nees = 0.0, naive_nees = 0.0, position = 0.0;
  int n = 0, positions = 0;
  for (int k = 0; k < 300; ++k) {
    auto hung = Wall();
    for (auto& [id, T] : hung) {
      Vec6 xi;
      xi << noise(kRad), noise(kM);
      T = T * ExpSE3(xi);
    }
    const TagLocalizer world(hung, kSize, cam);
    auto dets = Project(world, T_wc, cam, {1, 2, 3});
    for (auto& d : dets) {
      for (auto& c : d.corners) {
        c.x += rng.gaussian(0.5);
        c.y += rng.gaussian(0.5);
      }
    }
    const auto a = map.Localize(5, dets), b = naive.Localize(5, dets);
    if (a.measurement && b.measurement) {
      const Vec6 e = LogSE3(a.measurement->T_world_body.inverse() * truth);
      nees += e.dot(a.measurement->covariance.ldlt().solve(e));
      naive_nees += e.dot(b.measurement->covariance.ldlt().solve(e));
      ++n;
    }
    const auto p = map.LocalizePosition(5, {dets[1]}, truth.linear());
    if (p) {
      const Vec3 e = p->p_world_body - truth.translation();
      position += e.dot(p->covariance.ldlt().solve(e));
      ++positions;
    }
  }
  ASSERT_GT(n, 250);
  ASSERT_GT(positions, 250);
  EXPECT_GT(nees / n, 3.0);
  EXPECT_LT(nees / n, 8.0);
  EXPECT_GT(naive_nees / n, 2.0 * nees / n);
  EXPECT_GT(position / positions, 1.5);
  EXPECT_LT(position / positions, 4.5);
}

TEST(TagLocalizerTest, YawSigmaGrowsWithDistanceAndShrinksWithTags) {
  const EurocSensor cam = Camera("radial-tangential");
  TagLocalizer loc(Wall(), kSize, cam, CornerNoiseOnly());
  auto sigma_deg = [&](double x, const std::vector<int>& ids) {
    const Pose T_wc = CameraAt(Vec3(x, 0.1, 1.1), 0.0);
    const auto r = loc.Localize(5, Project(loc, T_wc, cam, ids));
    EXPECT_TRUE(r.measurement) << r.rejected;
    return r.yaw_sigma * 180.0 / std::numbers::pi;
  };
  EXPECT_LT(sigma_deg(0.2, {1, 2, 3}), 1.0);
  EXPECT_GT(sigma_deg(0.2, {2}), 1.0);
  EXPECT_GT(sigma_deg(-4.0, {1, 2, 3}), sigma_deg(0.2, {1, 2, 3}));
}

TEST(TagLocalizerTest, UnknownTagsAreIgnoredAndBadFitsRefused) {
  const EurocSensor cam = Camera("radial-tangential");
  TagLocalizer loc(Wall(), kSize, cam);
  const Pose T_wc = CameraAt(Vec3(0.2, 0.1, 1.1), 0.0);
  auto dets = Project(loc, T_wc, cam, {1, 2, 3});
  dets[0].id = 42;  // not in the layout
  auto r = loc.Localize(5, dets);
  EXPECT_EQ(r.detections, 3);
  EXPECT_EQ(r.known, 2);
  ASSERT_TRUE(r.measurement);
  // One corner misread by 20 px: the fit's residual refuses it
  dets = Project(loc, T_wc, cam, {1, 2, 3});
  dets[1].corners[2].x += 20.0;
  r = loc.Localize(5, dets);
  EXPECT_FALSE(r.measurement);
  EXPECT_EQ(r.rejected, "reprojection error");
}

TEST(TagLocalizerTest, DetectsARenderedTagInOpenCvConvention) {
  // A 36h11 tag drawn on white with its outer black square on whole pixels
  // [100, 260): the corners sit at 99.5 and 259.5 in OpenCV's convention
  cv::Mat marker;
  const auto dict =
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  dict.generateImageMarker(7, 160, marker, 1);
  cv::Mat img(480, 640, CV_8UC1, cv::Scalar(255));
  marker.copyTo(img(cv::Rect(100, 100, 160, 160)));
  std::vector<std::vector<TagDetection>> found;
  for (const bool napa : {true, false}) {
    SCOPED_TRACE(napa ? "NAPA" : "AprilTag library");
    TagLocalizer::Options options;
    options.napa = napa;
    TagLocalizer loc({}, kSize, Camera("radial-tangential"), options);
    const auto dets = loc.Detect(img);
    ASSERT_EQ(dets.size(), 1u);
    EXPECT_EQ(dets[0].id, 7);
    for (const auto& c : dets[0].corners) {
      const double ex = c.x < 180 ? 99.5 : 259.5;
      const double ey = c.y < 180 ? 99.5 : 259.5;
      EXPECT_NEAR(c.x, ex, 0.3);
      EXPECT_NEAR(c.y, ey, 0.3);
    }
    found.push_back(dets);
  }
  // The same corners in the same order, or poses come out turned
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(found[0][0].corners[i].x, found[1][0].corners[i].x, 0.3);
    EXPECT_NEAR(found[0][0].corners[i].y, found[1][0].corners[i].y, 0.3);
  }
}

TEST(NapaDetectorTest, ReadsPartOfALargerImageAndManyTags) {
  const auto dict =
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  // 100 tags, more than its first buffer holds, in an image with a wider row
  cv::Mat whole(700, 760, CV_8UC1, cv::Scalar(255));
  cv::Mat img = whole(cv::Rect(20, 10, 660, 660));
  for (int id = 0; id < 100; ++id) {
    cv::Mat marker;
    dict.generateImageMarker(id, 40, marker, 1);
    marker.copyTo(
        img(cv::Rect(15 + 64 * (id % 10), 15 + 64 * (id / 10), 40, 40)));
  }
  NapaDetector napa("tag36h11");
  std::vector<bool> seen(100, false);
  for (const auto& t : napa.Detect(img)) {
    ASSERT_LT(t.id, 100);
    seen[t.id] = true;
    EXPECT_GT(t.decision_margin, 35.0);
    const cv::Point2d center =
        (t.corners[0] + t.corners[1] + t.corners[2] + t.corners[3]) / 4;
    EXPECT_NEAR(center.x, 34.5 + 64 * (t.id % 10), 0.5);
    EXPECT_NEAR(center.y, 34.5 + 64 * (t.id / 10), 0.5);
  }
  EXPECT_EQ(std::count(seen.begin(), seen.end(), true), 100);
  EXPECT_TRUE(napa.Detect(cv::Mat(480, 640, CV_8UC1, cv::Scalar(90))).empty());
  EXPECT_THROW(napa.Detect(cv::Mat(480, 640, CV_8UC3)), std::runtime_error);
  EXPECT_THROW(NapaDetector("tag99h1"), std::runtime_error);
}

TEST(TagLocalizerTest, LoadsAWpilibLayout) {
  const auto path =
      std::filesystem::temp_directory_path() / "vio_tag_layout_test.json";
  std::ofstream(path)
      << R"({"tags": [{"ID": 4, "pose": {"translation": {"x": 1, "y": 2, "z": 0.5},
            "rotation": {"quaternion": {"W": 0.7071067811865476, "X": 0, "Y": 0,
            "Z": 0.7071067811865476}}}}], "field": {"length": 16, "width": 8}})";
  const auto tags = LoadTagLayout(path.string());
  std::filesystem::remove(path);
  ASSERT_EQ(tags.size(), 1u);
  const Pose& T = tags.at(4);
  EXPECT_TRUE(T.translation().isApprox(Vec3(1, 2, 0.5)));
  EXPECT_TRUE((T.linear() * Vec3::UnitX()).isApprox(Vec3::UnitY(), 1e-12));
}
