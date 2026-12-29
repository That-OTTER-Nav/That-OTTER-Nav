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

#include "vio/replay/Replay.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>

#include "SyntheticWorld.h"
#include "vio/Frames.h"
#include "vio/imu/Imu.h"
#include "vio/replay/Euroc.h"
#include "vio/replay/Kitti.h"
#include "vio/replay/Metrics.h"
#include "vio/replay/StereoRectifier.h"

namespace stdfs = std::filesystem;

namespace vio {
namespace {

const std::string kPresets = std::string(VIO_CORE_DIR) + "/imu-presets.json";

// A fresh directory under the system temp folder, removed afterwards
class TempDir {
 public:
  explicit TempDir(const std::string& name) {
    Rng rng(static_cast<uint64_t>(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    path_ = stdfs::temp_directory_path() /
            (name + "-" + std::to_string(rng.NextU64() % 1000000000));
    stdfs::create_directories(path_);
  }
  ~TempDir() {
    std::error_code ec;
    stdfs::remove_all(path_, ec);
  }
  const stdfs::path& path() const { return path_; }

 private:
  stdfs::path path_;
};

TEST(EurocSensorTest, ReadsAKalibrStyleFile) {
  TempDir dir("vio-euroc-yaml");
  const stdfs::path file = dir.path() / "sensor.yaml";
  std::ofstream(file) << R"(%YAML:1.0
# A camera in the EuRoC / Kalibr layout
sensor_type: camera
comment: test camera

# Sensor extrinsics wrt. the body-frame.
T_BS:
  cols: 4
  rows: 4
  data: [0.0, -1.0, 0.0, 0.05,
         1.0, 0.0, 0.0, -0.01,
         0.0, 0.0, 1.0, 0.02,
         0.0, 0.0, 0.0, 1.0]

# Camera specific definitions.
rate_hz: 20
resolution: [752, 480]
camera_model: pinhole
intrinsics: [458.5, 457.25, 367.25, 248.5] #fu, fv, cu, cv
distortion_model: radial-tangential
distortion_coefficients: [-0.28, 0.07, 0.0002, 0.00002]
)";
  const EurocSensor s = EurocSensor::Load(file.string());
  EXPECT_EQ(s.sensor_type, "camera");
  EXPECT_DOUBLE_EQ(s.rate_hz, 20.0);
  EXPECT_EQ(s.width, 752);
  EXPECT_EQ(s.height, 480);
  ASSERT_EQ(s.intrinsics.size(), 4u);
  EXPECT_DOUBLE_EQ(s.intrinsics[3], 248.5);
  ASSERT_EQ(s.distortion_coefficients.size(), 4u);
  EXPECT_DOUBLE_EQ(s.distortion_coefficients[0], -0.28);
  EXPECT_NEAR(s.T_BS.translation().x(), 0.05, 1e-12);
  EXPECT_NEAR(s.T_BS.linear()(1, 0), 1.0, 1e-12);

  // And back
  const stdfs::path again = dir.path() / "again.yaml";
  s.Save(again.string());
  const EurocSensor t = EurocSensor::Load(again.string());
  EXPECT_EQ(t.intrinsics, s.intrinsics);
  EXPECT_EQ(t.distortion_coefficients, s.distortion_coefficients);
  EXPECT_TRUE(t.T_BS.isApprox(s.T_BS, 1e-12));
}

// FORMAT.md: k3 and k4..k6 come under their own keys (the simulator's lenses).
// Dropping them bends the image instead of straightening it.
TEST(EurocSensorTest, ReadsTheRationalDistortionTerms) {
  TempDir dir("vio-euroc-rational");
  const stdfs::path file = dir.path() / "sensor.yaml";
  const std::string head =
      "sensor_type: camera\ncamera_model: pinhole\n"
      "distortion_model: radial-tangential\n"
      "distortion_coefficients: [1.4, 0.5, 0.01, 0.02]\n";
  std::ofstream(file) << head << "distortion_k3: 0.04\n"
                      << "distortion_rational: [1.5, 0.6, 0.05]\n";
  const EurocSensor s = EurocSensor::Load(file.string());
  EXPECT_EQ(s.distortion_coefficients,
            (std::vector<double>{1.4, 0.5, 0.01, 0.02, 0.04, 1.5, 0.6, 0.05}));

  const stdfs::path again = dir.path() / "again.yaml";
  s.Save(again.string());
  EXPECT_EQ(EurocSensor::Load(again.string()).distortion_coefficients,
            s.distortion_coefficients);

  const stdfs::path k3 = dir.path() / "k3.yaml";
  std::ofstream(k3) << head << "distortion_k3: 0.04\n";
  EXPECT_EQ(EurocSensor::Load(k3.string()).distortion_coefficients,
            (std::vector<double>{1.4, 0.5, 0.01, 0.02, 0.04}));
}

TEST(MetricsTest, UmeyamaRecoversARigidTransform) {
  Pose A = Pose::Identity();
  A.linear() = ExpSO3(Vec3(0.1, -0.2, 1.3));
  A.translation() = Vec3(4, -2, 0.5);
  Trajectory est, truth;
  const test::Path path;
  for (int i = 0; i < 100; ++i) {
    const Pose T = path.At(i * 0.1);
    est.push_back({i * 100'000'000LL, A.inverse() * T});
    truth.push_back({i * 100'000'000LL + 1'000, T});  // 1 us off
  }
  const auto pairs = Associate(est, truth);
  ASSERT_EQ(pairs.size(), 100u);
  EXPECT_TRUE(AlignUmeyama(pairs).isApprox(A, 1e-9));
  EXPECT_LT(AbsoluteTrajectoryError(pairs).rmse, 1e-9);
  EXPECT_GT(AbsoluteTrajectoryError(pairs, false).rmse, 1.0);
  const RelativeError rpe = RelativePoseError(pairs, 1.0);
  EXPECT_LT(rpe.translation.rmse, 1e-9);
  EXPECT_LT(rpe.rotation.rmse, 1e-9);
}

TEST(MetricsTest, RelativeErrorMeasuresScaleDrift) {
  Trajectory est, truth;
  for (int i = 0; i <= 100; ++i) {
    Pose T = Pose::Identity();
    T.translation() = Vec3(0.1 * i, 0, 0);
    truth.push_back({i * 100'000'000LL, T});
    T.translation() *= 1.02;  // 2 % long
    est.push_back({i * 100'000'000LL, T});
  }
  const RelativeError rpe = RelativePoseError(Associate(est, truth), 1.0);
  EXPECT_NEAR(rpe.drift_percent, 2.0, 1e-6);
}

TEST(MetricsTest, TumRoundTrips) {
  TempDir dir("vio-tum");
  Trajectory t;
  const test::Path path;
  for (int i = 0; i < 10; ++i)
    t.push_back({1'000'000'000LL + i * 33'333'333LL, path.At(i)});
  const std::string file = (dir.path() / "traj.tum").string();
  WriteTum(file, t);
  const Trajectory back = ReadTum(file);
  ASSERT_EQ(back.size(), t.size());
  for (size_t i = 0; i < t.size(); ++i) {
    EXPECT_NEAR(static_cast<double>(back[i].timestamp_ns - t[i].timestamp_ns),
                0.0, 1.0);
    EXPECT_TRUE(back[i].pose.isApprox(t[i].pose, 1e-7));
  }
}

EurocSensor Camera(const StereoCamera& c, const Pose& T_BS) {
  EurocSensor s;
  s.sensor_type = "camera";
  s.rate_hz = 30;
  s.T_BS = T_BS;
  s.intrinsics = {c.fx, c.fy, c.cx, c.cy};
  s.distortion_coefficients = {0, 0, 0, 0};
  s.width = c.width;
  s.height = c.height;
  return s;
}

// KITTI's segment metric: zero for a perfect estimate, the scale error for a
// uniformly scaled one, and nothing for a path shorter than 100 m.
TEST(KittiTest, SegmentErrorMeasuresScaleDrift) {
  std::vector<Pose> truth, scaled, turned;
  for (int k = 0; k < 900; ++k) {  // 1 m per frame along a slow curve
    Pose T = Pose::Identity();
    T.linear() = ExpSO3(Vec3(0.0, 0.002 * k, 0.0));
    T.translation() = Vec3(std::sin(0.002 * k) / 0.002, 0.0,
                           (1.0 - std::cos(0.002 * k)) / 0.002);
    truth.push_back(T);
    Pose S = T;
    S.translation() *= 1.02;
    scaled.push_back(S);
  }
  EXPECT_NEAR(KittiSegmentError(truth, truth).translation_percent, 0.0, 1e-9);
  const KittiDrift d = KittiSegmentError(scaled, truth);
  EXPECT_GT(d.segments, 300);
  EXPECT_NEAR(d.translation_percent, 2.0, 0.05);
  EXPECT_NEAR(d.rotation_deg_per_100m, 0.0, 1e-6);
  const std::vector<Pose> short_path(truth.begin(), truth.begin() + 90);
  EXPECT_EQ(KittiSegmentError(short_path, short_path).segments, 0);
}

// A KITTI sequence directory: calibration, times, images and the poses file
// two levels up.
TEST(KittiTest, LoadsASequence) {
  TempDir dir("vio-kitti");
  const stdfs::path seq = dir.path() / "dataset" / "sequences" / "07";
  stdfs::create_directories(seq / "image_0");
  stdfs::create_directories(seq / "image_1");
  stdfs::create_directories(dir.path() / "dataset" / "poses");
  std::ofstream(seq / "calib.txt")
      << "P0: 700 0 600 0 0 700 180 0 0 0 1 0\n"
         "P1: 700 0 600 -378 0 700 180 0 0 0 1 0\n";
  std::ofstream(seq / "times.txt") << "0.0\n0.1\n";
  std::ofstream(dir.path() / "dataset" / "poses" / "07.txt")
      << "1 0 0 0 0 1 0 0 0 0 1 0\n1 0 0 0 0 1 0 0 0 0 1 1.5\n";
  for (const char* side : {"image_0", "image_1"}) {
    for (int k = 0; k < 2; ++k) {
      char name[16];
      std::snprintf(name, sizeof(name), "%06d.png", k);
      cv::imwrite((seq / side / name).string(),
                  cv::Mat(360, 1200, CV_8UC1, cv::Scalar(k)));
    }
  }
  ASSERT_TRUE(KittiSequence::IsKitti(seq.string()));
  EXPECT_FALSE(KittiSequence::IsKitti(dir.path().string()));
  const KittiSequence s = KittiSequence::Load(seq.string());
  EXPECT_DOUBLE_EQ(s.camera.fx, 700.0);
  EXPECT_DOUBLE_EQ(s.camera.baseline, 0.54);
  EXPECT_EQ(s.camera.width, 1200);
  EXPECT_EQ(s.camera.height, 360);
  ASSERT_EQ(s.timestamps_ns.size(), 2u);
  EXPECT_EQ(s.timestamps_ns[1], 100'000'000);
  ASSERT_EQ(s.ground_truth.size(), 2u);
  EXPECT_DOUBLE_EQ(s.ground_truth[1].pose.translation().z(), 1.5);
  EXPECT_EQ(s.ground_truth[1].timestamp_ns, 100'000'000);
  EXPECT_THROW(KittiSequence::Load(dir.path().string()), std::runtime_error);
}

TEST(StereoRectifierTest, PassesARectifiedPairThrough) {
  const test::StereoRig rig;
  Pose right = rig.BodyFromLeftOptical();
  right.translation() += right.linear() * Vec3(rig.camera.baseline, 0, 0);
  const StereoRectifier r(Camera(rig.camera, rig.BodyFromLeftOptical()),
                          Camera(rig.camera, right));
  EXPECT_TRUE(r.passthrough());
  EXPECT_NEAR(r.camera().baseline, rig.camera.baseline, 1e-12);
  EXPECT_TRUE(r.bodyFromRectifiedLeft().isApprox(rig.BodyFromLeftOptical()));
}

TEST(StereoRectifierTest, RectifiesAConvergedDistortedPair) {
  const test::StereoRig rig;
  EurocSensor left = Camera(rig.camera, Pose::Identity());
  left.distortion_coefficients = {-0.1, 0.01, 0, 0};
  Pose T_right = Pose::Identity();
  T_right.linear() = ExpSO3(Vec3(0.0, -0.03, 0.01));  // toed in a little
  T_right.translation() = Vec3(0.1, 0.002, -0.001);
  EurocSensor right = left;
  right.T_BS = T_right;
  const StereoRectifier r(left, right);
  EXPECT_FALSE(r.passthrough());
  EXPECT_NEAR(r.camera().baseline, T_right.translation().norm(), 1e-9);
  // The rectified left camera points along the baseline's normal: its x
  // axis is the baseline direction in the body
  const Vec3 x_axis = r.bodyFromRectifiedLeft().linear().col(0);
  EXPECT_NEAR(x_axis.dot(T_right.translation().normalized()), 1.0, 1e-9);
  cv::Mat img(rig.camera.height, rig.camera.width, CV_8UC1, cv::Scalar(100));
  cv::Mat lo, ro;
  r.Rectify(img, img, lo, ro);
  EXPECT_EQ(lo.size(), img.size());
}

// A smaller pair shows the same picture, and its camera sees along the same
// rays
TEST(StereoRectifierTest, ShrinksThePairAndItsCamera) {
  const StereoCamera camera{500.0, 500.0, 376.0, 240.0, 0.1, 752, 480};
  cv::Mat img(camera.height, camera.width, CV_8UC1);
  for (int y = 0; y < img.rows; ++y) {
    for (int x = 0; x < img.cols; ++x) {
      img.at<uint8_t>(y, x) = cv::saturate_cast<uint8_t>(
          128 + 60 * std::sin(x * 0.03) + 60 * std::cos(y * 0.04));
    }
  }
  for (const std::string kind : {"rectified", "distorted", "fisheye"}) {
    EurocSensor left = Camera(camera, Pose::Identity());
    if (kind == "distorted") left.distortion_coefficients = {-0.1, 0.01, 0, 0};
    if (kind == "fisheye") {
      left.distortion_model = "equidistant";
      left.distortion_coefficients = {0.0035, 0.0007, -0.0021, 0.0002};
    }
    EurocSensor right = left;
    right.T_BS.translation() = Vec3(0.1, 0, 0);
    const StereoRectifier full(left, right);
    const StereoCamera& f = full.camera();
    cv::Mat lf, rf;
    full.Rectify(img, img, lf, rf);
    // 3/4, half, less than bilinear can do in one step, and an odd size
    for (const int width : {564, 376, 250, 188, 501}) {
      SCOPED_TRACE(kind + " " + std::to_string(width));
      const StereoRectifier small(left, right, width);
      const StereoCamera& s = small.camera();
      EXPECT_EQ(small.passthrough(), kind == "rectified");
      EXPECT_EQ(s.width, width);
      EXPECT_EQ(s.height, std::lround(480.0 * width / 752));
      EXPECT_DOUBLE_EQ(s.baseline, f.baseline);
      EXPECT_TRUE(
          small.bodyFromRectifiedLeft().isApprox(full.bodyFromRectifiedLeft()));
      cv::Mat ls, rs;
      small.Rectify(img, img, ls, rs);
      ASSERT_EQ(ls.size(), cv::Size(s.width, s.height));
      ASSERT_EQ(rs.size(), ls.size());
      // Away from the border, which the rectified image lacks in part
      for (int y = s.height / 6; y < s.height * 5 / 6; y += 7) {
        for (int x = s.width / 6; x < s.width * 5 / 6; x += 7) {
          // The same ray in the full image
          const cv::Point2f p(
              static_cast<float>((x - s.cx) / s.fx * f.fx + f.cx),
              static_cast<float>((y - s.cy) / s.fy * f.fy + f.cy));
          cv::Mat there;
          cv::getRectSubPix(lf, cv::Size(1, 1), p, there);
          EXPECT_NEAR(ls.at<uint8_t>(y, x), there.at<uint8_t>(0, 0), 2.5);
          cv::getRectSubPix(rf, cv::Size(1, 1), p, there);
          EXPECT_NEAR(rs.at<uint8_t>(y, x), there.at<uint8_t>(0, 0), 2.5);
        }
      }
    }
    // Never larger than the camera's own
    EXPECT_EQ(StereoRectifier(left, right, 1280).camera().width, 752);
    EXPECT_THROW(StereoRectifier(left, right, 20), std::invalid_argument);
    EXPECT_THROW(StereoRectifier(left, right, -1), std::invalid_argument);
  }
}

TEST(StereoRectifierTest, KeepsAFisheyeLensFocalLength) {
  // TUM-VI's 512x512 equidistant cameras (190 px focal, ~190 deg view)
  EurocSensor left;
  left.intrinsics = {190.98, 190.97, 254.93, 256.90};
  left.distortion_model = "equidistant";
  left.distortion_coefficients = {0.0035, 0.0007, -0.0021, 0.0002};
  left.width = left.height = 512;
  EurocSensor right = left;
  right.intrinsics = {190.44, 190.43, 252.60, 254.92};
  right.T_BS.translation() = Vec3(0.101, 0.002, 0.001);
  const StereoRectifier r(left, right);
  EXPECT_FALSE(r.passthrough());
  EXPECT_NEAR(r.camera().fx, 190.43, 0.5);
  EXPECT_NEAR(r.camera().baseline, right.T_BS.translation().norm(), 1e-9);
  // The centre of the rectified image still sees the scene
  cv::Mat img(512, 512, CV_8UC1, cv::Scalar(100));
  cv::Mat lo, ro;
  r.Rectify(img, img, lo, ro);
  EXPECT_EQ(lo.at<uint8_t>(256, 256), 100);
  EXPECT_EQ(ro.at<uint8_t>(256, 256), 100);
}

TEST(StereoRectifierTest, RejectsALeftHandedPair) {
  const test::StereoRig rig;
  Pose T_right = Pose::Identity();
  T_right.translation() = Vec3(-0.1, 0, 0);
  EXPECT_THROW(StereoRectifier(Camera(rig.camera, Pose::Identity()),
                               Camera(rig.camera, T_right)),
               std::invalid_argument);
}

constexpr double kFps = 30.0;

// A synthetic dataset in the EuRoC layout: a rendered room, a simulated IMU
void WriteSyntheticDataset(const std::string& dir, double seconds,
                           bool ground_truth) {
  const test::Room room;
  const test::Path path;
  const test::StereoRig rig;
  const ImuPreset preset = ImuPreset::Load(kPresets, "systemcore");

  Pose T_right = rig.BodyFromLeftOptical();
  T_right.translation() += T_right.linear() * Vec3(rig.camera.baseline, 0, 0);
  EurocSensor imu0;
  imu0.sensor_type = "imu";
  imu0.rate_hz = preset.model.rate_hz;
  imu0.gyroscope_noise_density = preset.model.gyro_noise_density;
  imu0.gyroscope_random_walk = preset.model.gyro_bias_random_walk;
  imu0.accelerometer_noise_density = preset.model.accel_noise_density;
  imu0.accelerometer_random_walk = preset.model.accel_bias_random_walk;
  {
    EurocWriter writer(dir, Camera(rig.camera, rig.BodyFromLeftOptical()),
                       Camera(rig.camera, T_right), imu0,
                       R"({"format": "photonvision-vio-dataset", "version": 1,
 "source": "vio-core ReplayTest", "license": "GPL-3.0", "seed": 1,
 "stereo": {"trigger": "hardware", "baseline_m": 0.12},
 "imu_model": "systemcore", "notes": "rendered room, Lissajous path"})");
    ImuSimulator sim(preset, 1);
    const double imu_dt = 1.0 / preset.model.rate_hz;
    for (int i = 0; i * imu_dt <= seconds + 0.1; ++i) {
      const double t = i * imu_dt;
      const Pose T = path.At(t);
      writer.AddImu(sim.Sample(
          static_cast<int64_t>(std::llround(t * 1e9)) + 1'000'000'000,
          path.AngularVelocityBody(t),
          SpecificForce(T.linear(), path.AccelerationWorld(t)),
          Yaw(T.linear())));
    }
    for (int k = 0; k <= seconds * kFps; ++k) {
      const double t = k / kFps;
      const int64_t t_ns = std::llround(t * 1e9) + 1'000'000'000;
      const Pose T = path.At(t);
      writer.AddFrame(t_ns, rig.Render(room, T, false),
                      rig.Render(room, T, true));
      constexpr double h = 1e-4;
      if (!ground_truth) continue;
      writer.AddGroundTruth(
          {t_ns, T,
           Vec3((path.At(t + h).translation() - path.At(t - h).translation()) /
                (2 * h))});
    }
  }
}

// The whole replay path on a synthetic dataset written in the EuRoC layout:
// render, simulate an IMU, write, read back, rectify, run modes a and b,
// and score against the ground truth.
TEST(ReplayTest, ReplaysASyntheticEurocDataset) {
  TempDir dir("vio-replay");
  constexpr double kSeconds = 4.0;
  WriteSyntheticDataset(dir.path().string(), kSeconds, true);

  const EurocDataset dataset(dir.path().string());
  ASSERT_EQ(dataset.frames().size(), static_cast<size_t>(kSeconds * kFps + 1));
  ASSERT_FALSE(dataset.imu().empty());
  ASSERT_EQ(dataset.imuModel().value_or(""), "systemcore");

  ReplayOptions options;
  options.vo.pixel_sigma = 0.15;  // rendered images, as StereoOdometryTest
  options.presets_path = kPresets;
  options.start_at_ground_truth = true;
  const ReplayResult vo = RunReplay(dataset, options);
  options.mode = ReplayOptions::Mode::kVio;
  const ReplayResult vio = RunReplay(dataset, options);

  double length = 0.0;
  for (size_t i = 1; i < dataset.groundTruth().size(); ++i) {
    length += (dataset.groundTruth()[i].T_world_body.translation() -
               dataset.groundTruth()[i - 1].T_world_body.translation())
                  .norm();
  }
  std::printf(
      "Replay of a %.1f m synthetic EuRoC dataset: VO ATE %.4f m (RPE drift "
      "%.2f %%), VIO ATE %.4f m (RPE drift %.2f %%), %.1f ms/frame\n",
      length, vo.ate.rmse, vo.rpe.drift_percent, vio.ate.rmse,
      vio.rpe.drift_percent, vo.mean_frame_ms);
  EXPECT_TRUE(vo.has_ground_truth);
  EXPECT_EQ(vo.frames, static_cast<int>(dataset.frames().size()));
  EXPECT_EQ(vo.pnp_failures, 0);
  EXPECT_LT(vo.ate.rmse, 0.01 * length);
  EXPECT_LT(vio.ate.rmse, 0.01 * length);
  EXPECT_LT(vio.rejected_updates, 3);

  const std::string tum = (dir.path() / "vio.tum").string();
  WriteTum(tum, vio.trajectory);
  EXPECT_EQ(ReadTum(tum).size(), vio.trajectory.size());
}

// A recording that ended with the robot's power: the last image files exist
// but are empty.
TEST(ReplayTest, SkipsEmptyImagesAndSurvivesABlackout) {
  TempDir dir("vio-cut");
  WriteSyntheticDataset(dir.path().string(), 3.0, true);
  const EurocDataset whole(dir.path().string());
  const auto& last = whole.frames().back();
  std::ofstream(last.right_path, std::ios::trunc).close();
  const EurocDataset cut(dir.path().string());
  ASSERT_EQ(cut.frames().size(), whole.frames().size() - 1);
  EXPECT_LT(cut.frames().back().timestamp_ns, last.timestamp_ns);

  ReplayOptions options;
  options.vo.pixel_sigma = 0.15;
  options.presets_path = kPresets;
  options.mode = ReplayOptions::Mode::kVio;
  EXPECT_EQ(RunReplay(cut, options).pnp_failures, 0);
  options.blackout_start_s = 1.0;
  options.blackout_length_s = 0.5;
  const ReplayResult black = RunReplay(cut, options);
  // Half a second without a measurement, and on again
  EXPECT_NEAR(black.pnp_failures, 0.5 * kFps, 2.0);
  EXPECT_LT(black.ate.max, 0.3);
}

// What a robot would have: cutting off the rest of the recording, and taking
// away the ground truth, changes nothing about the poses up to there.
TEST(ReplayTest, UsesNeitherTheFutureNorTheGroundTruth) {
  TempDir full_dir("vio-replay-full"), cut_dir("vio-replay-cut");
  WriteSyntheticDataset(full_dir.path().string(), 2.0, true);
  WriteSyntheticDataset(cut_dir.path().string(), 1.0, false);
  const EurocDataset full(full_dir.path().string());
  const EurocDataset cut(cut_dir.path().string());
  ASSERT_FALSE(full.groundTruth().empty());
  ASSERT_TRUE(cut.groundTruth().empty());
  for (const auto mode :
       {ReplayOptions::Mode::kVo, ReplayOptions::Mode::kVio}) {
    ReplayOptions options;
    options.mode = mode;
    options.presets_path = kPresets;
    options.fusion.time_offset_sigma = 0.005;
    const ReplayResult a = RunReplay(full, options);
    const ReplayResult b = RunReplay(cut, options);
    ASSERT_GT(b.trajectory.size(), 20u);
    ASSERT_GT(a.trajectory.size(), b.trajectory.size());
    for (size_t i = 0; i < b.trajectory.size(); ++i) {
      ASSERT_EQ(a.trajectory[i].timestamp_ns, b.trajectory[i].timestamp_ns);
      ASSERT_EQ((a.trajectory[i].pose.matrix() - b.trajectory[i].pose.matrix())
                    .norm(),
                0.0)
          << "frame " << i;
    }
  }
}

// Recognizing a place seen earlier says nothing about where the field is: with
// a tag map but no tag in view, there is no field pose to give.
TEST(ReplayTest, OnlyATagPlacesTheRobotOnTheField) {
  TempDir dir("vio-replay-unplaced");
  WriteSyntheticDataset(dir.path().string(), 14.4, true);  // a full loop
  std::ofstream(dir.path() / "field.json") << R"({"tags": [{"ID": 1, "pose": {
 "translation": {"x": 1, "y": 2, "z": 1},
 "rotation": {"quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}}}}],
 "field": {"length": 16, "width": 8}})";
  const EurocDataset dataset(dir.path().string());
  for (const auto mode :
       {ReplayOptions::Mode::kVo, ReplayOptions::Mode::kVio}) {
    ReplayOptions options;
    options.mode = mode;
    options.presets_path = kPresets;
    if (mode == ReplayOptions::Mode::kVio) {
      EXPECT_GT(RunReplay(dataset, options).map_applied, 0);
    }
    options.tags = true;
    EXPECT_TRUE(RunReplay(dataset, options).trajectory.empty());
    // Or robot code
    options.placed_start = {0.03, 1.0};
    const ReplayResult told = RunReplay(dataset, options);
    EXPECT_EQ(static_cast<int>(told.trajectory.size()), told.frames);
    EXPECT_GT(told.frames, 400);
  }
}

TEST(ReplayTest, ASlowComputerSkipsFrames) {
  TempDir dir("vio-replay-slow");
  WriteSyntheticDataset(dir.path().string(), 2.0, true);
  const EurocDataset dataset(dir.path().string());
  ReplayOptions options;
  options.compute_ms = 50.0;  // 30 fps: every frame takes 1.5 frames
  const ReplayResult r = RunReplay(dataset, options);
  EXPECT_NEAR(r.frames, 2.0 / 0.050, 2.0);
  EXPECT_EQ(r.frames + r.skipped_frames,
            static_cast<int>(dataset.frames().size()));
  EXPECT_LT(r.ate.rmse, 0.05);
}

}  // namespace
}  // namespace vio
