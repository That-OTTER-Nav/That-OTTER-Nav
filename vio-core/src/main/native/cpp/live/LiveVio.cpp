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

#include "vio/live/LiveVio.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <wpi/json.h>

#include "vio/Estimator.h"
#include "vio/Frames.h"
#include "vio/calib/CameraImuCalibration.h"
#include "vio/calib/LevelCalibration.h"
#include "vio/fusion/VisionMeasurement.h"

namespace vio {

namespace {

constexpr double kDeg = 180.0 / std::numbers::pi;
// Camera motions kept for the calibration: a minute or two
constexpr int kMaxMotions = 4000;
// How long ago robot code may say where the robot was
constexpr int64_t kTrack_ns = 2'000'000'000;
// A robot moves little in the few frames before the first one remembered
constexpr int64_t kBeforeTrack_ns = 100'000'000;
// Without IMU readings for longer than this, there is no pose to give
constexpr int64_t kImuLost_ns = 500'000'000;

Pose ReadPose(const wpi::json& j, const char* key) {
  const auto v = j.at(key).get<std::vector<double>>();
  if (v.size() != 16) {
    throw std::invalid_argument(std::string(key) + " needs 16 numbers");
  }
  Pose T = Pose::Identity();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) T.linear()(r, c) = v[4 * r + c];
    T.translation()[r] = v[4 * r + 3];
  }
  const double off =
      (T.linear() * T.linear().transpose() - Mat3::Identity()).norm();
  if (!(off < 1e-3) || T.linear().determinant() < 0.0) {
    throw std::invalid_argument(std::string(key) + " is not a rigid transform");
  }
  return Rigid(T);
}

EurocSensor ReadCamera(const wpi::json& j) {
  EurocSensor s;
  s.sensor_type = "camera";
  s.width = j.at("width").get<int>();
  s.height = j.at("height").get<int>();
  s.intrinsics = j.at("intrinsics").get<std::vector<double>>();
  s.distortion_coefficients = j.at("distortion").get<std::vector<double>>();
  if (s.intrinsics.size() != 4) {
    throw std::invalid_argument("a camera needs fx, fy, cx, cy");
  }
  return s;
}

ImuPreset RawPreset(const wpi::json& j) {
  const ImuPreset preset = ImuPreset::FromJson(j.at("imu_preset").dump());
  if (!preset.outputs.raw_gyro || !preset.outputs.raw_accel ||
      preset.outputs.gyro_z_only) {
    throw std::invalid_argument(
        preset.name + " does not report a raw 3-axis gyro and accelerometer");
  }
  return preset;
}

void CheckImage(const cv::Mat& image, const EurocSensor& camera,
                const char* side) {
  if (image.type() != CV_8UC1 || image.cols != camera.width ||
      image.rows != camera.height) {
    throw std::invalid_argument(
        std::string("the ") + side + " image is " + std::to_string(image.cols) +
        "x" + std::to_string(image.rows) +
        ", but the camera is calibrated at " + std::to_string(camera.width) +
        "x" + std::to_string(camera.height));
  }
}

std::vector<double> List(const Vec3& v) { return {v.x(), v.y(), v.z()}; }

}  // namespace

struct LiveVio::Impl {
  EurocSensor left, right;
  EstimatorOptions options;
  bool vio = false;
  Pose T_body_robot = Pose::Identity();
  bool has_tags = false;
  double tag_size = 0.0;
  std::optional<Vec3> mounted_up;  // up on the robot, by its camera's place
  std::optional<LevelCalibrator> level;
  std::map<int, Pose> layout;

  std::unique_ptr<Estimator> estimator;
  int restarts = 0;
  int64_t tight_results = 0, tight_refused = 0;
  // Without tags: takes the start to the origin, heading along x
  std::optional<Pose> T_start_world;
  // For the speed in mode a, which has no filter state for it
  std::optional<std::pair<int64_t, Pose>> last;
  Vec3 vo_velocity = Vec3::Zero();
  std::optional<int64_t> last_stamp;
  // Of the last image whose tags are known
  int tags_seen = 0, tags_used = 0;
  std::string tag_outcome;

  // From robot code, to be applied with the first frame from its time on
  struct FieldPose {
    int64_t id;
    int64_t stamp_ns;
    Pose T_field_robot;
    double position_sigma, yaw_sigma;
  };
  std::optional<FieldPose> field_pose;
  int64_t applied_id = 0;
  bool told_place = false;  // the estimator's world is the field's by one
  // The robot in the estimator's world lately, without jumps
  std::deque<std::pair<int64_t, Pose>> track;

  // The first reading the current estimator got
  std::optional<int64_t> first_imu;
  std::optional<int64_t> last_imu;

  // The IMU's readings come from another thread
  mutable std::mutex mutex;
  std::vector<ImuSample> incoming;
  int64_t newest_imu = std::numeric_limits<int64_t>::min();
  int64_t needed_offset = 0;
  Vec3 gyro = Vec3::Zero();

  // Pixels that VIO tracks in, per pixel of the camera's images. Disparity
  // errors go in and out in the latter, so that what was learned still holds
  // when the tracking width changes.
  double TrackingScale() const {
    const int width = options.tracking_width;
    return width > 0 && width < left.width
               ? static_cast<double>(width) / left.width
               : 1.0;
  }

  void Build() {
    std::unique_ptr<TagLocalizer> tags;
    if (has_tags) {
      TagLocalizer::Options t;
      t.threads = std::max<int>(1, options.background.cpus.size());
      tags = std::make_unique<TagLocalizer>(layout, tag_size, left, t);
    }
    estimator =
        std::make_unique<Estimator>(left, right, options, std::move(tags));
    T_start_world.reset();
    first_imu.reset();
    last.reset();
    vo_velocity.setZero();
    tags_seen = tags_used = 0;
    tag_outcome.clear();
    applied_id = 0;
    told_place = false;
    track.clear();
  }

  // Without readings for this long, the pose is a guess: start over once they
  // are back
  void LoseImu() {
    ++restarts;
    if (options.vo.disparity_autocal) {
      // What it learned about the cameras still holds
      const DisparityCalibrator& d = estimator->vo().disparityCalibrator();
      if (d.pairs() > 0) {
        options.vo.disparity_offset = d.error().offset;
        options.vo.disparity_offset_sigma = d.sigma().x();
        options.vo.disparity_slope = d.error().slope;
        options.vo.disparity_slope_sigma = d.sigma().y();
      }
    }
    Build();
  }

  // The robot at a time inside the track, or at its closest end
  Pose At(int64_t t) const {
    if (t <= track.front().first) return track.front().second;
    for (size_t i = 1; i < track.size(); ++i) {
      const auto& [t1, b] = track[i];
      if (t > t1) continue;
      const auto& [t0, a] = track[i - 1];
      const double f = static_cast<double>(t - t0) / (t1 - t0);
      Pose T = Pose::Identity();
      T.translation() =
          a.translation() + f * (b.translation() - a.translation());
      T.linear() =
          a.linear() * ExpSO3(f * LogSO3(a.linear().transpose() * b.linear()));
      return T;
    }
    return track.back().second;
  }

  // Remembers a frame's result, and moves it to where robot code says
  void ApplyFieldPose(EstimatorFrame* e) {
    const Pose now = Rigid(e->T_world_body * T_body_robot);
    if ((e->tags && e->tags->update == UpdateResult::kRelocalized) ||
        e->map_update == UpdateResult::kRelocalized) {
      track.clear();  // a jump, not motion
    }
    track.emplace_back(e->timestamp_ns, now);
    while (track.front().first < e->timestamp_ns - kTrack_ns) track.pop_front();
    if (!field_pose || field_pose->stamp_ns > e->timestamp_ns) return;
    const FieldPose p = *field_pose;
    field_pose.reset();
    if (p.stamp_ns < track.front().first - kBeforeTrack_ns) return;
    const Pose target = Rigid(p.T_field_robot * At(p.stamp_ns).inverse() * now);
    estimator->SetFieldPose(Rigid(target * T_body_robot.inverse()),
                            p.position_sigma, p.yaw_sigma, e);
    const Pose placed = Rigid(e->T_world_body * T_body_robot);
    vo_velocity = placed.linear() * now.linear().transpose() * vo_velocity;
    if (last) last->second = placed;
    applied_id = p.id;
    told_place = true;
    track.clear();
    track.emplace_back(e->timestamp_ns, placed);
  }
};

LiveVio::LiveVio(const std::string& config_json)
    : impl_(std::make_unique<Impl>()) {
  Impl& m = *impl_;
  const wpi::json j = wpi::json::parse(config_json);
  const std::string mode = j.at("mode").get<std::string>();
  if (mode != "vo" && mode != "vio") {
    throw std::invalid_argument("mode must be vo or vio");
  }
  m.vio = mode == "vio";
  m.left = ReadCamera(j.at("left"));
  m.right = ReadCamera(j.at("right"));
  const Pose T_robot_camera = ReadPose(j, "robot_from_camera");
  Pose T_body_camera = T_robot_camera;
  if (m.vio) {
    T_body_camera = ReadPose(j, "imu_from_camera");
    m.T_body_robot = Rigid(T_body_camera * T_robot_camera.inverse());
    // Where the camera sits on the robot tells which way is up on it. Left at
    // its default (the camera at the robot's center), it tells nothing.
    if (!T_robot_camera.isApprox(Pose::Identity(), 1e-6)) {
      m.mounted_up = m.T_body_robot.linear() * Vec3::UnitZ();
    }
    if (j.value("learn_level", false)) {
      m.level.emplace();  // from the motion alone, not from what it was before
    } else if (j.contains("level_up")) {
      const auto v = j.at("level_up").get<std::vector<double>>();
      if (v.size() != 3 || !(std::hypot(v[0], v[1], v[2]) > 0.5)) {
        throw std::invalid_argument("level_up is not a direction");
      }
      m.options.level_up = Vec3(v[0], v[1], v[2]).normalized();
    } else {
      m.options.level_up = m.mounted_up;
    }
    const ImuPreset preset = RawPreset(j);
    m.options.mode = EstimatorOptions::Mode::kVio;
    m.options.imu = Eskf::Options::FromPreset(preset);
    m.options.imu.noise_inflation = j.value("imu_noise_scale", 10.0);
    m.options.imu.accel_inflation = j.value("accel_noise_scale", 1.0);
    // Datasheets give the bias left after the device has calibrated itself at
    // rest. One that was moving then, or gives its raw readings uncorrected,
    // is far beyond that, and the filter cannot know: start as wide as the
    // benchmarks do (EuRoC's gyro is off by 0.08 rad/s)
    m.options.imu.gyro_initial_bias =
        std::max(m.options.imu.gyro_initial_bias, 0.1);
    m.options.imu.accel_initial_bias =
        std::max(m.options.imu.accel_initial_bias, 0.2);
    m.options.imu.time_offset_initial = j.value("time_offset_s", 0.0);
    m.options.imu.time_offset_sigma =
        j.value("time_offset_sigma_s", m.options.imu.time_offset_sigma);
  }
  m.left.T_BS = BodyFromOptical(T_body_camera);
  m.right.T_BS = Rigid(m.left.T_BS * ReadPose(j, "left_from_right"));
  m.options.map_reuse = j.value("map_reuse", true);
  m.options.tight = m.vio && j.value("tight", false);
  m.options.tracking_width = j.value("tracking_width", 0);
  m.options.xfeat_recover = j.value("xfeat_recover", false);
  m.options.xfeat_places = j.value("xfeat_places", false);
  m.options.xfeat_model = j.value("xfeat_model", "");
  m.options.background.on = j.value("background", true);
  m.options.background.cpus = j.value("background_cpus", std::vector<int>{});
  if (j.contains("disparity") && !j.at("disparity").is_null()) {
    const wpi::json& d = j.at("disparity");
    VoConfig& vo = m.options.vo;
    vo.disparity_autocal = true;
    const double k = m.TrackingScale();
    vo.disparity_offset = k * d.value("offset_px", 0.0);
    vo.disparity_offset_sigma =
        k * d.value("offset_sigma_px", vo.disparity_offset_sigma);
    vo.disparity_slope = k * d.value("slope_px", 0.0);
    vo.disparity_slope_sigma =
        k * d.value("slope_sigma_px", vo.disparity_slope_sigma);
  }
  if (j.contains("tags") && !j.at("tags").is_null()) {
    const wpi::json& t = j.at("tags");
    m.layout = ParseTagLayout(t.at("layout").dump());
    m.tag_size = t.at("size_m").get<double>();
    if (m.layout.empty()) {
      throw std::invalid_argument("the field layout has no AprilTags");
    }
    m.has_tags = true;
  }
  m.Build();
}

LiveVio::~LiveVio() = default;

void LiveVio::AddImu(const ImuSample& sample) {
  if (!sample.has_gyro || !sample.has_accel || !sample.gyro.allFinite() ||
      !sample.accel.allFinite()) {
    return;
  }
  const std::scoped_lock lock(impl_->mutex);
  if (sample.timestamp_ns <= impl_->newest_imu) return;
  impl_->newest_imu = sample.timestamp_ns;
  impl_->incoming.push_back(sample);
}

bool LiveVio::Ready(int64_t stamp_ns) const {
  if (!impl_->vio) return true;
  const std::scoped_lock lock(impl_->mutex);
  return impl_->newest_imu >= stamp_ns + impl_->needed_offset;
}

void LiveVio::SetFieldPose(int64_t id, int64_t stamp_ns,
                           const Pose& T_field_robot, double position_sigma,
                           double yaw_sigma) {
  Impl& m = *impl_;
  if (!T_field_robot.matrix().allFinite() || !std::isfinite(position_sigma) ||
      !std::isfinite(yaw_sigma) || position_sigma <= 0.0 || yaw_sigma <= 0.0 ||
      id == 0) {
    throw std::invalid_argument("the robot's pose is not valid");
  }
  if (id == m.applied_id) return;
  // Repeats come more often than images: keep the first, or none would ever be
  // old enough. Before the start only the newest is of use.
  if (m.field_pose && m.field_pose->id == id && m.estimator->started()) return;
  m.field_pose = {id, stamp_ns, Rigid(T_field_robot), position_sigma,
                  yaw_sigma};
}

void LiveVio::AddTags(int64_t stamp_ns, std::vector<TagDetection> detections) {
  // As for those that TagLocalizer finds
  const double margin = TagLocalizer::Options{}.min_decision_margin;
  std::erase_if(detections, [&](const TagDetection& d) {
    return !(d.decision_margin >= margin);
  });
  impl_->estimator->AddTags(stamp_ns, std::move(detections));
}

std::string LiveVio::Process(int64_t stamp_ns, const cv::Mat& left,
                             const cv::Mat& right) {
  Impl& m = *impl_;
  CheckImage(left, m.left, "left");
  CheckImage(right, m.right, "right");
  std::vector<ImuSample> readings;
  {
    const std::scoped_lock lock(m.mutex);
    readings.swap(m.incoming);
  }
  if (m.vio) {
    for (const auto& s : readings) {
      if (m.estimator->started() && m.last_imu &&
          s.timestamp_ns - *m.last_imu > kImuLost_ns) {
        m.LoseImu();
      }
      m.estimator->AddImu(s);
      m.gyro = s.gyro;
      m.last_imu = s.timestamp_ns;
      if (!m.first_imu) m.first_imu = s.timestamp_ns;
    }
    if (m.estimator->started() && m.last_imu &&
        m.estimator->ImageTime(stamp_ns) - *m.last_imu > kImuLost_ns) {
      m.LoseImu();
    }
  }
  wpi::json out;
  out["restarts"] = m.restarts;
  out["timestampNs"] = stamp_ns;
  if (m.last_stamp && stamp_ns <= *m.last_stamp) {
    throw std::invalid_argument("images must be in time order");
  }
  m.last_stamp = stamp_ns;
  // It levels itself on the last readings: wait for all of them
  const bool levelled = !m.vio || (m.first_imu && stamp_ns - *m.first_imu >=
                                                      Estimator::kLevelling_ns);
  if (!m.estimator->started() && (!levelled || !m.estimator->Start(stamp_ns))) {
    out["status"] = "waitingForImu";
    return out.dump();
  }

  EstimatorFrame e = m.estimator->Process(stamp_ns, left, right);
  const FilterState s = m.estimator->state();
  if (!e.T_world_body.matrix().allFinite() || !e.covariance.allFinite() ||
      !e.velocity.allFinite()) {
    // Never hand the robot a broken pose: start over
    out["restarts"] = ++m.restarts;
    out["status"] = m.vio ? "waitingForImu" : "running";
    m.Build();
    return out.dump();
  }
  {
    const std::scoped_lock lock(m.mutex);
    m.needed_offset = m.estimator->ImageTime(0);
  }

  if (e.tags) {
    m.tags_seen = e.tags->result.detections;
    m.tags_used = e.tags->update && e.tags->update != UpdateResult::kRejected
                      ? e.tags->result.known
                      : 0;
    m.tag_outcome = e.tags->outcome;
  }

  if (m.level) {
    m.level->AddFrame(e);
    const LevelCalibration c = m.level->Solve();
    wpi::json level;
    level["ok"] = c.ok;
    level["problem"] = c.problem;
    level["up"] = List(c.up);
    level["atRest"] = c.at_rest;
    level["seconds"] = c.seconds;
    level["spreadDeg"] = c.spread * kDeg;
    level["progress"] = m.level->progress();
    level["mountingDeg"] = nullptr;
    if (m.mounted_up) {
      level["mountingDeg"] = kDeg * std::atan2(c.up.cross(*m.mounted_up).norm(),
                                               c.up.dot(*m.mounted_up));
    }
    out["level"] = level;
  }

  // From the body (the IMU in mode b) to the robot
  const Pose T_before = Rigid(e.T_world_body * m.T_body_robot);
  if (!m.vio) {
    if (m.last && !e.vo.pnp_failed) {
      const double dt = (stamp_ns - m.last->first) * 1e-9;
      m.vo_velocity =
          (T_before.translation() - m.last->second.translation()) / dt;
      // A tag's correction is a jump, not a speed
      if (e.tags && e.tags->update == UpdateResult::kRelocalized) {
        m.vo_velocity.setZero();
      }
    }
    m.last = {stamp_ns, T_before};
  }
  m.ApplyFieldPose(&e);
  Pose T_world_robot = Rigid(e.T_world_body * m.T_body_robot);
  const Mat6 to_robot = Adjoint(m.T_body_robot.inverse());
  const Mat6 covariance = to_robot * e.covariance * to_robot.transpose();
  Vec3 velocity = m.vo_velocity;
  if (m.vio) {
    velocity =
        e.velocity +
        e.T_world_body.linear() *
            Vec3(m.gyro - s.gyro_bias).cross(m.T_body_robot.translation());
  }
  if (!m.has_tags && !m.told_place) {
    if (!m.T_start_world) {
      Pose start = Pose::Identity();
      start.linear() = ExpSO3(Vec3(0, 0, Yaw(T_world_robot.linear())));
      start.translation() = T_world_robot.translation();
      m.T_start_world = start.inverse();
    }
    T_world_robot = Rigid(*m.T_start_world * T_world_robot);
    velocity = m.T_start_world->linear() * velocity;
  }

  const VisionMeasurement flat =
      ToVisionMeasurement(e.timestamp_ns * 1e-9, T_world_robot, covariance);
  const Vec3 p = T_world_robot.translation();
  const Eigen::Quaterniond q(T_world_robot.linear());
  out["status"] = e.placed ? "running" : "waitingForTag";
  out["timestampNs"] = e.timestamp_ns;
  out["pose"] =
      std::vector<double>{p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z()};
  out["stdDevs"] =
      std::vector<double>(flat.std_devs.begin(), flat.std_devs.end());
  out["stdDevs3d"] =
      std::vector<double>(flat.std_devs_3d.begin(), flat.std_devs_3d.end());
  out["velocity"] = List(velocity);
  out["features"] = e.vo.features;
  out["withDepth"] = e.vo.with_depth;
  out["inliers"] = e.vo.pnp_inliers;
  out["voLost"] = e.vo.pnp_failed;
  out["stationary"] = e.stationary;
  out["tagsSeen"] = m.tags_seen;
  out["tagsUsed"] = m.tags_used;
  out["tagOutcome"] = m.tag_outcome;
  out["mapViews"] = m.estimator->mapSize();
  if (m.options.vo.disparity_autocal) {
    const DisparityCalibrator& d = m.estimator->vo().disparityCalibrator();
    const double k = m.TrackingScale();
    out["disparityOffsetPx"] = d.error().offset / k;
    out["disparityOffsetSigmaPx"] = d.sigma().x() / k;
    out["disparitySlopePx"] = d.error().slope / k;
    out["disparitySlopeSigmaPx"] = d.sigma().y() / k;
    out["disparityPairs"] = d.pairs();
  }
  out["gyroBias"] = List(s.gyro_bias);
  out["accelBias"] = List(s.accel_bias);
  out["timeOffsetMs"] = s.time_offset_s * 1e3;
  out["timeOffsetSigmaMs"] = s.time_offset_sigma_s * 1e3;
  out["onField"] = m.has_tags ? e.placed : m.told_place;
  out["fieldPoseId"] = m.applied_id;
  out["computeMs"] = e.total_ms;
  if (const std::string p = m.estimator->xfeatProblem(); !p.empty()) {
    out["xfeatProblem"] = p;
  }
  if (m.options.tight) {
    m.tight_results += e.tight;
    m.tight_refused += e.tight_refused;
    out["tightResults"] = m.tight_results;
    out["tightRefused"] = m.tight_refused;
    out["tightActive"] = m.estimator->tightActive();
  }
  return out.dump();
}

struct LiveImuCalibration::Impl {
  EurocSensor left, right;
  std::unique_ptr<Estimator> estimator;
  CameraImuCalibrator calibrator;
  bool first = true;
};

LiveImuCalibration::LiveImuCalibration(const std::string& config_json)
    : impl_(std::make_unique<Impl>()) {
  Impl& m = *impl_;
  const wpi::json j = wpi::json::parse(config_json);
  m.left = ReadCamera(j.at("left"));
  m.right = ReadCamera(j.at("right"));
  m.right.T_BS = ReadPose(j, "left_from_right");
  EstimatorOptions options;
  options.map_reuse = false;
  m.estimator = std::make_unique<Estimator>(m.left, m.right, options);
}

LiveImuCalibration::~LiveImuCalibration() = default;

void LiveImuCalibration::AddImu(const ImuSample& sample) {
  impl_->calibrator.AddImu(sample);
}

void LiveImuCalibration::Process(int64_t stamp_ns, const cv::Mat& left,
                                 const cv::Mat& right) {
  Impl& m = *impl_;
  CheckImage(left, m.left, "left");
  CheckImage(right, m.right, "right");
  if (m.calibrator.motions() >= kMaxMotions) return;
  if (m.first) m.estimator->Start(stamp_ns);
  m.first = false;
  const EstimatorFrame e = m.estimator->Process(stamp_ns, left, right);
  m.calibrator.AddFrame(
      e.vo, m.estimator->rectifier().bodyFromRectifiedLeft().linear());
}

std::string LiveImuCalibration::Solve() const {
  const CameraImuCalibration c = impl_->calibrator.Solve();
  const Eigen::Quaterniond q(
      Mat3(c.R_imu_camera * CameraFromOptical().transpose()));
  wpi::json out;
  out["ok"] = c.ok;
  out["problem"] = c.problem;
  out["rotation"] = std::vector<double>{q.w(), q.x(), q.y(), q.z()};
  out["timeOffsetMs"] = c.time_offset_s * 1e3;
  out["timeOffsetSigmaMs"] = c.time_offset_sigma_s * 1e3;
  out["rotationSigmaDeg"] = c.rotation_sigma_rad * kDeg;
  out["gyroBias"] = List(c.gyro_bias);
  out["gyroScale"] = c.gyro_scale;
  out["residualDegPerSec"] = c.residual * kDeg;
  out["motions"] = c.motions;
  out["turnedDeg"] = List(c.turned * kDeg);
  return out.dump();
}

struct LiveRigCalibration::Impl {
  RigCalibrator calibrator;
};

LiveRigCalibration::LiveRigCalibration(const std::string& config_json) {
  const wpi::json j = wpi::json::parse(config_json);
  RigCalibrator::Options o;
  auto camera = [&](const char* side) {
    const EurocSensor s = ReadCamera(j.at(side));
    return RigCamera{s.intrinsics, s.distortion_coefficients};
  };
  o.left = camera("left");
  o.right = camera("right");
  const wpi::json& board = j.at("board");
  o.board.width = board.at("width").get<int>();
  o.board.height = board.at("height").get<int>();
  o.board.square_m = board.at("square_m").get<double>();
  if (j.contains("imu_preset")) {
    o.imu = RawPreset(j).model;
    o.T_imu_left = BodyFromOptical(ReadPose(j, "imu_from_camera"));
  }
  impl_ = std::make_unique<Impl>(Impl{RigCalibrator(o)});
}

LiveRigCalibration::~LiveRigCalibration() = default;

void LiveRigCalibration::AddImu(const ImuSample& sample) {
  if (!sample.gyro.allFinite() || !sample.accel.allFinite()) return;
  impl_->calibrator.AddImu(sample);
}

std::string LiveRigCalibration::AddViews(int64_t stamp_ns,
                                         const BoardCorners& left,
                                         const BoardCorners& right) {
  RigCalibrator& c = impl_->calibrator;
  const auto usable = c.AddViews(stamp_ns, left, right);
  wpi::json out;
  out["leftUsable"] = usable[0];
  out["rightUsable"] = usable[1];
  out["views"] = c.leftViews();
  out["stereoViews"] = c.stereoViews();
  out["turnedDeg"] = List(c.turned() * kDeg);
  return out.dump();
}

std::string LiveRigCalibration::Solve() const {
  wpi::json out;
  out["stereo"] = nullptr;
  out["imu"] = nullptr;
  if (const auto s = impl_->calibrator.SolveStereo()) {
    std::vector<double> m;
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) m.push_back(s->T_left_right.matrix()(r, c));
    }
    // Sigmas have no sign, and each optical axis lies along a WPILib one
    const Mat3 axes = CameraFromOptical().cwiseAbs();
    out["stereo"] = {
        {"leftFromRight", m},
        {"rmsPixels", s->rms_px},
        {"views", s->views},
        {"positionSigma", List(axes * s->position_sigma)},
        {"rotationSigmaDeg", List(axes * s->rotation_sigma * kDeg)}};
  }
  if (const auto i = impl_->calibrator.SolveImu()) {
    const Eigen::Quaterniond q(
        Mat3(i->T_imu_left.linear() * CameraFromOptical().transpose()));
    out["imu"] = {{"position", List(i->T_imu_left.translation())},
                  {"rotation", std::vector<double>{q.w(), q.x(), q.y(), q.z()}},
                  {"positionSigma", List(i->position_sigma)},
                  {"rotationSigmaDeg", List(i->rotation_sigma * kDeg)},
                  {"timeOffsetMs", i->time_offset_s * 1e3},
                  {"timeOffsetSigmaMs", i->time_offset_sigma_s * 1e3},
                  {"views", i->views}};
  }
  return out.dump();
}

}  // namespace vio
