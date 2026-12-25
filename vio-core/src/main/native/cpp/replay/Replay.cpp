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

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "vio/StereoOdometry.h"
#include "vio/fusion/Fusion.h"
#include "vio/imu/Imu.h"
#include "vio/map/KeyframeMap.h"
#include "vio/replay/StereoRectifier.h"

namespace vio {

namespace {

// Median feature motion (px per frame) below which the image is still
constexpr double kStillFlow_px = 0.5;

const GroundTruth* Nearest(const std::vector<GroundTruth>& gt, int64_t t) {
  const GroundTruth* best = nullptr;
  for (const auto& g : gt) {
    if (!best ||
        std::llabs(g.timestamp_ns - t) < std::llabs(best->timestamp_ns - t)) {
      best = &g;
    }
  }
  return best;
}

Eskf::Options ImuOptions(const EurocDataset& dataset,
                         const ReplayOptions& options) {
  const auto& imu0 = dataset.imu0();
  if (imu0 && imu0->gyroscope_noise_density > 0.0 &&
      imu0->accelerometer_noise_density > 0.0) {
    Eskf::Options o;
    o.gyro_noise_density = imu0->gyroscope_noise_density;
    o.accel_noise_density = imu0->accelerometer_noise_density;
    o.gyro_bias_random_walk = std::max(imu0->gyroscope_random_walk, 1e-7);
    o.accel_bias_random_walk = std::max(imu0->accelerometer_random_walk, 1e-6);
    // sensor.yaml gives no initial bias range: start wide. EuRoC's ADIS16448
    // starts MH_01 with a 0.079 rad/s gyro and 0.14 m/s^2 accel bias
    o.gyro_initial_bias = 0.1;
    o.accel_initial_bias = 0.2;
    return o;
  }
  const std::string name =
      options.imu_preset.value_or(dataset.imuModel().value_or(""));
  if (name.empty() || options.presets_path.empty()) {
    throw std::runtime_error(
        "mode b needs IMU noise: imu0/sensor.yaml, or an IMU preset");
  }
  return Eskf::Options::FromPreset(ImuPreset::Load(options.presets_path, name));
}

}  // namespace

ReplayResult RunReplay(const EurocDataset& dataset,
                       const ReplayOptions& options) {
  const StereoRectifier rectifier(dataset.cam0(), dataset.cam1());
  StereoConfig config;
  config.camera = rectifier.camera();
  config.vo = options.vo;
  StereoOdometry vo(config);
  const Pose X = rectifier.bodyFromRectifiedLeft();
  const Pose X_inv = X.inverse();
  const Mat6 Ad_X = Adjoint(X);

  const auto& frames = dataset.frames();
  if (frames.empty()) throw std::runtime_error("dataset has no stereo frames");
  ReplayResult result;
  const auto& gt = dataset.groundTruth();
  result.has_ground_truth = !gt.empty();
  // Starting at the ground truth: skip frames from before it begins (EuRoC
  // records a few seconds of images first)
  int k0 = 0;
  if (options.start_at_ground_truth && !gt.empty()) {
    while (k0 < static_cast<int>(frames.size()) &&
           frames[k0].timestamp_ns < gt.front().timestamp_ns) {
      ++k0;
    }
    if (k0 == static_cast<int>(frames.size())) {
      throw std::runtime_error("no frames inside the ground truth");
    }
  }
  // Mode b levels itself from readings it already has: the first frame with
  // 0.2 s of them behind it
  constexpr int64_t kLevelling_ns = 200'000'000;
  if (options.mode == ReplayOptions::Mode::kVio &&
      !options.start_at_ground_truth && !dataset.imu().empty()) {
    while (k0 + 1 < static_cast<int>(frames.size()) &&
           frames[k0].timestamp_ns <
               dataset.imu().front().timestamp_ns + kLevelling_ns) {
      ++k0;
    }
  }
  const int available = static_cast<int>(frames.size()) - k0;
  const int n = options.max_frames > 0 ? std::min(options.max_frames, available)
                                       : available;
  const int64_t t0 = frames[k0].timestamp_ns;
  Pose start = Pose::Identity();
  Vec3 start_velocity = Vec3::Zero();
  const GroundTruth* g0 =
      options.start_at_ground_truth ? Nearest(gt, t0) : nullptr;
  if (g0 && std::llabs(g0->timestamp_ns - t0) > 20'000'000) g0 = nullptr;
  if (g0) {
    start = g0->T_world_body;
    start_velocity = g0->velocity.value_or(Vec3::Zero());
  }

  const bool vio = options.mode == ReplayOptions::Mode::kVio;
  std::optional<Eskf> eskf;
  size_t imu_i = 0;
  std::vector<ImuSample> degraded;
  std::optional<Eskf::Options> degraded_options;
  if (vio && options.degrade_imu) {
    const auto& imu0 = dataset.imu0();
    if (!imu0 || imu0->gyroscope_noise_density <= 0.0) {
      throw std::runtime_error(
          "--degrade-imu needs the source noise: imu0/sensor.yaml");
    }
    const ImuPreset target =
        ImuPreset::Load(options.presets_path, *options.degrade_imu);
    ImuDegrader::Source source;
    source.rate_hz = imu0->rate_hz > 0.0 ? imu0->rate_hz : 200.0;
    source.gyro_noise_density = imu0->gyroscope_noise_density;
    source.gyro_bias_random_walk = imu0->gyroscope_random_walk;
    source.accel_noise_density = imu0->accelerometer_noise_density;
    source.accel_bias_random_walk = imu0->accelerometer_random_walk;
    ImuDegrader degrader(target, source, options.degrade_seed,
                         options.mount_error_deg * std::numbers::pi / 180.0);
    std::optional<ImuDegrader::Vibration> vibration;
    if (options.vibration == "swerve") {
      vibration = ImuDegrader::Vibration::Swerve();
    } else if (options.vibration != "none") {
      throw std::runtime_error("unknown vibration: " + options.vibration);
    }
    if (vibration) degrader.SetVibration(*vibration);
    // Ground-truth attitude and speed at each reading (both in time order)
    const auto& gt = dataset.groundTruth();
    size_t gi = 0;
    auto body = [&](int64_t t, Mat3* R, double* speed) {
      if (gt.size() < 2) return false;
      while (gi + 1 < gt.size() && gt[gi + 1].timestamp_ns <= t) ++gi;
      if (t < gt.front().timestamp_ns || gi + 1 >= gt.size()) return false;
      const GroundTruth& a = gt[gi];
      const GroundTruth& b = gt[gi + 1];
      *R = a.T_world_body.linear();
      *speed =
          a.velocity
              ? a.velocity->norm()
              : (b.T_world_body.translation() - a.T_world_body.translation())
                        .norm() /
                    std::max(1e-9, (b.timestamp_ns - a.timestamp_ns) * 1e-9);
      return true;
    };
    degraded = degrader.Degrade(dataset.imu(), body);
    // The device's figures, except the initial bias: the source's own bias
    // is still in the readings (EuRoC's ADIS16448: up to 0.08 rad/s), and a
    // robot would not know its bias either before the filter learns it
    Eskf::Options o = Eskf::Options::FromPreset(target);
    // The readings keep the source's own noise, so they are never quieter
    // than it: a device with a better datasheet than the source gets the
    // source's figures
    o.gyro_noise_density =
        std::max(o.gyro_noise_density, source.gyro_noise_density);
    o.accel_noise_density =
        std::max(o.accel_noise_density, source.accel_noise_density);
    o.gyro_bias_random_walk =
        std::max(o.gyro_bias_random_walk, source.gyro_bias_random_walk);
    o.accel_bias_random_walk =
        std::max(o.accel_bias_random_walk, source.accel_bias_random_walk);
    // The vibration's level, as white noise with the same per-sample spread
    // at the device's rate (the filter divides by noise_inflation, which
    // stands for the source's own vibration, so this part is not inflated)
    if (vibration) {
      const double vib_density = vibration->Rms() /
                                 std::sqrt(degrader.rateHz()) /
                                 std::max(options.imu_noise_scale, 1e-9);
      o.accel_noise_density = std::hypot(o.accel_noise_density, vib_density);
    }
    o.gyro_initial_bias = std::max(o.gyro_initial_bias, 0.1);
    o.accel_initial_bias = std::max(o.accel_initial_bias, 0.2);
    degraded_options = o;
  }
  const auto& imu = degraded_options ? degraded : dataset.imu();
  if (vio) {
    if (imu.empty()) throw std::runtime_error("mode b needs imu0 data");
    Eskf::Options imu_options =
        degraded_options ? *degraded_options : ImuOptions(dataset, options);
    imu_options.noise_inflation = options.imu_noise_scale;
    const Eskf::Options& fo = options.fusion;
    imu_options.field_sigma_m = fo.field_sigma_m;
    imu_options.field_sigma_rad = fo.field_sigma_rad;
    imu_options.field_correlation_s = fo.field_correlation_s;
    imu_options.field_soft_gate = fo.field_soft_gate;
    imu_options.consistent_relocalize = fo.consistent_relocalize;
    imu_options.relocalize_after_rejections = fo.relocalize_after_rejections;
    imu_options.time_offset_sigma = fo.time_offset_sigma;
    imu_options.time_offset_initial = fo.time_offset_initial;
    imu_options.time_offset_walk = fo.time_offset_walk;
    eskf.emplace(imu_options);
    if (g0) {
      eskf->Initialize(t0, start, start_velocity, Mat6::Identity() * 1e-6);
    } else {
      Vec3 sum = Vec3::Zero(), squares = Vec3::Zero();
      int count = 0;
      for (const auto& s : imu) {
        if (s.timestamp_ns > t0) break;
        if (s.timestamp_ns >= t0 - kLevelling_ns) {
          sum += s.accel;
          squares += s.accel.cwiseAbs2();
          ++count;
        }
      }
      if (count == 0) {
        throw std::runtime_error("no IMU data before the first frame");
      }
      const Vec3 mean = sum / count;
      const double spread = std::sqrt(
          (squares / count - mean.cwiseAbs2()).cwiseMax(0).maxCoeff());
      eskf->InitializeFromGravity(t0, mean, spread);
    }
    if (options.start_error_m != 0.0 || options.start_error_yaw_deg != 0.0 ||
        options.start_error_tilt_deg != 0.0) {
      constexpr double kDeg = std::numbers::pi / 180.0;
      Pose wrong = eskf->pose();
      wrong.linear() = ExpSO3(Vec3(0, 0, options.start_error_yaw_deg * kDeg)) *
                       ExpSO3(Vec3(options.start_error_tilt_deg * kDeg, 0, 0)) *
                       wrong.linear();
      wrong.translation().x() += options.start_error_m;
      eskf->Initialize(t0, wrong, eskf->velocity(), eskf->poseCovariance());
      eskf->MarkLocalized();
    }
    while (imu_i < imu.size() && imu[imu_i].timestamp_ns <= t0) {
      eskf->Propagate(imu[imu_i++]);  // only remembers the last reading
    }
  }

  std::unique_ptr<TagLocalizer> tags;
  std::optional<PoseFilter> pose_filter;  // mode a with tags
  Mat6 last_cov = Mat6::Identity() * 1e-4;
  Pose last_motion = Pose::Identity();
  std::ofstream tag_trace;
  if (options.tags) {
    tags = TagLocalizer::ForDataset(dataset, options.tag_options);
    if (!tags)
      throw std::runtime_error("--tags needs the dataset's field.json");
    if (!options.tag_trace_path.empty()) {
      tag_trace.open(options.tag_trace_path);
      if (!tag_trace) {
        throw std::runtime_error("cannot write " + options.tag_trace_path);
      }
      tag_trace << "t_s,detections,known,rms_px,ambiguity,result,"
                   "tag_pos_err_m,tag_rot_err_deg,filter_pos_err_m,"
                   "tag_pos_sigma_m,tag_rot_sigma_deg,yaw_sigma_deg,nis,nees,"
                   "before_pos_err_m,before_rot_err_deg,distance_m,edge_px,"
                   "incidence_deg,spread_px,radius,margin,speed,turn_dps,"
                   "vibration,ex,ey,ez,rx,ry,rz,ids\n";
    }
  }
  std::optional<KeyframeMap> map;
  if (options.map_reuse) {
    map.emplace(rectifier.camera(), KeyframeMap::Options{});
    // Keyframes are stored in the filter's own frame. With tags, the first
    // tag still has to place that frame on the field.
    if (vio && !tags) eskf->MarkLocalized();
  }
  if (!vio && (tags || map)) {
    pose_filter.emplace();
    pose_filter->Reset(start, Mat6::Identity() * 1e-6);
    if (!tags) pose_filter->MarkLocalized();
  }
  using Ms = std::chrono::duration<double, std::milli>;
  std::vector<double> frame_ms;
  frame_ms.reserve(n);
  double rectify_ms = 0.0, map_ms = 0.0;
  Pose previous = start;  // the filter's pose at the last frame
  double total_ms = 0.0, ba_ms = 0.0, tag_ms = 0.0;
  cv::Mat left, right;
  std::ofstream trace;
  StationaryDetector still;
  if (vio && !options.trace_path.empty()) {
    trace.open(options.trace_path);
    if (!trace) throw std::runtime_error("cannot write " + options.trace_path);
    trace
        << "t_s,pnp_failed,result,nis,vo_step_m,speed,gt_speed,pos_err_m,"
           "bg_x,bg_y,bg_z,ba_x,ba_y,ba_z,tracked,with_depth,inliers,features,"
           "flow_px,time_offset_ms,time_offset_sigma_ms\n";
  }
  const int64_t delay_ns =
      static_cast<int64_t>(std::llround(options.camera_delay_ms * 1e6));
  const int64_t compute_ns =
      static_cast<int64_t>(std::llround(options.compute_ms * 1e6));
  std::mt19937 late_rng(1);
  std::exponential_distribution<double> late;
  int64_t last_stamp = 0;
  int64_t free_at = 0;  // when a live computer would be done with its frame
  int processed = 0;
  for (int k = 0; k < n; ++k) {
    const StereoFrame& f = frames[k0 + k];
    if (compute_ns > 0) {
      if (k + 1 < n && frames[k0 + k + 1].timestamp_ns <= free_at) {
        ++result.skipped_frames;
        continue;
      }
      free_at = std::max(free_at, f.timestamp_ns) + compute_ns;
    }
    ++processed;
    // What the camera says; f.timestamp_ns is only for scoring below
    int64_t stamp = f.timestamp_ns + delay_ns;
    if (2 * k >= n) {
      stamp += static_cast<int64_t>(options.camera_delay_step_ms * 1e6);
    }
    if (options.camera_jitter_ms > 0.0) {
      // Never before the last one: a queue keeps the frames in order
      stamp +=
          static_cast<int64_t>(options.camera_jitter_ms * 1e6 * late(late_rng));
      stamp = std::max(stamp, last_stamp + 1'000'000);
    }
    last_stamp = stamp;
    const cv::Mat raw_left = dataset.Left(f), raw_right = dataset.Right(f);
    const auto t_start = std::chrono::steady_clock::now();
    rectifier.Rectify(raw_left, raw_right, left, right);
    rectify_ms += Ms(std::chrono::steady_clock::now() - t_start).count();
    // The IMU first: it predicts the camera's motion for the tracker
    std::optional<Pose> predicted;
    if (vio) {
      const int64_t taken = eskf->ImageTime(stamp);
      while (imu_i < imu.size() && imu[imu_i].timestamp_ns <= taken) {
        still.Add(imu[imu_i]);
        eskf->Propagate(imu[imu_i++]);
      }
      eskf->PropagateToImage(stamp);
      if (processed > 1)
        predicted = Rigid(X_inv * previous.inverse() * eskf->pose() * X);
    }
    const VoFrame r = vo.Process(stamp, left, right, predicted);
    Pose T_world_body;
    UpdateResult last_result = UpdateResult::kApplied;
    if (!vio && pose_filter) {
      if (r.first) {
      } else if (r.pnp_failed) {
        // Coast on the last motion, with much less confidence
        pose_filter->Predict(stamp, last_motion, last_cov * 100.0);
      } else {
        last_motion = X * r.motion * X_inv;
        last_cov = Ad_X * r.motion_covariance * Ad_X.transpose();
        pose_filter->Predict(stamp, last_motion, last_cov);
      }
    } else if (!vio) {
      T_world_body = Rigid(start * X * r.pose * X_inv);
    } else {
      if (r.first || r.pnp_failed) {
        eskf->ClonePose();  // coast on the IMU
      } else {
        const Pose motion = X * r.motion * X_inv;
        const Mat6 cov = Ad_X * r.motion_covariance * Ad_X.transpose();
        last_result = eskf->UpdateRelativePose(motion, cov);
        if (last_result == UpdateResult::kRejected) ++result.rejected_updates;
      }
      // At rest, while VO is blind (sitting on the floor, most of the view
      // is too close for stereo): the tracked features do not move in the
      // image, or the IMU is quiet. Only then: with a working PnP, VO's own
      // motion already holds the velocity, and slow flight past distant
      // features (EuRoC's Machine Hall) also moves them under a pixel.
      const bool vo_blind = r.first || r.pnp_failed;
      const bool image_still =
          r.median_flow_px >= 0.0 && r.median_flow_px < kStillFlow_px;
      const bool stationary = vo_blind && (image_still || still.IsStationary());
      if (stationary) {
        eskf->UpdateStationary(still.meanGyro());
        ++result.stationary_updates;
      }
      if (last_result == UpdateResult::kRelocalized) ++result.recoveries;
      T_world_body = eskf->pose();
      if (trace.is_open()) {
        const GroundTruth* g = Nearest(gt, f.timestamp_ns);
        const bool g_ok =
            g && std::llabs(g->timestamp_ns - f.timestamp_ns) < 20'000'000;
        const char* what = r.first || r.pnp_failed                  ? "coast"
                           : last_result == UpdateResult::kRejected ? "rejected"
                           : last_result == UpdateResult::kRelocalized
                               ? "recovered"
                               : "applied";
        trace << (f.timestamp_ns - t0) * 1e-9 << ',' << r.pnp_failed << ','
              << what << (stationary ? "+still" : "") << ',' << eskf->lastNis()
              << ',' << r.motion.translation().norm() << ','
              << eskf->velocity().norm() << ','
              << (g_ok && g->velocity ? g->velocity->norm() : -1.0) << ','
              << (g_ok ? (g->T_world_body.translation() -
                          T_world_body.translation())
                             .norm()
                       : -1.0);
        for (int i = 0; i < 3; ++i) trace << ',' << eskf->gyroBias()[i];
        for (int i = 0; i < 3; ++i) trace << ',' << eskf->accelBias()[i];
        trace << ',' << r.tracked << ',' << r.with_depth << ',' << r.pnp_inliers
              << ',' << r.features << ',' << r.median_flow_px << ','
              << eskf->timeOffset() * 1e3 << ','
              << eskf->timeOffsetSigma() * 1e3 << '\n';
      }
    }
    if (tags) {
      const auto t_tags = std::chrono::steady_clock::now();
      const auto detections = tags->Detect(dataset.Left(f));
      const TagLocalizer::Result tr = tags->Localize(stamp, detections);
      // Yaw from the gyro where the tags pin it poorly. Not before the first
      // full pose, which has to place the filter on the field.
      const bool weak_yaw = tr.measurement
                                ? tr.yaw_sigma > options.tag_gyro_yaw_deg *
                                                     std::numbers::pi / 180.0
                                : tr.rejected == "ambiguous";
      const bool gyro_yaw = vio && options.tag_gyro_yaw_deg > 0.0 &&
                            tr.known > 0 && weak_yaw && eskf->localized();
      std::optional<PositionMeasurement> position;
      if (gyro_yaw) {
        position =
            tags->LocalizePosition(stamp, detections, eskf->pose().linear());
      }
      tag_ms += std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_tags)
                    .count();
      std::string what = tr.known ? tr.rejected : "";
      const bool had_fix = vio ? eskf->localized() : pose_filter->localized();
      const Pose before = vio ? eskf->pose() : pose_filter->pose();
      double nis = -1.0;
      if (tr.known) ++result.tag_frames;
      if (gyro_yaw) {
        if (!position) {
          what = "position refused";
          ++result.tag_refused;
        } else if (eskf->UpdateFieldPosition(*position) ==
                   UpdateResult::kApplied) {
          what = "position applied";
          ++result.tag_position_applied;
        } else {
          what = "position rejected";
          ++result.tag_position_rejected;
        }
      } else if (tr.measurement) {
        const UpdateResult u =
            vio ? eskf->UpdateFieldPose(*tr.measurement)
                : pose_filter->UpdateFieldPose(*tr.measurement);
        what = u == UpdateResult::kApplied    ? "applied"
               : u == UpdateResult::kRejected ? "rejected"
                                              : "relocalized";
        if (u == UpdateResult::kApplied) ++result.tag_applied;
        if (u == UpdateResult::kRejected) ++result.tag_rejected;
        if (u == UpdateResult::kRelocalized) {
          ++result.tag_relocalized;
          if (map) map->Clear();  // the filter's frame just moved
        }
      } else if (tr.known) {
        ++result.tag_refused;
      }
      if (vio && (tr.measurement || gyro_yaw)) nis = eskf->lastNis();
      if (!had_fix && (vio ? eskf->localized() : pose_filter->localized())) {
        result.first_fix_s = (f.timestamp_ns - t0) * 1e-9;
      }
      if (tag_trace.is_open() && tr.detections > 0) {
        const GroundTruth* g = Nearest(gt, f.timestamp_ns);
        const bool g_ok =
            g && std::llabs(g->timestamp_ns - f.timestamp_ns) < 20'000'000;
        const Pose& est = vio ? eskf->pose() : pose_filter->pose();
        double pos_err = -1.0, yaw_err = -1.0, nees = -1.0;
        double pos_sigma = -1.0, rot_sigma = -1.0;
        Vec6 error = Vec6::Zero();
        if (tr.measurement) {
          const Mat6& c = tr.measurement->covariance;
          rot_sigma = std::sqrt(c.topLeftCorner<3, 3>().trace()) * 180.0 /
                      std::numbers::pi;
          pos_sigma = std::sqrt(c.bottomRightCorner<3, 3>().trace());
          if (g_ok) {
            const Vec6 e = LogSE3(tr.measurement->T_world_body.inverse() *
                                  g->T_world_body);
            nees = e.dot(c.ldlt().solve(e));
            // Position error in the world, rotation error in the body
            error << Vec3(tr.measurement->T_world_body.translation() -
                          g->T_world_body.translation()),
                e.head<3>();
          }
        }
        if (g_ok && tr.measurement) {
          const Pose& m = tr.measurement->T_world_body;
          pos_err = (m.translation() - g->T_world_body.translation()).norm();
          yaw_err =
              std::abs(LogSO3(g->T_world_body.linear().transpose() * m.linear())
                           .norm()) *
              180.0 / std::numbers::pi;
        }
        tag_trace
            << (f.timestamp_ns - t0) * 1e-9 << ',' << tr.detections << ','
            << tr.known << ',' << tr.rms_px << ',' << tr.ambiguity << ','
            << what << ',' << pos_err << ',' << yaw_err << ','
            << (g_ok
                    ? (g->T_world_body.translation() - est.translation()).norm()
                    : -1.0)
            << ',' << pos_sigma << ',' << rot_sigma << ','
            << tr.yaw_sigma * 180.0 / std::numbers::pi << ',' << nis << ','
            << nees << ','
            << (g_ok ? (g->T_world_body.translation() - before.translation())
                           .norm()
                     : -1.0)
            << ','
            << (g_ok ? LogSO3(g->T_world_body.linear().transpose() *
                              before.linear())
                               .norm() *
                           180.0 / std::numbers::pi
                     : -1.0)
            << ',' << tr.view.distance_m << ',' << tr.view.edge_px << ','
            << tr.view.incidence_deg << ',' << tr.view.spread_px << ','
            << tr.view.radius << ',' << tr.view.margin << ','
            << (vio ? eskf->velocity().norm() : 0.0) << ','
            << still.meanGyro().norm() * 180.0 / std::numbers::pi << ','
            << still.Vibration();
        for (int i = 0; i < 6; ++i) tag_trace << ',' << error[i];
        tag_trace << ',';
        for (const auto& d : detections) tag_trace << d.id << ' ';
        tag_trace << '\n';
      }
    }
    // Not before a tag has placed the filter: its first absolute pose sets
    // where it is on the field, and a remembered view only knows the start
    const bool placed =
        !tags || (vio ? eskf->localized() : pose_filter->localized());
    if (map && placed) {
      const auto t_map = std::chrono::steady_clock::now();
      const Pose body = vio ? eskf->pose() : pose_filter->pose();
      auto m = map->Process(stamp, left, right, vo.matcher(), Rigid(body * X));
      if (m) {
        m->T_world_body = Rigid(m->T_world_body * X_inv);
        m->covariance = Ad_X * m->covariance * Ad_X.transpose();
        const UpdateResult u =
            vio ? eskf->UpdateFieldPose(*m) : pose_filter->UpdateFieldPose(*m);
        if (u == UpdateResult::kApplied) ++result.map_applied;
        if (u == UpdateResult::kRejected) ++result.map_rejected;
        if (u == UpdateResult::kRelocalized) ++result.map_relocalized;
      }
      map_ms += Ms(std::chrono::steady_clock::now() - t_map).count();
    }
    if (vio) {
      T_world_body = eskf->pose();
      previous = T_world_body;
    } else if (pose_filter) {
      T_world_body = pose_filter->pose();
    }
    frame_ms.push_back(Ms(std::chrono::steady_clock::now() - t_start).count());
    total_ms += frame_ms.back();
    result.mean_features += r.features;
    result.mean_with_depth += r.with_depth;
    if (r.pnp_failed) ++result.pnp_failures;
    if (!r.ba_error.empty()) ++result.ba_restarts;
    ba_ms += r.ba_ms;
    result.mean_stereo_factors += r.stereo_factors;
    result.mean_new_landmarks += r.new_landmarks;
    result.mean_retired_landmarks += r.retired_landmarks;
    if (!tags || (vio ? eskf->localized() : pose_filter->localized())) {
      // The time the estimator believes the image was taken
      result.trajectory.push_back(
          {vio ? eskf->timestamp_ns() : stamp, T_world_body});
      result.latency_ms.push_back(frame_ms.back());
    }
    if (options.progress) options.progress(k + 1, n);
  }
  if (vio) {
    result.time_offset_ms = eskf->timeOffset() * 1e3;
    result.time_offset_sigma_ms = eskf->timeOffsetSigma() * 1e3;
  }
  result.frames = processed;
  result.mean_frame_ms = total_ms / processed;
  result.mean_tag_ms = tag_ms / processed;
  result.mean_map_ms = map_ms / processed;
  result.mean_rectify_ms = rectify_ms / processed;
  result.mean_features /= processed;
  result.mean_with_depth /= processed;
  if (!frame_ms.empty()) {
    std::sort(frame_ms.begin(), frame_ms.end());
    result.p95_frame_ms = frame_ms[(frame_ms.size() - 1) * 95 / 100];
    result.max_frame_ms = frame_ms.back();
  }
  result.stereo_pitch_deg =
      vo.matcher().calibrator().pitch() * 180.0 / std::numbers::pi;
  result.stereo_roll_deg =
      vo.matcher().calibrator().roll() * 180.0 / std::numbers::pi;
  if (map) result.map_keyframes = static_cast<int>(map->size());
  result.mean_ba_ms = ba_ms / processed;
  result.mean_stereo_factors /= processed;
  result.mean_new_landmarks /= processed;
  result.mean_retired_landmarks /= processed;

  if (result.has_ground_truth) {
    Trajectory truth;
    for (const auto& g : gt) {
      truth.push_back({g.timestamp_ns, g.T_world_body});
    }
    const auto pairs = Associate(result.trajectory, truth);
    result.ate = AbsoluteTrajectoryError(pairs);
    result.ate_unaligned = AbsoluteTrajectoryError(pairs, false);
    result.rpe = RelativePoseError(pairs, 1.0);
  }
  return result;
}

}  // namespace vio
