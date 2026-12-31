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
#include <map>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "vio/Estimator.h"
#include "vio/fusion/Fusion.h"
#include "vio/fusion/VisionMeasurement.h"
#include "vio/imu/Imu.h"

namespace vio {

namespace {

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
  if (options.mode == ReplayOptions::Mode::kVio &&
      !options.start_at_ground_truth && !dataset.imu().empty()) {
    while (k0 + 1 < static_cast<int>(frames.size()) &&
           frames[k0].timestamp_ns <
               dataset.imu().front().timestamp_ns + Estimator::kLevelling_ns) {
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
  EstimatorOptions estimator_options;
  estimator_options.vo = options.vo;
  estimator_options.map_reuse = options.map_reuse;
  estimator_options.map = options.map;
  estimator_options.tight = options.tight;
  estimator_options.xfeat_recover = options.xfeat_recover;
  estimator_options.xfeat_places = options.xfeat_places;
  estimator_options.xfeat_model = options.xfeat_model;
  estimator_options.window = options.window;
  estimator_options.tracking_width = options.tracking_width;
  estimator_options.background = options.background;
  estimator_options.tag_gyro_yaw_deg = options.tag_gyro_yaw_deg;
  estimator_options.tag_rounds = options.tag_rounds;
  if (vio) {
    if (imu.empty()) throw std::runtime_error("mode b needs imu0 data");
    estimator_options.mode = EstimatorOptions::Mode::kVio;
    Eskf::Options& imu_options = estimator_options.imu;
    imu_options =
        degraded_options ? *degraded_options : ImuOptions(dataset, options);
    imu_options.noise_inflation = options.imu_noise_scale;
    const Eskf::Options& fo = options.fusion;
    imu_options.accel_inflation = fo.accel_inflation;
    imu_options.stale_after = fo.stale_after;
    imu_options.stale_gyro = fo.stale_gyro;
    imu_options.stale_accel = fo.stale_accel;
    imu_options.rest_gyro_sigma = fo.rest_gyro_sigma;
    imu_options.field_sigma_m = fo.field_sigma_m;
    imu_options.field_sigma_rad = fo.field_sigma_rad;
    imu_options.field_correlation_s = fo.field_correlation_s;
    imu_options.field_soft_gate = fo.field_soft_gate;
    imu_options.consistent_relocalize = fo.consistent_relocalize;
    imu_options.recovery_check = fo.recovery_check;
    imu_options.relocalize_after_rejections = fo.relocalize_after_rejections;
    imu_options.time_offset_sigma = fo.time_offset_sigma;
    imu_options.time_offset_initial = fo.time_offset_initial;
    imu_options.time_offset_walk = fo.time_offset_walk;
    imu_options.moving_start_tilt = fo.moving_start_tilt;
    imu_options.moving_start_speed = fo.moving_start_speed;
    imu_options.moving_start_robot_tilt = fo.moving_start_robot_tilt;
    estimator_options.level_up = options.level_up;
  }

  std::unique_ptr<TagLocalizer> tags;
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
  Estimator estimator(dataset.cam0(), dataset.cam1(), estimator_options,
                      std::move(tags));
  // The readings up to t, as they would have come in by then
  size_t imu_i = 0;
  auto feed_imu = [&](int64_t t) {
    while (vio && imu_i < imu.size() && imu[imu_i].timestamp_ns <= t) {
      estimator.AddImu(imu[imu_i++]);
    }
  };
  feed_imu(t0);
  if (g0) {
    estimator.StartAt(t0, start, start_velocity);
  } else if (!estimator.Start(t0)) {
    throw std::runtime_error("no IMU data before the first frame");
  }
  if (vio &&
      (options.start_error_m != 0.0 || options.start_error_yaw_deg != 0.0 ||
       options.start_error_tilt_deg != 0.0)) {
    constexpr double kDeg = std::numbers::pi / 180.0;
    Pose wrong = estimator.state().T_world_body;
    wrong.linear() = ExpSO3(Vec3(0, 0, options.start_error_yaw_deg * kDeg)) *
                     ExpSO3(Vec3(options.start_error_tilt_deg * kDeg, 0, 0)) *
                     wrong.linear();
    wrong.translation().x() += options.start_error_m;
    estimator.OverrideStart(wrong);
  }
  if (options.placed_start) {
    const GroundTruth* g = Nearest(gt, t0);
    if (!g || std::llabs(g->timestamp_ns - t0) >= 20'000'000) {
      throw std::runtime_error("no ground truth at the first frame");
    }
    constexpr double kDeg = std::numbers::pi / 180.0;
    Pose told = g->T_world_body;
    told.linear() =
        ExpSO3(Vec3(0, 0, options.placed_start->second * kDeg)) * told.linear();
    told.translation().x() += options.placed_start->first;
    estimator.SetFieldPose(told, 0.05, 2.0 * kDeg);
  }
  std::vector<double> frame_ms;
  frame_ms.reserve(n);
  double rectify_ms = 0.0, map_ms = 0.0, window_ms = 0.0;
  double total_ms = 0.0, ba_ms = 0.0, tag_ms = 0.0;
  std::ofstream trace;
  if (vio && !options.trace_path.empty()) {
    trace.open(options.trace_path);
    if (!trace) throw std::runtime_error("cannot write " + options.trace_path);
    trace
        << "t_s,pnp_failed,result,nis,vo_step_m,speed,gt_speed,pos_err_m,"
           "bg_x,bg_y,bg_z,ba_x,ba_y,ba_z,tracked,with_depth,inliers,features,"
           "flow_px,time_offset_ms,time_offset_sigma_ms,tilt_sigma_deg,at_"
           "rest,placed,sigma_x_m,sigma_y_m,sigma_yaw_rad\n";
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
  bool had_fix = estimator.placed();
  LevelCalibrator level;
  std::map<int64_t, int64_t> taken;  // stamp -> when the image was taken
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
    taken[stamp] = f.timestamp_ns;
    cv::Mat left = dataset.Left(f), right = dataset.Right(f);
    const double since_start = (f.timestamp_ns - frames[0].timestamp_ns) * 1e-9;
    if (since_start >= options.blackout_start_s &&
        since_start < options.blackout_start_s + options.blackout_length_s) {
      left.setTo(0);
      right.setTo(0);
    }
    feed_imu(estimator.ImageTime(stamp) -
             static_cast<int64_t>(options.imu_late_ms * 1e6));
    // Live, an image waits for the first reading after it (LiveVio::Ready)
    if (vio && options.imu_late_ms <= 0.0 && imu_i < imu.size() &&
        (imu_i == 0 ||
         imu[imu_i - 1].timestamp_ns < estimator.ImageTime(stamp))) {
      estimator.AddImu(imu[imu_i++]);
    }
    const EstimatorFrame e = estimator.Process(stamp, left, right);
    const VoFrame& r = e.vo;
    rectify_ms += e.rectify_ms;
    tag_ms += e.tag_ms;
    map_ms += e.map_ms;
    window_ms += e.window_ms;
    if (e.tight) ++result.tight_frames;
    result.tight_refused += e.tight_refused;
    result.max_rerun_ms = std::max(result.max_rerun_ms, e.rerun_ms);
    if (vio) {
      level.AddFrame(e);
      if (e.vo_update == UpdateResult::kRejected) ++result.rejected_updates;
      if (e.vo_update == UpdateResult::kRelocalized) ++result.recoveries;
      if (e.stationary) ++result.stationary_updates;
      if (trace.is_open()) {
        const FilterState& a = e.after_vo;
        const GroundTruth* g = Nearest(gt, f.timestamp_ns);
        const bool g_ok =
            g && std::llabs(g->timestamp_ns - f.timestamp_ns) < 20'000'000;
        const char* what = r.first || r.pnp_failed                  ? "coast"
                           : e.vo_update == UpdateResult::kRejected ? "rejected"
                           : e.vo_update == UpdateResult::kRelocalized
                               ? "recovered"
                               : "applied";
        trace << (f.timestamp_ns - t0) * 1e-9 << ',' << r.pnp_failed << ','
              << what << (e.stationary ? "+still" : "") << ',' << e.vo_nis
              << ',' << r.motion.translation().norm() << ','
              << a.velocity.norm() << ','
              << (g_ok && g->velocity ? g->velocity->norm() : -1.0) << ','
              << (g_ok ? (g->T_world_body.translation() -
                          a.T_world_body.translation())
                             .norm()
                       : -1.0);
        for (int i = 0; i < 3; ++i) trace << ',' << a.gyro_bias[i];
        for (int i = 0; i < 3; ++i) trace << ',' << a.accel_bias[i];
        trace << ',' << r.tracked << ',' << r.with_depth << ',' << r.pnp_inliers
              << ',' << r.features << ',' << r.median_flow_px << ','
              << a.time_offset_s * 1e3 << ',' << a.time_offset_sigma_s * 1e3
              << ',' << e.tilt_sigma * 180.0 / std::numbers::pi << ','
              << e.at_rest << ',' << e.placed;
        // As the server publishes them (LiveVio)
        const VisionMeasurement flat = ToVisionMeasurement(
            f.timestamp_ns * 1e-9, e.T_world_body, e.covariance);
        for (const double sigma : flat.std_devs) trace << ',' << sigma;
        trace << '\n';
      }
    }
    if (e.tags) {
      const TagLocalizer::Result& tr = e.tags->result;
      // With Background, of an earlier image than this one
      const int64_t tag_time = taken.at(e.tags->stamp_ns);
      ++result.tag_searches;
      result.mean_detect_ms += e.tags->detect_ms;
      if (tr.known) ++result.tag_frames;
      using Kind = TagUpdate::Kind;
      const auto& update = e.tags->update;
      if (!update) {
        if (tr.known) ++result.tag_refused;
      } else if (e.tags->kind == Kind::kPosition) {
        ++(update == UpdateResult::kApplied ? result.tag_position_applied
                                            : result.tag_position_rejected);
      } else {
        if (update == UpdateResult::kApplied) ++result.tag_applied;
        if (update == UpdateResult::kRejected) ++result.tag_rejected;
        if (update == UpdateResult::kRelocalized) ++result.tag_relocalized;
      }
      if (!had_fix && estimator.placed()) {
        result.first_fix_s = (f.timestamp_ns - t0) * 1e-9;
        had_fix = true;
      }
      if (tag_trace.is_open() && tr.detections > 0) {
        const GroundTruth* g = Nearest(gt, tag_time);
        const bool g_ok =
            g && std::llabs(g->timestamp_ns - tag_time) < 20'000'000;
        const Pose& est = e.after_tags.T_world_body;
        const Pose& before = e.before_tags.T_world_body;
        double pos_err = -1.0, yaw_err = -1.0, nees = -1.0;
        double pos_sigma = -1.0, rot_sigma = -1.0;
        Vec6 error = Vec6::Zero();
        if (tr.measurement) {
          const Mat6& c = tr.measurement->covariance;
          rot_sigma = std::sqrt(c.topLeftCorner<3, 3>().trace()) * 180.0 /
                      std::numbers::pi;
          pos_sigma = std::sqrt(c.bottomRightCorner<3, 3>().trace());
          if (g_ok) {
            const Vec6 d = LogSE3(tr.measurement->T_world_body.inverse() *
                                  g->T_world_body);
            nees = d.dot(c.ldlt().solve(d));
            // Position error in the world, rotation error in the body
            error << Vec3(tr.measurement->T_world_body.translation() -
                          g->T_world_body.translation()),
                d.head<3>();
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
            << (tag_time - t0) * 1e-9 << ',' << tr.detections << ',' << tr.known
            << ',' << tr.rms_px << ',' << tr.ambiguity << ',' << e.tags->outcome
            << ',' << pos_err << ',' << yaw_err << ','
            << (g_ok
                    ? (g->T_world_body.translation() - est.translation()).norm()
                    : -1.0)
            << ',' << pos_sigma << ',' << rot_sigma << ','
            << tr.yaw_sigma * 180.0 / std::numbers::pi << ',' << e.tags->nis
            << ',' << nees << ','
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
            << e.after_tags.velocity.norm() << ','
            << estimator.stillness().meanGyro().norm() * 180.0 /
                   std::numbers::pi
            << ',' << estimator.stillness().Vibration();
        for (int i = 0; i < 6; ++i) tag_trace << ',' << error[i];
        tag_trace << ',';
        for (const auto& d : e.tags->detections) tag_trace << d.id << ' ';
        tag_trace << '\n';
      }
    }
    if (e.map_update == UpdateResult::kApplied) ++result.map_applied;
    if (e.map_update == UpdateResult::kRejected) ++result.map_rejected;
    if (e.map_update == UpdateResult::kRelocalized) ++result.map_relocalized;
    frame_ms.push_back(e.total_ms);
    total_ms += frame_ms.back();
    result.mean_features += r.features;
    result.mean_with_depth += r.with_depth;
    if (r.pnp_failed) ++result.pnp_failures;
    if (!r.ba_error.empty()) ++result.ba_restarts;
    ba_ms += r.ba_ms;
    result.mean_stereo_factors += r.stereo_factors;
    result.mean_new_landmarks += r.new_landmarks;
    result.mean_retired_landmarks += r.retired_landmarks;
    if (e.placed) {
      result.trajectory.push_back({e.timestamp_ns, e.T_world_body});
      result.latency_ms.push_back(frame_ms.back());
    }
    if (options.progress) options.progress(k + 1, n);
  }
  if (vio) {
    result.time_offset_ms = estimator.state().time_offset_s * 1e3;
    result.time_offset_sigma_ms = estimator.state().time_offset_sigma_s * 1e3;
  }
  result.frames = processed;
  result.mean_frame_ms = total_ms / processed;
  result.mean_tag_ms = tag_ms / processed;
  result.mean_window_ms = window_ms / processed;
  result.mean_detect_ms /= std::max(result.tag_searches, 1);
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
      estimator.vo().matcher().calibrator().pitch() * 180.0 / std::numbers::pi;
  result.stereo_roll_deg =
      estimator.vo().matcher().calibrator().roll() * 180.0 / std::numbers::pi;
  result.disparity = estimator.vo().matcher().disparityError();
  result.disparity_sigma = estimator.vo().disparityCalibrator().sigma();
  result.map_keyframes = static_cast<int>(estimator.mapSize());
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
  if (vio) result.level = level.Solve();
  return result;
}

}  // namespace vio
