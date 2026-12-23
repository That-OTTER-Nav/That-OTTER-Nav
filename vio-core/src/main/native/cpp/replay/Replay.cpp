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
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "vio/StereoOdometry.h"
#include "vio/fusion/Fusion.h"
#include "vio/imu/Imu.h"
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
    eskf.emplace(imu_options);
    if (g0) {
      eskf->Initialize(t0, start, start_velocity, Mat6::Identity() * 1e-6);
    } else {
      Vec3 sum = Vec3::Zero();
      int count = 0;
      for (const auto& s : imu) {
        if (s.timestamp_ns > t0 + 200'000'000) break;
        if (s.timestamp_ns >= t0 - 200'000'000) {
          sum += s.accel;
          ++count;
        }
      }
      if (count == 0) throw std::runtime_error("no IMU data at the start");
      eskf->InitializeFromGravity(t0, sum / count);
    }
    while (imu_i < imu.size() && imu[imu_i].timestamp_ns <= t0) {
      eskf->Propagate(imu[imu_i++]);  // only remembers the last reading
    }
  }

  double total_ms = 0.0, ba_ms = 0.0;
  cv::Mat left, right;
  std::ofstream trace;
  StationaryDetector still;
  if (vio && !options.trace_path.empty()) {
    trace.open(options.trace_path);
    if (!trace) throw std::runtime_error("cannot write " + options.trace_path);
    trace
        << "t_s,pnp_failed,result,nis,vo_step_m,speed,gt_speed,pos_err_m,"
           "bg_x,bg_y,bg_z,ba_x,ba_y,ba_z,tracked,with_depth,inliers,features,"
           "flow_px\n";
  }
  for (int k = 0; k < n; ++k) {
    const StereoFrame& f = frames[k0 + k];
    rectifier.Rectify(dataset.Left(f), dataset.Right(f), left, right);
    const auto t_start = std::chrono::steady_clock::now();
    const VoFrame r = vo.Process(f.timestamp_ns, left, right);
    Pose T_world_body;
    UpdateResult last_result = UpdateResult::kApplied;
    if (!vio) {
      T_world_body = Rigid(start * X * r.pose * X_inv);
    } else {
      while (imu_i < imu.size() && imu[imu_i].timestamp_ns <= f.timestamp_ns) {
        still.Add(imu[imu_i]);
        eskf->Propagate(imu[imu_i++]);
      }
      eskf->PropagateTo(f.timestamp_ns);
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
              << ',' << r.features << ',' << r.median_flow_px << '\n';
      }
    }
    total_ms += std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_start)
                    .count();
    if (r.pnp_failed) ++result.pnp_failures;
    if (!r.ba_error.empty()) ++result.ba_restarts;
    ba_ms += r.ba_ms;
    result.mean_stereo_factors += r.stereo_factors;
    result.mean_new_landmarks += r.new_landmarks;
    result.mean_retired_landmarks += r.retired_landmarks;
    result.trajectory.push_back({f.timestamp_ns, T_world_body});
    if (options.progress) options.progress(k + 1, n);
  }
  result.frames = n;
  result.mean_frame_ms = total_ms / n;
  result.mean_ba_ms = ba_ms / n;
  result.mean_stereo_factors /= n;
  result.mean_new_landmarks /= n;
  result.mean_retired_landmarks /= n;

  if (result.has_ground_truth) {
    Trajectory truth;
    for (const auto& g : gt) {
      truth.push_back({g.timestamp_ns, g.T_world_body});
    }
    const auto pairs = Associate(result.trajectory, truth);
    result.ate = AbsoluteTrajectoryError(pairs);
    result.rpe = RelativePoseError(pairs, 1.0);
  }
  return result;
}

}  // namespace vio
