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

// vioReplay: run the VO (mode a) or VIO (mode b) over a dataset in the
// EuRoC layout (devTools/datasets/FORMAT.md), write the trajectory in TUM
// format, and print ATE / RPE against the ground truth.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <map>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core/utility.hpp>
#include <wpi/json.h>

#include "vio/Estimator.h"
#include "vio/calib/CameraImuCalibration.h"
#include "vio/live/LiveVio.h"
#include "vio/replay/Kitti.h"
#include "vio/replay/Replay.h"

namespace {

void Usage() {
  std::fprintf(
      stderr,
      "usage: vioReplay <EuRoC dataset or KITTI sequence dir> [options]\n"
      "  --mode vo|vio        fusion mode a (VO only, default) or b (VIO)\n"
      "  --imu-preset NAME    IMU noise for vio when imu0/sensor.yaml has\n"
      "                       none (see vio-core/imu-presets.json)\n"
      "  --presets PATH       imu-presets.json (default: the VIO_PRESETS\n"
      "                       environment variable)\n"
      "  --config PATH        a StereoConfig JSON: only its \"vo\" block\n"
      "                       is used, the camera comes from the dataset\n"
      "  --baseline           Stereo_VO's settings and no map reuse (always\n"
      "                       so on KITTI, unless --config is given)\n"
      "  --ba                 sliding-window bundle adjustment (needs GTSAM)\n"
      "  --trace PATH         per-frame CSV of the filter (mode vio)\n"
      "  --imu-noise-scale K  multiply the IMU noise densities by K "
      "(vibration;\n"
      "                       default 1)\n"
      "  --calibrate-imu      no replay: find how the left camera sits on the\n"
      "                       IMU and the time offset between them, and "
      "compare\n"
      "                       with the dataset's calibration\n"
      "  --degrade-imu NAME   mode b on what preset NAME would have read\n"
      "                       (from the real IMU; the filter gets NAME's "
      "noise)\n"
      "  --degrade-seed N     seed for the device's errors (default 1)\n"
      "  --mount-error-deg D  IMU mount error the filter is not told about\n"
      "  --vibration NAME     with --degrade-imu: none or swerve (FRC logs)\n"
      "  --out PATH           trajectory, TUM format (default: none)\n"
      "  --max-frames N       stop after N frames\n"
      "  --gt-start           start at the ground-truth pose and velocity, "
      "which no\n"
      "                       robot has (default: level from the IMU, place "
      "from tags)\n"
      "  --robot              the IMU sits level on a robot, z up: used when "
      "the\n"
      "                       start is in motion\n"
      "  --level-up X,Y,Z     the same for an IMU that sits askew: up in its "
      "axes\n"
      "  --start-error M,YAW,TILT  start with a wrong pose (m, deg, deg)\n"
      "  --placed-start M,YAW  tell the estimator where it starts, as robot\n"
      "                       code would, off by this much (m, deg)\n"
      "  --compute-ms N       skip frames as a computer that needs N ms per "
      "frame\n"
      "                       would\n"
      "  --camera-delay-ms N  stamp images N ms late\n"
      "  --camera-jitter-ms N stamp each image late by a random time, mean N\n"
      "  --camera-delay-step-ms N  N ms later still in the second half\n"
      "  --imu-late-ms N      process images before the last N ms of readings\n"
      "                       have come in\n"
      "  --blackout START,LEN both cameras black for LEN s, START s after the\n"
      "                       first frame\n"
      "  --fusion KEY=VALUE   set one filter field (field_sigma_m, "
      "time_offset_sigma\n"
      "                       ...)\n"
      "  --xfeat MODEL        XFeat's network for the NPU "
      "(models/xfeat.rnpu),\n"
      "                       or a file of its results (devTools/xfeat); for:\n"
      "  --xfeat-recover      ... finding features that the tracker lost\n"
      "  --xfeat-places       ... knowing remembered views again (not ORB)\n"
      "  --tight              mode vio: solve the last views, points and IMU\n"
      "                       readings together too, and follow that\n"
      "                       (InertialWindow)\n"
      "  --window-ms N        with --background: how long that takes\n"
      "  --window KEY=VALUE   set one of its options\n"
      "  --out-dir DIR        write estimate.csv and timing.csv (pvbench's "
      "format)\n"
      "  --tags               AprilTag field poses from field.json (both "
      "modes)\n"
      "  --tag-gyro-yaw DEG   mode vio with --tags: a lone tag with an "
      "ambiguous\n"
      "                       pose, or tags giving the yaw worse than DEG, "
      "correct\n"
      "                       only the position, with the gyro's yaw (default "
      "180:\n"
      "                       ambiguous tags only; 0: off)\n"
      "  --tag-rounds N       mode vio with --tags: solve the corners together "
      "with\n"
      "                       what the filter knows, in up to N rounds "
      "(default 3;\n"
      "                       0: the tags' own pose)\n"
      "  --tag-trace PATH     per-detection CSV of the tag poses\n"
      "  --tag-sigma M,DEG    how far each tag may be off its place on the "
      "map\n"
      "  --tag-detector D     napa (default) or apriltag, the AprilTag "
      "library's\n"
      "  --tag-threads N      threads of the tag detector (default 1)\n"
      "  --tag-decimate D     look for tags in an image D times smaller\n"
      "  --map-sigma M        map error added to tag poses (m, default 0)\n"
      "  --vo KEY=VALUE       set one VoConfig field (bools: 0 or 1); may be\n"
      "                       repeated; applies after --config, --baseline\n"
      "  --map-reuse          correct drift against remembered views "
      "(default)\n"
      "  --no-map-reuse       do not\n"
      "  --min-detour X       only recognize a view if the way here from it\n"
      "                       was X times the distance to it (default 3; 0: any)\n"
      "  --tracking-width W   track on images at most W pixels wide; tags are\n"
      "                       still looked for in the full image (default 0:\n"
      "                       the camera's size)\n"
      "  --background T,M     look for tags and remembered views beside VIO,\n"
      "                       as the server does, as if each search took T\n"
      "                       and M ms. 0: as long as it does, which does not\n"
      "                       repeat (default: VIO waits for both)\n"
      "  --background-cpus A-B  Linux: the cores for those searches\n"
      "  --live               a recording made by the server: run it as the\n"
      "                       server did, with live/config.json, and compare\n"
      "                       with its results (only --max-frames, --out-dir\n"
      "                       and --threads apply)\n"
      "  --threads N          OpenCV threads (default: all cores)\n");
}

void PrintResult(const vio::ReplayResult& r,
                 const vio::ReplayOptions& options) {
  std::printf(
      "frames %d, PnP failures %d, rejected updates %d, %.1f ms/frame\n",
      r.frames, r.pnp_failures, r.rejected_updates, r.mean_frame_ms);
  if (options.mode == vio::ReplayOptions::Mode::kVio) {
    std::printf("ESKF %d recoveries, %d stationary updates\n", r.recoveries,
                r.stationary_updates);
    const vio::LevelCalibration& c = r.level;
    if (c.ok) {
      std::printf("LEVEL up %.5f,%.5f,%.5f from %.0f s %s, spread %.2f deg\n",
                  c.up.x(), c.up.y(), c.up.z(), c.seconds,
                  c.at_rest ? "at rest" : "of driving",
                  c.spread * 180.0 / std::numbers::pi);
    } else {
      std::printf("LEVEL not learned: %s\n", c.problem.c_str());
    }
  }
  std::printf(
      "TIME rectify %.2f, map %.2f, p95 %.1f, max %.1f ms; %.0f features, "
      "%.0f with depth\n",
      r.mean_rectify_ms, r.mean_map_ms, r.p95_frame_ms, r.max_frame_ms,
      r.mean_features, r.mean_with_depth);
  if (options.tight) {
    std::printf("TIGHT %d frames, %d refused, %.2f ms/frame\n", r.tight_frames,
                r.tight_refused, r.mean_window_ms);
  }
  if (options.vo.disparity_autocal) {
    std::printf("DISPARITY offset %+.3f px (+-%.3f), slope %+.3f px (+-%.3f)\n",
                r.disparity.offset, r.disparity_sigma.x(), r.disparity.slope,
                r.disparity_sigma.y());
  }
  if (options.vo.stereo_autocal) {
    std::printf("STEREO learned pitch %.3f deg, roll %.3f deg\n",
                r.stereo_pitch_deg, r.stereo_roll_deg);
  }
  if (options.map_reuse) {
    std::printf("MAP  %d keyframes: %d applied, %d rejected, %d re-anchored\n",
                r.map_keyframes, r.map_applied, r.map_rejected,
                r.map_relocalized);
  }
  if (options.vo.bundle_adjustment) {
    std::printf(
        "BA   %.1f ms/frame, %d window restarts; per frame %.0f stereo "
        "factors, %.1f new landmarks, %.1f retired\n",
        r.mean_ba_ms, r.ba_restarts, r.mean_stereo_factors,
        r.mean_new_landmarks, r.mean_retired_landmarks);
  }
  if (r.has_ground_truth) {
    std::printf(
        "ATE  rmse %.4f m, mean %.4f, median %.4f, max %.4f (%d poses)\n",
        r.ate.rmse, r.ate.mean, r.ate.median, r.ate.max, r.ate.count);
    std::printf("ATE  unaligned rmse %.4f m, median %.4f, max %.4f\n",
                r.ate_unaligned.rmse, r.ate_unaligned.median,
                r.ate_unaligned.max);
    std::printf("RPE  1 s: %.4f m rmse, %.3f deg rmse, drift %.2f %%\n",
                r.rpe.translation.rmse, r.rpe.rotation.rmse * 57.29578,
                r.rpe.drift_percent);
  }
  if (r.skipped_frames > 0) {
    std::printf("LIVE %d frames skipped at %.0f ms per frame\n",
                r.skipped_frames, options.compute_ms);
  }
  if (options.fusion.time_offset_sigma > 0.0) {
    std::printf("OFFSET image time = stamp %+.2f ms (+-%.2f)\n",
                r.time_offset_ms, r.time_offset_sigma_ms);
  }
  if (options.background.on) {
    std::printf(
        "BACKGROUND %d tag searches, %.1f ms each; late results applied in up "
        "to %.2f ms\n",
        r.tag_searches, r.mean_detect_ms, r.max_rerun_ms);
  }
  if (options.tags) {
    std::printf("TAGS first fix after %.2f s; scored from there\n",
                r.first_fix_s);
    std::printf(
        "TAGS %d frames with a known tag: %d applied, %d rejected, %d "
        "re-anchored, %d refused by the localizer; %.1f ms/frame\n",
        r.tag_frames, r.tag_applied, r.tag_rejected, r.tag_relocalized,
        r.tag_refused, r.mean_tag_ms);
    if (options.mode == vio::ReplayOptions::Mode::kVio &&
        options.tag_gyro_yaw_deg > 0.0) {
      std::printf(
          "TAGS yaw from the gyro (worse than %.1f deg or ambiguous): %d "
          "positions applied, %d rejected\n",
          options.tag_gyro_yaw_deg, r.tag_position_applied,
          r.tag_position_rejected);
    }
  }
  if (r.has_kitti) {
    std::printf(
        "KITTI drift (100-800 m): %.2f %%, %.2f deg/100 m (%d segments)\n",
        r.kitti.translation_percent, r.kitti.rotation_deg_per_100m,
        r.kitti.segments);
  }
}

// pvbench's mode contract (devTools/bench/pvbench/modes.py)
void WriteBench(const std::string& dir, const vio::ReplayResult& r) {
  std::ofstream est(dir + "/estimate.csv"), ms(dir + "/timing.csv");
  if (!est || !ms) throw std::runtime_error("cannot write to " + dir);
  est << "#timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z\n";
  ms << "#timestamp [ns],latency_ms\n";
  for (size_t i = 0; i < r.trajectory.size(); ++i) {
    const auto& s = r.trajectory[i];
    const Eigen::Quaterniond q(s.pose.linear());
    const vio::Vec3 p = s.pose.translation();
    char buf[256];
    std::snprintf(buf, sizeof(buf), "%lld,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f",
                  static_cast<long long>(s.timestamp_ns), p.x(), p.y(), p.z(),
                  q.w(), q.x(), q.y(), q.z());
    est << buf << '\n';
    ms << s.timestamp_ns << ',' << r.latency_ms[i] << '\n';
  }
}

bool SetFusion(vio::Eskf::Options& o, const std::string& key, double value) {
  if (key == "field_sigma_m") {
    o.field_sigma_m = value;
  } else if (key == "rest_gyro_sigma") {
    o.rest_gyro_sigma = value;
  } else if (key == "accel_inflation") {
    o.accel_inflation = value;
  } else if (key == "stale_after") {
    o.stale_after = value;
  } else if (key == "stale_gyro") {
    o.stale_gyro = value;
  } else if (key == "stale_accel") {
    o.stale_accel = value;
  } else if (key == "field_sigma_rad") {
    o.field_sigma_rad = value;
  } else if (key == "field_correlation_s") {
    o.field_correlation_s = value;
  } else if (key == "field_soft_gate") {
    o.field_soft_gate = value;
  } else if (key == "consistent_relocalize") {
    o.consistent_relocalize = value != 0.0;
  } else if (key == "recovery_check") {
    o.recovery_check = value != 0.0;
  } else if (key == "relocalize_after_rejections") {
    o.relocalize_after_rejections = static_cast<int>(value);
  } else if (key == "time_offset_sigma") {
    o.time_offset_sigma = value;
  } else if (key == "time_offset_walk") {
    o.time_offset_walk = value;
  } else if (key == "time_offset_initial") {
    o.time_offset_initial = value;
  } else if (key == "moving_start_tilt") {
    o.moving_start_tilt = value;
  } else if (key == "moving_start_speed") {
    o.moving_start_speed = value;
  } else if (key == "moving_start_robot_tilt") {
    o.moving_start_robot_tilt = value;
  } else {
    return false;
  }
  return true;
}

void CalibrateImu(const vio::EurocDataset& dataset,
                  const vio::ReplayOptions& options) {
  constexpr double kDeg = 57.29577951308232;
  // The left camera as the body: motions come out in its own axes
  vio::EurocSensor cam0 = dataset.cam0(), cam1 = dataset.cam1();
  cam1.T_BS = cam0.T_BS.inverse() * cam1.T_BS;
  cam0.T_BS = vio::Pose::Identity();
  vio::EstimatorOptions eo;
  eo.vo = options.vo;
  eo.map_reuse = false;
  vio::Estimator estimator(cam0, cam1, eo);
  vio::CameraImuCalibrator calibrator;
  for (const auto& s : dataset.imu()) calibrator.AddImu(s);
  const auto& frames = dataset.frames();
  const size_t n = options.max_frames > 0
                       ? std::min<size_t>(options.max_frames, frames.size())
                       : frames.size();
  const int64_t delay = static_cast<int64_t>(options.camera_delay_ms * 1e6);
  for (size_t k = 0; k < n; ++k) {
    const int64_t stamp = frames[k].timestamp_ns + delay;
    if (k == 0) estimator.Start(stamp);
    const auto e = estimator.Process(stamp, dataset.Left(frames[k]),
                                     dataset.Right(frames[k]));
    calibrator.AddFrame(e.vo,
                        estimator.rectifier().bodyFromRectifiedLeft().linear());
  }
  const vio::CameraImuCalibration c = calibrator.Solve();
  std::printf("CALIB %s%s\n", c.ok ? "ok" : "not ready: ", c.problem.c_str());
  std::printf(
      "CALIB %d motions, turned %.0f / %.0f / %.0f deg about the camera's x / "
      "y / z\n",
      c.motions, c.turned.x() * kDeg, c.turned.y() * kDeg, c.turned.z() * kDeg);
  std::printf(
      "CALIB offset %+.2f ms (+-%.2f), gyro bias %.4f %.4f %.4f rad/s, gyro "
      "scale %.3f, residual %.2f deg/s\n",
      c.time_offset_s * 1e3, c.time_offset_sigma_s * 1e3, c.gyro_bias.x(),
      c.gyro_bias.y(), c.gyro_bias.z(), c.gyro_scale, c.residual * kDeg);
  const vio::Mat3 truth = dataset.cam0().T_BS.linear();
  std::printf("CALIB rotation +-%.3f deg, %.3f deg from the dataset's\n",
              c.rotation_sigma_rad * kDeg,
              vio::LogSO3(truth.transpose() * c.R_imu_camera).norm() * kDeg);
}

// The server's own way through a recording it made (VioRecorder): LiveVio with
// the configuration of the day. Pairs the live estimator was too busy for are
// processed here, so the two agree closely, not exactly.
void ReplayLive(const std::string& dir, const vio::EurocDataset& dataset,
                int max_frames, const std::string& out_dir) {
  std::ifstream config_file(dir + "/live/config.json");
  if (!config_file) {
    throw std::runtime_error(dir +
                             "/live/config.json is missing: --live is "
                             "for recordings made by the server");
  }
  std::stringstream config;
  config << config_file.rdbuf();
  // Not in the background: pairs come faster here than they did live, so there
  // would be fewer results in time
  wpi::json settings = wpi::json::parse(config.str());
  settings["background"] = false;
  vio::LiveVio live(settings.dump());

  // What the server answered, by pair
  const bool tags = wpi::json::parse(config.str()).contains("tags");
  struct Answer {
    vio::Pose T;
    bool on_field;
  };
  std::map<int64_t, Answer> recorded;
  auto pose = [](const wpi::json& j) {
    const auto v = j.at("pose").get<std::vector<double>>();
    vio::Pose T = vio::Pose::Identity();
    T.translation() = vio::Vec3(v.at(0), v.at(1), v.at(2));
    T.linear() = Eigen::Quaterniond(v.at(3), v.at(4), v.at(5), v.at(6))
                     .normalized()
                     .toRotationMatrix();
    return T;
  };
  std::ifstream results(dir + "/live/results.jsonl");
  for (std::string line; std::getline(results, line);) {
    const auto j = wpi::json::parse(line, nullptr, false);
    if (j.is_discarded()) continue;  // cut short when the power went
    if (j.value("status", "") == "running" && j.contains("pose")) {
      // Older recordings do not say: then only tags could place the robot
      recorded[j.at("pairNs").get<int64_t>()] = {pose(j),
                                                 j.value("onField", tags)};
    }
  }

  std::ofstream est, ms;
  if (!out_dir.empty()) {
    est.open(out_dir + "/estimate.csv");
    ms.open(out_dir + "/timing.csv");
    if (!est || !ms) throw std::runtime_error("cannot write to " + out_dir);
    est << "#timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z\n";
    ms << "#timestamp [ns],latency_ms\n";
  }
  // What robot code said, with the pair it was given before
  struct FieldPose {
    int64_t pair_ns, stamp_ns, id;
    vio::Pose T;
    double position_sigma, yaw_sigma;
  };
  std::vector<FieldPose> told;
  std::ifstream field_poses(dir + "/live/field_poses.csv");
  for (std::string line; std::getline(field_poses, line);) {
    long long pair, stamp, id;
    double x, y, z, qw, qx, qy, qz, s, yaw;
    if (std::sscanf(line.c_str(),
                    "%lld,%lld,%lld,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &pair,
                    &stamp, &id, &x, &y, &z, &qw, &qx, &qy, &qz, &s,
                    &yaw) != 12) {
      continue;  // the header, or cut short
    }
    vio::Pose T = vio::Pose::Identity();
    T.translation() = vio::Vec3(x, y, z);
    T.linear() =
        Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
    told.push_back({pair, stamp, id, T, s, yaw});
  }
  size_t next_told = 0;

  const auto& frames = dataset.frames();
  const auto& imu = dataset.imu();
  const size_t n = max_frames > 0 ? std::min<size_t>(max_frames, frames.size())
                                  : frames.size();
  size_t next_imu = 0;
  int running = 0, restarts = 0;
  std::vector<std::pair<Answer, Answer>> both;  // recorded, now
  for (size_t k = 0; k < n; ++k) {
    const int64_t stamp = frames[k].timestamp_ns;
    while (next_imu < imu.size() &&
           (imu[next_imu].timestamp_ns <= stamp || !live.Ready(stamp))) {
      live.AddImu(imu[next_imu++]);
    }
    for (; next_told < told.size() && told[next_told].pair_ns <= stamp;
         ++next_told) {
      const FieldPose& p = told[next_told];
      live.SetFieldPose(p.id, p.stamp_ns, p.T, p.position_sigma, p.yaw_sigma);
    }
    const auto j = wpi::json::parse(
        live.Process(stamp, dataset.Left(frames[k]), dataset.Right(frames[k])));
    restarts = j.value("restarts", 0);
    if (j.value("status", "") != "running" || !j.contains("pose")) continue;
    ++running;
    const vio::Pose now = pose(j);
    if (est.is_open()) {
      char buf[256];
      const Eigen::Quaterniond q(now.linear());
      const vio::Vec3 p = now.translation();
      std::snprintf(buf, sizeof(buf),
                    "%lld,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n",
                    j.at("timestampNs").get<long long>(), p.x(), p.y(), p.z(),
                    q.w(), q.x(), q.y(), q.z());
      est << buf;
      ms << j.at("timestampNs").get<long long>() << ','
         << j.value("computeMs", 0.0) << '\n';
    }
    const auto it = recorded.find(stamp);
    if (it != recorded.end()) {
      both.emplace_back(it->second, Answer{now, j.at("onField").get<bool>()});
    }
  }
  std::printf("LIVE %zu pairs, %d with a pose, %d restarts\n", n, running,
              restarts);
  if (both.empty()) {
    std::printf("LIVE the server had no pose to compare with\n");
    return;
  }
  // On the field the two are in the same frame. Otherwise a pose is relative to
  // where VIO started, which may have been before the recording did: take both
  // from their first common pair
  vio::Pose T = vio::Pose::Identity();
  std::vector<double> metres, degrees;
  for (size_t i = 0; i < both.size(); ++i) {
    const auto& [then, now] = both[i];
    if (i == 0 || then.on_field != both[i - 1].first.on_field ||
        now.on_field != both[i - 1].second.on_field) {
      T = then.on_field && now.on_field ? vio::Pose::Identity()
                                        : then.T * now.T.inverse();
    }
    const vio::Pose d = then.T.inverse() * T * now.T;
    metres.push_back(d.translation().norm());
    degrees.push_back(vio::LogSO3(d.linear()).norm() * 57.29577951308232);
  }
  const double last_m = metres.back(), last_deg = degrees.back();
  std::sort(metres.begin(), metres.end());
  std::sort(degrees.begin(), degrees.end());
  std::printf(
      "LIVE against the server's %zu poses: median %.4f m, %.3f deg; max %.4f "
      "m, %.3f deg; at the end %.4f m, %.3f deg\n",
      both.size(), metres[metres.size() / 2], degrees[degrees.size() / 2],
      metres.back(), degrees.back(), last_m, last_deg);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    Usage();
    return 2;
  }
  std::string dataset_dir, out_path, out_dir;
  bool bundle_adjustment = false, has_config = false;
  bool calibrate_imu = false, live = false;
  std::vector<std::string> vo_fields;
  vio::ReplayOptions options;
  if (const char* env = std::getenv("VIO_PRESETS")) options.presets_path = env;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s needs a value\n", a.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--mode") {
      const std::string m = next();
      if (m == "vo") {
        options.mode = vio::ReplayOptions::Mode::kVo;
      } else if (m == "vio") {
        options.mode = vio::ReplayOptions::Mode::kVio;
      } else {
        std::fprintf(stderr, "unknown mode %s\n", m.c_str());
        return 2;
      }
    } else if (a == "--imu-preset") {
      options.imu_preset = next();
    } else if (a == "--presets") {
      options.presets_path = next();
    } else if (a == "--config") {
      // Only the "vo" block matters: the camera comes from the dataset
      options.vo = vio::StereoConfig::Load(next()).vo;
      has_config = true;
    } else if (a == "--baseline") {
      options.vo = vio::VoConfig::StereoVo();
      options.map_reuse = false;
    } else if (a == "--trace") {
      options.trace_path = next();
    } else if (a == "--ba") {
      bundle_adjustment = true;
    } else if (a == "--imu-noise-scale") {
      options.imu_noise_scale = std::atof(next().c_str());
    } else if (a == "--live") {
      live = true;
    } else if (a == "--calibrate-imu") {
      calibrate_imu = true;
    } else if (a == "--degrade-imu") {
      options.degrade_imu = next();
    } else if (a == "--degrade-seed") {
      options.degrade_seed = std::strtoull(next().c_str(), nullptr, 10);
    } else if (a == "--vibration") {
      options.vibration = next();
    } else if (a == "--mount-error-deg") {
      options.mount_error_deg = std::atof(next().c_str());
    } else if (a == "--out") {
      out_path = next();
    } else if (a == "--max-frames") {
      options.max_frames = std::atoi(next().c_str());
    } else if (a == "--tags") {
      options.tags = true;
    } else if (a == "--tag-gyro-yaw") {
      options.tag_gyro_yaw_deg = std::atof(next().c_str());
    } else if (a == "--tag-rounds") {
      options.tag_rounds = std::atoi(next().c_str());
    } else if (a == "--tag-trace") {
      options.tag_trace_path = next();
    } else if (a == "--tag-sigma") {
      double deg = 0.0;
      if (std::sscanf(next().c_str(), "%lf,%lf",
                      &options.tag_options.tag_sigma_m, &deg) != 2) {
        std::fprintf(stderr, "--tag-sigma needs M,DEG\n");
        return 2;
      }
      options.tag_options.tag_sigma_rad = deg / 57.29577951308232;
    } else if (a == "--tag-detector") {
      const std::string which = next();
      if (which != "napa" && which != "apriltag") {
        std::fprintf(stderr, "--tag-detector needs napa or apriltag\n");
        return 2;
      }
      options.tag_options.napa = which == "napa";
    } else if (a == "--tag-threads") {
      options.tag_options.threads = std::atoi(next().c_str());
    } else if (a == "--tag-decimate") {
      options.tag_options.decimate = std::atof(next().c_str());
    } else if (a == "--map-sigma") {
      options.tag_options.map_sigma_m = std::atof(next().c_str());
    } else if (a == "--map-reuse") {
      options.map_reuse = true;
    } else if (a == "--no-map-reuse") {
      options.map_reuse = false;
    } else if (a == "--min-detour") {
      options.map.min_detour = std::atof(next().c_str());
    } else if (a == "--tracking-width") {
      options.tracking_width = std::atoi(next().c_str());
    } else if (a == "--background") {
      auto& b = options.background;
      b.on = true;
      if (std::sscanf(next().c_str(), "%lf,%lf", &b.tags_ms, &b.map_ms) != 2) {
        std::fprintf(stderr, "--background needs TAGS_MS,MAP_MS\n");
        return 2;
      }
    } else if (a == "--background-cpus") {
      int from = 0, to = 0;
      if (std::sscanf(next().c_str(), "%d-%d", &from, &to) != 2) {
        std::fprintf(stderr, "--background-cpus needs FIRST-LAST\n");
        return 2;
      }
      for (int c = from; c <= to; ++c) options.background.cpus.push_back(c);
    } else if (a == "--threads") {
      cv::setNumThreads(std::atoi(next().c_str()));
    } else if (a == "--vo") {
      vo_fields.push_back(next());
    } else if (a == "--no-gt-start") {
      options.start_at_ground_truth = false;  // the default
    } else if (a == "--gt-start") {
      options.start_at_ground_truth = true;
    } else if (a == "--robot") {
      options.level_up = vio::Vec3::UnitZ();
    } else if (a == "--level-up") {
      vio::Vec3 up;
      if (std::sscanf(next().c_str(), "%lf,%lf,%lf", &up.x(), &up.y(),
                      &up.z()) != 3 ||
          !(up.norm() > 0.5)) {
        std::fprintf(stderr, "--level-up needs X,Y,Z\n");
        return 2;
      }
      options.level_up = up.normalized();
    } else if (a == "--start-error") {
      if (std::sscanf(next().c_str(), "%lf,%lf,%lf", &options.start_error_m,
                      &options.start_error_yaw_deg,
                      &options.start_error_tilt_deg) != 3) {
        std::fprintf(stderr, "--start-error needs M,YAW_DEG,TILT_DEG\n");
        return 2;
      }
    } else if (a == "--placed-start") {
      double m = 0.0, yaw = 0.0;
      if (std::sscanf(next().c_str(), "%lf,%lf", &m, &yaw) != 2) {
        std::fprintf(stderr, "--placed-start needs M,YAW_DEG\n");
        return 2;
      }
      options.placed_start = {m, yaw};
    } else if (a == "--compute-ms") {
      options.compute_ms = std::atof(next().c_str());
    } else if (a == "--camera-delay-ms") {
      options.camera_delay_ms = std::atof(next().c_str());
    } else if (a == "--camera-jitter-ms") {
      options.camera_jitter_ms = std::atof(next().c_str());
    } else if (a == "--camera-delay-step-ms") {
      options.camera_delay_step_ms = std::atof(next().c_str());
    } else if (a == "--imu-late-ms") {
      options.imu_late_ms = std::atof(next().c_str());
    } else if (a == "--blackout") {
      if (std::sscanf(next().c_str(), "%lf,%lf", &options.blackout_start_s,
                      &options.blackout_length_s) != 2) {
        std::fprintf(stderr, "--blackout needs START,LENGTH\n");
        return 2;
      }
    } else if (a == "--xfeat") {
      options.xfeat_model = next();
    } else if (a == "--xfeat-recover") {
      options.xfeat_recover = true;
    } else if (a == "--xfeat-places") {
      options.xfeat_places = true;
    } else if (a == "--tight") {
      options.tight = true;
    } else if (a == "--window-ms") {
      options.background.window_ms = std::atof(next().c_str());
    } else if (a == "--window") {
      const std::string field = next();
      const size_t eq = field.find('=');
      if (eq == std::string::npos ||
          !options.window.Set(field.substr(0, eq),
                              std::atof(field.c_str() + eq + 1))) {
        std::fprintf(stderr, "--window: no such field: %s\n", field.c_str());
        return 2;
      }
    } else if (a == "--fusion") {
      const std::string field = next();
      const size_t eq = field.find('=');
      if (eq == std::string::npos ||
          !SetFusion(options.fusion, field.substr(0, eq),
                     std::atof(field.c_str() + eq + 1))) {
        std::fprintf(stderr, "--fusion: no such field: %s\n", field.c_str());
        return 2;
      }
    } else if (a == "--out-dir") {
      out_dir = next();
    } else if (a == "-h" || a == "--help") {
      Usage();
      return 0;
    } else if (!a.empty() && a[0] == '-') {
      std::fprintf(stderr, "unknown option %s\n", a.c_str());
      Usage();
      return 2;
    } else {
      dataset_dir = a;
    }
  }
  // KITTI checks the port against Stereo_VO, so it keeps Stereo_VO's settings
  const bool kitti = vio::KittiSequence::IsKitti(dataset_dir);
  if (kitti) {
    if (!has_config) options.vo = vio::VoConfig::StereoVo();
    options.map_reuse = false;
  }
  // After the loop: --config replaces the whole vo block
  if (bundle_adjustment) options.vo.bundle_adjustment = true;
  for (const auto& field : vo_fields) {
    const size_t eq = field.find('=');
    if (eq == std::string::npos ||
        !options.vo.Set(field.substr(0, eq),
                        std::atof(field.c_str() + eq + 1))) {
      std::fprintf(stderr, "--vo: no such field: %s\n", field.c_str());
      return 2;
    }
  }
  try {
    if (kitti) {
      const auto sequence = vio::KittiSequence::Load(dataset_dir);
      options.progress = [](int k, int n) {
        if (k % 100 == 0 || k == n) std::fprintf(stderr, "\rframe %d/%d", k, n);
      };
      const vio::ReplayResult r = vio::RunKittiReplay(sequence, options);
      std::fprintf(stderr, "\n");
      if (!out_path.empty()) vio::WriteTum(out_path, r.trajectory);
      PrintResult(r, options);
      return 0;
    }
    const vio::EurocDataset dataset(dataset_dir);
    if (live) {
      ReplayLive(dataset_dir, dataset, options.max_frames, out_dir);
      return 0;
    }
    if (calibrate_imu) {
      CalibrateImu(dataset, options);
      return 0;
    }
    options.progress = [](int k, int n) {
      if (k % 100 == 0 || k == n) std::fprintf(stderr, "\rframe %d/%d", k, n);
    };
    const vio::ReplayResult r = vio::RunReplay(dataset, options);
    std::fprintf(stderr, "\n");
    if (!out_path.empty()) vio::WriteTum(out_path, r.trajectory);
    if (!out_dir.empty()) WriteBench(out_dir, r);
    PrintResult(r, options);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "vioReplay: %s\n", e.what());
    return 1;
  }
  return 0;
}
