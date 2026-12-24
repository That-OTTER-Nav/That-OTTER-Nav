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

#pragma once

#include <functional>
#include <optional>
#include <string>

#include "vio/StereoConfig.h"
#include "vio/replay/Euroc.h"
#include "vio/replay/Metrics.h"
#include "vio/tags/TagLocalizer.h"

// Runs the VO (mode a) or the VIO filter (mode b) over a dataset and scores
// it against its ground truth. The vioReplay tool is a command line around
// this; the tests call it directly.
namespace vio {

struct ReplayOptions {
  enum class Mode { kVo, kVio };
  Mode mode = Mode::kVo;
  VoConfig vo;
  // IMU noise for mode b: the dataset's imu0/sensor.yaml, else this preset
  // (from imu-presets.json), else the preset photonvision.json names
  std::optional<std::string> imu_preset;
  std::string presets_path;
  // Multiplies the IMU white-noise densities (Eskf::Options::noise_inflation):
  // datasheet and static-calibration figures leave out vibration
  double imu_noise_scale = 1.0;
  // Mode b on a worse IMU: replace the dataset's readings with what this
  // preset would have read (ImuDegrader), and give the filter that preset's
  // noise. Needs imu0/sensor.yaml for the source's own noise.
  std::optional<std::string> degrade_imu;
  uint64_t degrade_seed = 1;
  double mount_error_deg = 0.0;  // an IMU mount error the filter is not told
  // With degrade_imu: add an FRC drivetrain's measured vibration ("swerve",
  // ImuDegrader::Vibration::Swerve) to the accelerometer, and add its level
  // to the filter's accelerometer noise. "none": no vibration.
  std::string vibration = "none";
  int max_frames = 0;  // 0: all
  // Start at the ground-truth pose (and velocity), when there is one;
  // otherwise mode b levels itself from the first 0.2 s of IMU
  bool start_at_ground_truth = true;
  std::function<void(int frame, int frames)> progress;
  // Optional per-frame CSV (mode b): time, VO and filter state, ground truth
  std::string trace_path;
  // AprilTag field poses from the left camera's raw images (the dataset's
  // field.json) as absolute updates, in both modes. Mode a then runs the
  // PoseFilter (VO motion + tags) instead of chaining VO alone.
  bool tags = false;
  TagLocalizer::Options tag_options;
  // Mode b with tags: a lone tag with an ambiguous pose, or a frame whose tags
  // give the yaw worse than this (1 sigma, deg), corrects only the position,
  // with the rotation from the filter (so from the gyro). 180: ambiguous tags
  // only; a weak yaw still counts, with its covariance. 0: off, ambiguous
  // tags are dropped. Mode a ignores it.
  double tag_gyro_yaw_deg = 180.0;
  // Optional per-detection CSV: time, tags, PnP result against the truth
  std::string tag_trace_path;
  // Correct drift against remembered views (KeyframeMap), in both modes.
  // KITTI replays ignore it.
  bool map_reuse = true;
};

// KITTI's own drift metric (devkit evaluate_odometry): relative pose errors
// over every 100, 200, ... 800 m segment, starting each 10 frames, divided by
// the segment length and averaged. See KittiSegmentError (vio/replay/Kitti.h).
struct KittiDrift {
  double translation_percent = 0.0;
  double rotation_deg_per_100m = 0.0;
  int segments = 0;
};

struct ReplayResult {
  Trajectory trajectory;  // body poses in the world frame
  int frames = 0;
  int pnp_failures = 0;
  int rejected_updates = 0;  // mode b: VO motions the filter gated out
  int recoveries =
      0;  // mode b: recoveries after VO motions kept failing the gate
  int stationary_updates = 0;  // mode b: frames held at rest
  // Compute per frame, without reading the images: rectification, VO, fusion,
  // map reuse and tags
  double mean_frame_ms = 0.0;
  double mean_rectify_ms = 0.0;  // its rectification share
  double p95_frame_ms = 0.0;
  double max_frame_ms = 0.0;
  double mean_features = 0.0;  // tracked per frame, and with stereo depth
  double mean_with_depth = 0.0;
  double stereo_pitch_deg = 0.0;  // learned by stereo_autocal
  double stereo_roll_deg = 0.0;
  int map_keyframes = 0;
  int map_applied = 0;
  int map_rejected = 0;
  int map_relocalized = 0;
  double mean_map_ms = 0.0;
  double mean_ba_ms = 0.0;           // bundle adjustment's share
  int ba_restarts = 0;               // bundle adjustment windows that failed
  double mean_stereo_factors = 0.0;  // per frame
  double mean_new_landmarks = 0.0;
  double mean_retired_landmarks = 0.0;
  bool has_ground_truth = false;
  ErrorStats ate;
  // Without the alignment: what a robot on the field sees once tags (or
  // the start at the ground truth) put it in the field frame
  ErrorStats ate_unaligned;
  // With tags: frames with a known tag, field poses applied, rejected by
  // the filter's gate, re-anchored on, and refused by the localizer
  int tag_frames = 0;
  int tag_applied = 0;
  int tag_rejected = 0;
  int tag_relocalized = 0;
  int tag_refused = 0;
  // Of the frames with a known tag: position-only updates (tag_gyro_yaw_deg)
  int tag_position_applied = 0;
  int tag_position_rejected = 0;
  double mean_tag_ms = 0.0;
  RelativeError rpe;
  bool has_kitti = false;  // KITTI sequences with ground truth
  KittiDrift kitti;
};

ReplayResult RunReplay(const EurocDataset& dataset,
                       const ReplayOptions& options);

}  // namespace vio
