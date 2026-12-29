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

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "vio/StereoConfig.h"
#include "vio/StereoOdometry.h"
#include "vio/backend/InertialWindow.h"
#include "vio/fusion/Fusion.h"
#include "vio/imu/Imu.h"
#include "vio/map/KeyframeMap.h"
#include "vio/math/Se3.h"
#include "vio/replay/StereoRectifier.h"
#include "vio/tags/TagLocalizer.h"

namespace vio {

struct EstimatorOptions {
  // kVo: stereo VO alone (mode a). kVio: with an IMU (mode b). Mode c is
  // either one, with its poses handed to WPILib (VisionMeasurement.h).
  enum class Mode { kVo, kVio };
  Mode mode = Mode::kVo;
  VoConfig vo;
  Eskf::Options imu;  // kVio: noise from the IMU's preset, and filter settings
  // Correct drift against remembered views (KeyframeMap)
  bool map_reuse = true;
  // kVio with tags: a lone tag with an ambiguous pose, or a frame whose tags
  // give the yaw worse than this (1 sigma, deg), corrects only the position,
  // with the rotation from the filter (so from the gyro). 180: ambiguous tags
  // only. 0: off, ambiguous tags are dropped.
  double tag_gyro_yaw_deg = 180.0;
  // kVio on a robot: the direction in the body (IMU) frame that points up when
  // the robot stands level. Used only for a start in motion, when the
  // accelerometer does not show which way is up.
  std::optional<Vec3> level_up;
  // kVio, an experiment (devTools/bench/ABLATION.md): the pose follows the
  // motion of the last views, their points and the IMU solved together
  // (InertialWindow). The Eskf runs beside it as ever: it starts the window,
  // and its motion stands in where the window has none. Without tags and
  // map_reuse only: nothing corrects this pose.
  bool tight = false;
  InertialWindow::Options window;
};

// The filter at one point of a frame's processing. Mode a has no velocity,
// biases or time offset: they stay zero.
struct FilterState {
  Pose T_world_body = Pose::Identity();
  Vec3 velocity = Vec3::Zero();  // world frame, m/s
  Vec3 gyro_bias = Vec3::Zero();
  Vec3 accel_bias = Vec3::Zero();
  double time_offset_s = 0.0;
  double time_offset_sigma_s = 0.0;
};

// What one frame's tags did to the filter
struct TagUpdate {
  std::vector<TagDetection> detections;
  TagLocalizer::Result result;
  enum class Kind { kNone, kPose, kPosition } kind = Kind::kNone;
  // Of a pose or position update; nothing when it was refused before that
  std::optional<UpdateResult> update;
  double nis = -1.0;
  // "applied", "rejected", "relocalized", "position applied", ... or why the
  // tags were refused. Empty without a known tag.
  std::string outcome;
};

// What happened in one frame, and where it left the robot
struct EstimatorFrame {
  VoFrame vo;
  // The body in the world frame: the field's once `on_field`, else the frame
  // of the start
  Pose T_world_body = Pose::Identity();
  Mat6 covariance = Mat6::Zero();  // right perturbation, [rot; trans]
  Vec3 velocity = Vec3::Zero();
  // When the estimator believes the image was taken
  int64_t timestamp_ns = 0;
  // With a tag map: a tag has placed the filter on the field. Without one:
  // always, since the start is the only frame there is.
  bool placed = false;

  UpdateResult vo_update = UpdateResult::kApplied;  // mode b
  double vo_nis = 0.0;
  bool stationary = false;
  bool tight = false;  // the motion is InertialWindow's
  double window_ms = 0.0;
  FilterState after_vo, before_tags, after_tags;
  std::optional<TagUpdate> tags;
  std::optional<UpdateResult> map_update;

  double rectify_ms = 0.0, tag_ms = 0.0, map_ms = 0.0, total_ms = 0.0;
};

// The whole estimator, one stereo frame at a time: rectification, VO, the
// filter, AprilTags and place recognition. The robot and the replay tool run
// this same code. It sees only what has been given to it, so nothing that a
// robot would not have yet.
//
//   Estimator e(cam0, cam1, options, tags);
//   e.AddImu(...)                      as readings arrive (kVio)
//   if (e.started() || e.Start(stamp)) frame = e.Process(stamp, left, right)
//
// Not thread-safe: one thread calls everything.
class Estimator {
 public:
  // cam0 (left) and cam1 (right): intrinsics and T_BS, the camera's pose in
  // the body frame. The body is the IMU in kVio, any frame fixed to the robot
  // in kVo. `tags` must be for cam0; none: no tags. Throws
  // std::invalid_argument for a calibration that cannot be used.
  Estimator(const EurocSensor& cam0, const EurocSensor& cam1,
            const EstimatorOptions& options,
            std::unique_ptr<TagLocalizer> tags = nullptr);

  // Readings in time order, kept until the frame that needs them
  void AddImu(const ImuSample& sample);

  // Start at the origin. kVio first levels itself from the readings of the
  // 0.2 s before t0_ns; false when there are none yet.
  bool Start(int64_t t0_ns);
  // Start at a known pose and velocity
  void StartAt(int64_t t0_ns, const Pose& T_world_body, const Vec3& velocity);
  // Move the start (after Start), taking the new pose as the place on the
  // field
  void OverrideStart(const Pose& T_world_body);
  // Take a pose from outside, such as robot code, as where the body is on the
  // field now: after Start, between two frames. Tags and remembered views
  // correct it from then on. In kVio only the heading and position are used:
  // the filter knows its tilt better. 1 sigma, m and rad.
  // `frame`: the last frame's result, brought up to date.
  void SetFieldPose(const Pose& T_field_body, double position_sigma,
                    double yaw_sigma, EstimatorFrame* frame = nullptr);
  bool started() const { return started_; }

  // IMU time at which an image with this stamp was taken: Process uses the
  // readings up to then, so have them first
  int64_t ImageTime(int64_t stamp_ns) const;

  // Raw grayscale images taken at the same time
  EstimatorFrame Process(int64_t stamp_ns, const cv::Mat& raw_left,
                         const cv::Mat& raw_right);

  // The filter has a place in the field frame (see EstimatorFrame::placed)
  bool placed() const;
  FilterState state() const;
  const StereoRectifier& rectifier() const { return rectifier_; }
  const StationaryDetector& stillness() const { return still_; }
  StereoOdometry& vo() { return vo_; }
  size_t mapSize() const { return map_ ? map_->size() : 0; }

  static constexpr int64_t kLevelling_ns = 200'000'000;

 private:
  bool vio() const { return options_.mode == EstimatorOptions::Mode::kVio; }
  void UpdateFromVo(int64_t stamp_ns, EstimatorFrame* out);
  // The motion since the last frame from InertialWindow, if it has one
  std::optional<Pose> SolveWindow(int64_t taken_ns, const VoFrame& vo,
                                  EstimatorFrame* out);
  void AddWindowImu(const ImuSample& sample);
  void CheckMovingStart(int64_t stamp_ns, const VoFrame& vo);
  void UpdateFromTags(int64_t stamp_ns, const cv::Mat& raw_left,
                      EstimatorFrame* out);
  void UpdateFromMap(int64_t stamp_ns, EstimatorFrame* out);

  EstimatorOptions options_;
  StereoRectifier rectifier_;
  StereoOdometry vo_;
  std::unique_ptr<TagLocalizer> tags_;
  std::optional<Eskf> eskf_;               // kVio
  std::optional<PoseFilter> pose_filter_;  // kVo with tags or a map
  std::optional<KeyframeMap> map_;
  std::optional<InertialWindow> window_;  // EstimatorOptions::tight
  // The readings since the last frame, for it
  std::vector<Preintegration::Step> steps_;
  ImuSample last_imu_;
  bool has_imu_ = false;
  int64_t steps_until_ns_ = 0;
  std::vector<InertialWindow::Sighting> start_window_;
  Pose tight_pose_ = Pose::Identity(), eskf_before_ = Pose::Identity();
  int window_starved_ = 0;  // frames in a row with too few points
  StationaryDetector still_;
  std::deque<ImuSample> imu_;
  Pose X_, X_inv_;  // rectified left camera -> body
  Mat6 Ad_X_;

  bool started_ = false;
  int64_t start_ns_ = 0;
  Pose start_ = Pose::Identity();
  bool first_ = true;
  // Levelled from the accelerometer, and no image has shown yet whether the
  // body was at rest then
  bool check_start_ = false;
  // It was not: the tilt is still being found
  bool finding_tilt_ = false;
  int64_t last_start_stamp_ns_ = 0;
  Pose previous_ = Pose::Identity();  // the filter's pose at the last frame
  Mat6 last_cov_ = Mat6::Identity() * 1e-4;
  Pose last_motion_ = Pose::Identity();
  cv::Mat left_, right_;
};

}  // namespace vio
