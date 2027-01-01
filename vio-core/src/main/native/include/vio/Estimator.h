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
#include <future>
#include <map>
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
  // Track on images at most this wide, shrunk in proportion. 0: as large as the
  // camera's. Tags are always looked for in the camera's own image.
  // Of 1280 wide images, 640 was the more accurate (devTools/bench/SPEED.md).
  int tracking_width = 0;
  Eskf::Options imu;  // kVio: noise from the IMU's preset, and filter settings
  // Correct drift against remembered views (KeyframeMap)
  bool map_reuse = true;
  KeyframeMap::Options map;
  // kVio with tags: a lone tag with an ambiguous pose, or a frame whose tags
  // give the yaw worse than this (1 sigma, deg), corrects only the position,
  // with the rotation from the filter (so from the gyro). 180: ambiguous tags
  // only. 0: off, ambiguous tags are dropped.
  double tag_gyro_yaw_deg = 180.0;
  // kVio with tags: solve their corners together with what the filter knows,
  // in up to this many rounds (TagLocalizer::LocalizeNear). 0: off, the tags'
  // own pose goes in.
  int tag_rounds = 3;
  // Look for tags and remembered views on two threads of their own, so that a
  // frame's pose does not wait for them. Each takes the newest frame when it is
  // done with its last one. What it finds is applied to the frame it was found
  // in, and the filter steps since are run again, so it counts as much as if it
  // had come at once; only the poses given meanwhile did not have it.
  struct Background {
    bool on = false;
    // For repeatable tests: pretend that they take this long, in image time.
    // 0: as long as they do.
    double tags_ms = 0.0;
    double map_ms = 0.0;
    double window_ms = 0.0;
    // Linux: the CPU cores that they run on, such as a board's small ones, so
    // that VIO has the fast ones to itself. Empty: any.
    std::vector<int> cpus{};
  };
  Background background;
  // kVio on a robot: the direction in the body (IMU) frame that points up when
  // the robot stands level: learned (LevelCalibration.h), or from where the
  // camera is mounted. Used only for a start in motion, when the accelerometer
  // does not show which way is up.
  std::optional<Vec3> level_up;
  // kVio: every window.period_s, solve the last views, their points and the IMU
  // together (InertialWindow), and let the filter's pose follow the motion that
  // gives. The filter starts the window, checks it, and its own motion stands
  // in where the window has none; tags and remembered views correct the filter
  // as ever. It rests while tags are seen (window.after_tags_s). With
  // Background, on a third thread.
  bool tight = false;
  InertialWindow::Options window;
  // XFeat (vio/frontend/XFeat.h): to find features the tracker lost, and with
  // map_reuse to know places again. Where it cannot run, the estimator goes on
  // without: xfeatProblem().
  bool xfeat_recover = false;
  bool xfeat_places = false;
  std::string xfeat_model;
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
  int64_t stamp_ns = 0;  // of the image: with Background, an earlier frame's
  double detect_ms = 0.0;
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
  bool tight = false;          // a result of InertialWindow has come in
  bool tight_refused = false;  // ... and was not believed
  double window_ms = 0.0;
  // Mode b: neither the image nor the IMU shows motion. Unlike `stationary`,
  // it says nothing of what the filter was told.
  bool at_rest = false;
  double tilt_sigma = 0.0;  // mode b: rad, the larger of its two directions
  FilterState after_vo, before_tags, after_tags;
  // Every frame with tags on; with Background, when a result has come in
  std::optional<TagUpdate> tags;
  std::optional<UpdateResult> map_update;

  double rectify_ms = 0.0, tag_ms = 0.0, map_ms = 0.0, total_ms = 0.0;
  double rerun_ms = 0.0;  // Background: applying what came in late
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
// Not thread-safe: one thread calls everything. The threads of Background are
// its own, and only see copies.
class Estimator {
 public:
  // cam0 (left) and cam1 (right): intrinsics and T_BS, the camera's pose in
  // the body frame. The body is the IMU in kVio, any frame fixed to the robot
  // in kVo. `tags` must be for cam0; none: no tags. Throws
  // std::invalid_argument for a calibration that cannot be used.
  Estimator(const EurocSensor& cam0, const EurocSensor& cam1,
            const EstimatorOptions& options,
            std::unique_ptr<TagLocalizer> tags = nullptr);
  Estimator(const Estimator&) = delete;
  Estimator& operator=(const Estimator&) = delete;

  // Readings in time order, kept until the frame that needs them
  void AddImu(const ImuSample& sample);

  // With Background and tags: what someone else found in the left image of the
  // pair with this stamp, also when that is nothing. Before the Process of
  // that pair, or up to kTagsLate_ns of images after it. While these come, the
  // estimator does not look for tags itself.
  void AddTags(int64_t stamp_ns, std::vector<TagDetection> detections);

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
  // The window (EstimatorOptions::tight) is at work, not resting or stopped.
  // As of the last frame.
  bool tightActive() const { return tight_active_; }
  // Why XFeat does not run though asked for; empty while it does
  std::string xfeatProblem() const;
  size_t mapSize() const { return map_ ? map_->size() : 0; }

  static constexpr int64_t kLevelling_ns = 200'000'000;
  static constexpr int64_t kTagsLate_ns = 500'000'000;

 private:
  bool vio() const { return options_.mode == EstimatorOptions::Mode::kVio; }

  // What a frame gave the filter, and the filter before the frame's tags and
  // remembered view, to go back to when they come in late
  struct Step {
    int64_t stamp_ns = 0;
    // The body's motion since the last frame. None: the first frame, or (kVio)
    // VO is blind.
    std::optional<Pose> motion;
    Mat6 covariance = Mat6::Zero();
    std::optional<Vec3> still_gyro;  // kVio, at rest: the mean gyro reading
    std::optional<Vec3> rest_gyro;   // the same, with VO at work
    // kVio: this frame showed that the start was in motion
    bool moving_start = false;
    bool at_rest = false;  // kVio: see EstimatorFrame

    struct Tags {
      std::vector<TagDetection> detections;
      TagLocalizer::Result result;
      double detect_ms = 0.0;
      bool reported = false;
      bool relocalized = false;
    };
    std::optional<Tags> tags;
    std::optional<PoseMeasurement> map;
    bool map_reported = false;

    std::optional<Pose> tight;  // chain_ here, by the window's motion

    Pose chain = Pose::Identity();
    std::optional<Eskf> eskf;
    std::optional<PoseFilter> pose_filter;
    uint64_t next_imu = 0;
    Pose T_world_body = Pose::Identity();  // after all of it
  };
  // Work on another thread, for one frame
  template <typename T>
  struct Job {
    std::future<T> result;
    int64_t stamp_ns = 0;
    bool stale = false;  // not wanted any more
  };

  void PropagateImu(int64_t stamp_ns);
  // The first reading after the last image, if it is here
  const ImuSample* NextImu() const;
  Step MakeStep(int64_t stamp_ns, const VoFrame& vo);
  bool ShowsMovingStart(int64_t stamp_ns, const VoFrame& vo);
  void UpdateFindingTilt(int64_t stamp_ns);
  void ApplyVo(const Step& step, EstimatorFrame* out);
  Step::Tags FindTags(int64_t stamp_ns, const cv::Mat& raw_left) const;
  // The field pose to give the filter for this step's tags
  PoseMeasurement RefineTags(const Step& step) const;
  void ApplyTags(Step* step, EstimatorFrame* out);
  void ApplyMap(Step* step, EstimatorFrame* out);
  void Save(Step* step) const;
  // Background: take in what is ready, then hand out this frame. Returns the
  // time spent waiting for a pretended delay to match (ms).
  double Collect(int64_t stamp_ns, EstimatorFrame* out);
  void HandOut(int64_t stamp_ns, const cv::Mat& raw_left);
  // The filter again from steps_[first] on, with what has come in for it
  void Rerun(size_t first, EstimatorFrame* out);
  Step* FindStep(int64_t stamp_ns);
  // Tags have been given (AddTags) for an image shortly before this one
  bool GetsTags(int64_t stamp_ns) const;
  void ClearMap();  // the filter's frame moved
  void Forget();    // the filter was set to something else

  // EstimatorOptions::tight: what a solve gave
  struct WindowResult {
    std::optional<InertialWindow::Motion> motion;
    double ms = 0.0;
  };
  void AddWindowImu(const ImuSample& sample);
  // A tag was seen shortly before this image, so the window rests
  bool SeesTags(int64_t stamp_ns) const;
  // Start the window, or give it this frame, when it is free and due
  void HandOutWindow(int64_t stamp_ns, const VoFrame& vo);
  void StartWindow(int64_t stamp_ns,
                   const std::vector<InertialWindow::Sighting>& sightings);
  // Put a result with its frame; none: it is of no use
  Step* TakeWindow(WindowResult result, EstimatorFrame* out);
  void ApplyTight(const Step& step);
  // The filter moved from `before` to where it is: add that to chain_
  void Chain(const Pose& before);

  EstimatorOptions options_;
  StereoRectifier rectifier_;
  StereoOdometry vo_;
  std::unique_ptr<TagLocalizer> tags_;
  std::optional<Eskf> eskf_;               // kVio
  std::optional<PoseFilter> pose_filter_;  // kVo with tags or a map
  std::optional<KeyframeMap> map_;
  std::vector<std::shared_ptr<XFeat>> xfeats_;
  std::string xfeat_problem_;
  std::optional<InertialWindow> window_;  // EstimatorOptions::tight
  // The readings since the last frame, for it
  std::vector<Preintegration::Step> window_steps_;
  ImuSample last_imu_;
  bool has_imu_ = false;
  bool imu_gap_ = false;  // since the window was last handed out
  int64_t window_until_ns_ = 0;
  // The motions of the filter and the window joined, without the jumps that
  // tags and remembered views make
  Pose chain_ = Pose::Identity();
  // The last frame the window has, and chain_ there
  int64_t window_from_ns_ = 0;
  Pose window_from_ = Pose::Identity();
  std::optional<int64_t> last_tag_ns_;  // the last image with a known tag
  // AddTags: not used yet, by the image's stamp, and the newest stamp
  std::map<int64_t, std::vector<TagDetection>> given_tags_;
  std::optional<int64_t> last_given_ns_;
  bool tight_active_ = false;
  int window_starved_ = 0;  // frames in a row with too few points
  StationaryDetector still_;
  // Readings from number imu_base_ on, counted from the first ever; the filter
  // has had those before next_imu_, and still_ those before next_still_
  std::deque<ImuSample> imu_;
  uint64_t imu_base_ = 0, next_imu_ = 0, next_still_ = 0;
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

  // Background: the frames since the oldest one still being looked at
  std::deque<Step> steps_;
  // Last, so that their threads end before what they use
  Job<Step::Tags> tag_job_;
  Job<KeyframeMap::Found> map_job_;
  Job<WindowResult> window_job_;
};

}  // namespace vio
