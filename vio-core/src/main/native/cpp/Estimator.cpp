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

#include "vio/Estimator.h"

#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace vio {

namespace {

// Median feature motion (px per frame) below which the image is still
constexpr double kStillFlow_px = 0.5;
// ... and above which it surely moves, even if VO cannot tell how
constexpr double kFastFlow_px = 5.0;
// Whether a start was in motion is decided from the images this soon after it.
// Later ones could show a robot that was at rest and has just set off.
constexpr int64_t kStartCheck_ns = 150'000'000;
// After a start in motion, views are remembered once the tilt is this well
// known (rad), or after this long
constexpr double kTiltFound = 0.02;
constexpr int64_t kTiltWait_ns = 3'000'000'000;

using Clock = std::chrono::steady_clock;

double MsSince(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start)
      .count();
}

StereoConfig VoSetup(const StereoRectifier& rectifier, const VoConfig& vo) {
  StereoConfig config;
  config.camera = rectifier.camera();
  config.vo = vo;
  return config;
}

}  // namespace

Estimator::Estimator(const EurocSensor& cam0, const EurocSensor& cam1,
                     const EstimatorOptions& options,
                     std::unique_ptr<TagLocalizer> tags)
    : options_(options),
      rectifier_(cam0, cam1),
      vo_(VoSetup(rectifier_, options.vo)),
      tags_(std::move(tags)),
      X_(rectifier_.bodyFromRectifiedLeft()),
      X_inv_(X_.inverse()),
      Ad_X_(Adjoint(X_)) {
  if (vio()) eskf_.emplace(options_.imu);
  if (options_.tight) {
    if (!vio() || tags_ || options_.map_reuse) {
      throw std::invalid_argument(
          "tight needs the IMU, and does not take tags or a map yet");
    }
    const Eskf::Options& o = options_.imu;
    Preintegration::Noise noise;
    noise.gyro = o.noise_inflation * o.gyro_noise_density;
    noise.accel = o.noise_inflation * o.accel_inflation * o.accel_noise_density;
    noise.gyro_scale = o.gyro_scale_error;
    noise.gyro_misalignment = o.gyro_misalignment;
    noise.scale_correlation_s = o.gyro_scale_correlation_s;
    window_.emplace(rectifier_.camera(), X_, options_.window, noise,
                    o.gyro_bias_random_walk, o.accel_bias_random_walk);
  }
  if (options_.map_reuse) {
    map_.emplace(rectifier_.camera(), KeyframeMap::Options{});
  }
  if (!vio() && (tags_ || map_)) pose_filter_.emplace();
}

void Estimator::AddImu(const ImuSample& sample) { imu_.push_back(sample); }

bool Estimator::Start(int64_t t0_ns) {
  if (!vio()) {
    StartAt(t0_ns, Pose::Identity(), Vec3::Zero());
    return true;
  }
  Vec3 sum = Vec3::Zero(), squares = Vec3::Zero();
  int count = 0;
  for (const auto& s : imu_) {
    if (s.timestamp_ns > t0_ns) break;
    if (s.timestamp_ns >= t0_ns - kLevelling_ns) {
      sum += s.accel;
      squares += s.accel.cwiseAbs2();
      ++count;
    }
  }
  if (count == 0) return false;
  const Vec3 mean = sum / count;
  const double spread =
      std::sqrt((squares / count - mean.cwiseAbs2()).cwiseMax(0).maxCoeff());
  eskf_->InitializeFromGravity(t0_ns, mean, spread);
  // Keyframes are stored in the filter's own frame. With tags, the first tag
  // still has to place that frame on the field.
  if (map_ && !tags_) eskf_->MarkLocalized();
  start_ns_ = t0_ns;
  started_ = true;
  check_start_ = options_.imu.moving_start_tilt > 0.0;
  return true;
}

void Estimator::StartAt(int64_t t0_ns, const Pose& T_world_body,
                        const Vec3& velocity) {
  start_ = previous_ = T_world_body;
  const Mat6 known = Mat6::Identity() * 1e-6;
  if (vio()) {
    eskf_->Initialize(t0_ns, T_world_body, velocity, known);
    if (map_ && !tags_) eskf_->MarkLocalized();
  } else if (pose_filter_) {
    pose_filter_->Reset(T_world_body, known);
    if (!tags_) pose_filter_->MarkLocalized();
  }
  start_ns_ = t0_ns;
  started_ = true;
}

void Estimator::OverrideStart(const Pose& T_world_body) {
  if (vio()) {
    eskf_->Initialize(start_ns_, T_world_body, eskf_->velocity(),
                      eskf_->poseCovariance());
    eskf_->MarkLocalized();
  } else {
    start_ = previous_ = T_world_body;
    if (pose_filter_) {
      pose_filter_->Reset(T_world_body, Mat6::Identity() * 1e-6);
      pose_filter_->MarkLocalized();
    }
  }
}

void Estimator::SetFieldPose(const Pose& T_field_body, double position_sigma,
                             double yaw_sigma, EstimatorFrame* frame) {
  Pose target = Rigid(T_field_body);
  Mat6 cov = Mat6::Zero();
  cov.bottomRightCorner<3, 3>() =
      Mat3::Identity() * position_sigma * position_sigma;
  const double yaw_variance = yaw_sigma * yaw_sigma;
  if (vio()) {
    // Turn the filter's own attitude about the vertical until it faces the
    // given way: the closest rotation about z to target * current^-1
    const Mat3 R = eskf_->pose().linear();
    const Mat3 M = target.linear() * R.transpose();
    target.linear() =
        ExpSO3(Vec3(0, 0, std::atan2(M(1, 0) - M(0, 1), M(0, 0) + M(1, 1)))) *
        R;
    // Its tilt stays as uncertain as it was; the yaw is the caller's
    const Vec3 up = target.linear().transpose() * Vec3::UnitZ();
    const Mat3 tilt = Mat3::Identity() - up * up.transpose();
    cov.topLeftCorner<3, 3>() =
        tilt * eskf_->poseCovariance().topLeftCorner<3, 3>() * tilt +
        yaw_variance * up * up.transpose();
    eskf_->Place(target, cov);
  } else {
    // A robot on the floor: its tilt is known to a degree or so
    constexpr double kTilt = 0.02;
    const Vec3 up = target.linear().transpose() * Vec3::UnitZ();
    cov.topLeftCorner<3, 3>() =
        kTilt * kTilt * (Mat3::Identity() - up * up.transpose()) +
        yaw_variance * up * up.transpose();
    // From here on the pose is no longer VO's own chain
    if (!pose_filter_) pose_filter_.emplace();
    pose_filter_->Reset(target, cov);
    pose_filter_->MarkLocalized();
  }
  if (map_) map_->Clear();  // its views are in the frame just left
  previous_ = target;
  if (frame) {
    const FilterState s = state();
    frame->T_world_body = s.T_world_body;
    frame->velocity = s.velocity;
    frame->covariance =
        vio() ? eskf_->poseCovariance() : pose_filter_->covariance();
    frame->placed = placed();
  }
}

int64_t Estimator::ImageTime(int64_t stamp_ns) const {
  return eskf_ ? eskf_->ImageTime(stamp_ns) : stamp_ns;
}

bool Estimator::placed() const {
  if (!tags_) return true;
  return vio() ? eskf_->localized() : pose_filter_->localized();
}

FilterState Estimator::state() const {
  FilterState s;
  if (vio()) {
    s.T_world_body = eskf_->pose();
    s.velocity = eskf_->velocity();
    s.gyro_bias = eskf_->gyroBias();
    s.accel_bias = eskf_->accelBias();
    s.time_offset_s = eskf_->timeOffset();
    s.time_offset_sigma_s = eskf_->timeOffsetSigma();
  } else if (pose_filter_) {
    s.T_world_body = pose_filter_->pose();
  } else {
    s.T_world_body = Rigid(start_ * X_ * vo_.pose() * X_inv_);
  }
  return s;
}

EstimatorFrame Estimator::Process(int64_t stamp_ns, const cv::Mat& raw_left,
                                  const cv::Mat& raw_right) {
  EstimatorFrame out;
  const auto t_start = Clock::now();
  rectifier_.Rectify(raw_left, raw_right, left_, right_);
  out.rectify_ms = MsSince(t_start);

  // The IMU first: it predicts the camera's motion for the tracker
  std::optional<Pose> predicted;
  if (vio()) {
    const int64_t taken = eskf_->ImageTime(stamp_ns);
    while (!imu_.empty() && imu_.front().timestamp_ns <= taken) {
      if (imu_.front().timestamp_ns > start_ns_) still_.Add(imu_.front());
      eskf_->Propagate(imu_.front());
      if (window_) AddWindowImu(imu_.front());
      imu_.pop_front();
    }
    eskf_->PropagateToImage(stamp_ns);
    if (!first_) {
      predicted = Rigid(X_inv_ * previous_.inverse() * eskf_->pose() * X_);
    }
  }
  first_ = false;
  out.vo = vo_.Process(stamp_ns, left_, right_, predicted);

  UpdateFromVo(stamp_ns, &out);
  out.after_vo = state();
  if (tags_) UpdateFromTags(stamp_ns, raw_left, &out);
  // Not before a tag has placed the filter: its first absolute pose sets
  // where it is on the field, and a remembered view only knows the start
  // Nor while the tilt is being found: views would be remembered askew
  if (finding_tilt_) {
    finding_tilt_ =
        eskf_->tiltSigma() > kTiltFound && stamp_ns - start_ns_ < kTiltWait_ns;
  }
  if (map_ && placed() && !finding_tilt_) UpdateFromMap(stamp_ns, &out);

  const FilterState s = state();
  out.T_world_body = previous_ = s.T_world_body;
  if (window_) out.T_world_body = tight_pose_;
  out.velocity = s.velocity;
  if (vio()) {
    out.covariance = eskf_->poseCovariance();
    out.timestamp_ns = eskf_->timestamp_ns();
  } else {
    out.covariance =
        pose_filter_ ? pose_filter_->covariance()
                     : Mat6(Ad_X_ * out.vo.pose_covariance * Ad_X_.transpose());
    out.timestamp_ns = stamp_ns;
  }
  out.placed = placed();
  out.total_ms = MsSince(t_start);
  return out;
}

void Estimator::UpdateFromVo(int64_t stamp_ns, EstimatorFrame* out) {
  const VoFrame& r = out->vo;
  if (!vio()) {
    if (!pose_filter_ || r.first) return;
    if (r.pnp_failed) {
      // Coast on the last motion, with much less confidence
      pose_filter_->Predict(stamp_ns, last_motion_, last_cov_ * 100.0);
      return;
    }
    last_motion_ = X_ * r.motion * X_inv_;
    last_cov_ = Ad_X_ * r.motion_covariance * Ad_X_.transpose();
    pose_filter_->Predict(stamp_ns, last_motion_, last_cov_);
    return;
  }
  std::optional<Pose> solved;
  if (window_) {
    const auto t_window = Clock::now();
    solved = SolveWindow(eskf_->timestamp_ns(), r, out);
    out->window_ms = MsSince(t_window);
  }
  const bool vo_blind = r.first || r.pnp_failed;
  if (vo_blind) {
    eskf_->ClonePose();  // coast on the IMU
  } else {
    const Pose motion = X_ * r.motion * X_inv_;
    const Mat6 cov = Ad_X_ * r.motion_covariance * Ad_X_.transpose();
    out->vo_update = eskf_->UpdateRelativePose(motion, cov);
  }
  if (check_start_) CheckMovingStart(stamp_ns, r);
  if (window_ && !start_window_.empty()) {
    InertialWindow::State s;
    const Pose pose = eskf_->pose();
    s.R = pose.linear();
    s.p = pose.translation();
    s.v = eskf_->velocity();
    s.bg = eskf_->gyroBias();
    s.ba = eskf_->accelBias();
    InertialWindow::StartSigma sigma;
    const auto largest = [this](int at) {
      return std::sqrt(
          eskf_->covariance().block<3, 3>(at, at).diagonal().maxCoeff());
    };
    sigma.tilt = std::fmax(eskf_->tiltSigma(), 1e-3);
    sigma.speed = largest(3);
    sigma.gyro_bias = largest(9);
    sigma.accel_bias = largest(12);
    window_->Start(s, sigma, start_window_);
    window_starved_ = 0;
    start_window_.clear();
  }
  // At rest, while VO is blind (sitting on the floor, most of the view is too
  // close for stereo): the tracked features do not move in the image, or the
  // IMU is quiet. Only then: with a working PnP, VO's own motion already holds
  // the velocity, and slow flight past distant features (EuRoC's Machine Hall)
  // also moves them under a pixel.
  const bool image_still =
      r.median_flow_px >= 0.0 && r.median_flow_px < kStillFlow_px;
  out->stationary = vo_blind && (image_still || still_.IsStationary());
  if (out->stationary) eskf_->UpdateStationary(still_.meanGyro());
  out->vo_nis = eskf_->lastNis();
  if (window_) {
    const Pose now = eskf_->pose();
    if (r.first) {
      tight_pose_ = now;
    } else {
      tight_pose_ = Rigid(tight_pose_ *
                          (solved ? *solved : eskf_before_.inverse() * now));
    }
    eskf_before_ = now;
  }
}

void Estimator::AddWindowImu(const ImuSample& s) {
  if (!s.has_gyro || !s.has_accel) return;
  const double dt =
      static_cast<double>(s.timestamp_ns - steps_until_ns_) * 1e-9;
  if (has_imu_ && steps_until_ns_ > 0 && dt > 0.0) {
    // As the Eskf takes them: the mean of two readings between them
    steps_.push_back({0.5 * (last_imu_.gyro + s.gyro),
                      0.5 * (last_imu_.accel + s.accel), dt});
  }
  if (dt > 0.0) steps_until_ns_ = s.timestamp_ns;
  last_imu_ = s;
  has_imu_ = true;
}

std::optional<Pose> Estimator::SolveWindow(int64_t taken_ns, const VoFrame& vo,
                                           EstimatorFrame* out) {
  // Up to the image, holding the last reading
  if (has_imu_ && taken_ns > steps_until_ns_) {
    if (steps_until_ns_ > 0) {
      steps_.push_back({last_imu_.gyro, last_imu_.accel,
                        (taken_ns - steps_until_ns_) * 1e-9});
    }
    steps_until_ns_ = taken_ns;
  }
  std::vector<Preintegration::Step> steps;
  std::swap(steps, steps_);
  std::vector<InertialWindow::Sighting> sightings;
  const Features& f = vo_.features();
  const StereoMatches& m = vo_.matches();
  sightings.reserve(f.size());
  for (size_t i = 0; i < f.size(); ++i) {
    const double u = f.points[i].x;
    sightings.push_back(
        {f.ids[i], u, f.points[i].y,
         m.HasDepth(i)
             ? u - m.right_u[i] + m.disparity_error.At(vo_.config().camera, u)
             : std::numeric_limits<double>::quiet_NaN()});
  }
  constexpr double kMaxGap = 0.5;  // s, as in the Eskf
  double length = 0.0;
  for (const auto& s : steps) length = std::fmax(length, s.dt);
  if (length > kMaxGap) window_->Stop();
  if (window_->running()) {
    auto motion =
        window_->Add(steps, sightings, vo_.matcher().disparityError());
    if (motion && motion->points >= options_.window.min_points) {
      window_starved_ = 0;
      out->tight = true;
      return motion->T_prev_curr;
    }
    if (motion && ++window_starved_ < 5) return std::nullopt;
    window_->Stop();
    return std::nullopt;
  }
  // Begin once the start is settled and VO has measured the speed
  if (vo.first || vo.pnp_failed || check_start_) return std::nullopt;
  start_window_ = std::move(sightings);
  return std::nullopt;
}

void Estimator::CheckMovingStart(int64_t stamp_ns, const VoFrame& vo) {
  if (stamp_ns - start_ns_ > kStartCheck_ns) {
    check_start_ = false;
    return;
  }
  const double dt = (stamp_ns - last_start_stamp_ns_) * 1e-9;
  last_start_stamp_ns_ = stamp_ns;
  // The image must move, whatever the speed says: at rest that is only noise
  // (up to 0.07 m/s in the simulated drives, but never 0.2 px)
  if (vo.first || vo.median_flow_px < 0.0) return;
  const Eskf::Options& o = options_.imu;
  bool moving = false;
  if (vo.pnp_failed) {
    // Too fast for VO, or nothing to see
    if (vo.median_flow_px < kFastFlow_px) return;
    moving = true;
  } else {
    const Vec3 step = (X_ * vo.motion * X_inv_).translation();
    moving = vo.median_flow_px > kStillFlow_px && dt > 0.0 &&
             step.norm() / dt >= o.moving_start_speed;
  }
  check_start_ = false;
  if (!moving) return;
  if (options_.level_up) {
    eskf_->SetUp(*options_.level_up, o.moving_start_robot_tilt);
  } else {
    eskf_->WidenTilt(o.moving_start_tilt);
  }
  finding_tilt_ = true;
}

void Estimator::UpdateFromTags(int64_t stamp_ns, const cv::Mat& raw_left,
                               EstimatorFrame* out) {
  const auto t_tags = Clock::now();
  TagUpdate& u = out->tags.emplace();
  u.detections = tags_->Detect(raw_left);
  u.result = tags_->Localize(stamp_ns, u.detections);
  const TagLocalizer::Result& tr = u.result;
  // Yaw from the gyro where the tags pin it poorly. Not before the first full
  // pose, which has to place the filter on the field.
  const bool weak_yaw =
      tr.measurement
          ? tr.yaw_sigma > options_.tag_gyro_yaw_deg * std::numbers::pi / 180.0
          : tr.rejected == "ambiguous";
  const bool gyro_yaw = vio() && options_.tag_gyro_yaw_deg > 0.0 &&
                        tr.known > 0 && weak_yaw && eskf_->localized();
  std::optional<PositionMeasurement> position;
  if (gyro_yaw) {
    position =
        tags_->LocalizePosition(stamp_ns, u.detections, eskf_->pose().linear());
  }
  out->tag_ms = MsSince(t_tags);

  out->before_tags = state();
  u.outcome = tr.known ? tr.rejected : "";
  if (gyro_yaw) {
    u.kind = TagUpdate::Kind::kPosition;
    if (position) {
      u.update = eskf_->UpdateFieldPosition(*position);
      u.outcome = u.update == UpdateResult::kApplied ? "position applied"
                                                     : "position rejected";
    } else {
      u.outcome = "position refused";
    }
  } else if (tr.measurement) {
    u.kind = TagUpdate::Kind::kPose;
    u.update = vio() ? eskf_->UpdateFieldPose(*tr.measurement)
                     : pose_filter_->UpdateFieldPose(*tr.measurement);
    u.outcome = u.update == UpdateResult::kApplied    ? "applied"
                : u.update == UpdateResult::kRejected ? "rejected"
                                                      : "relocalized";
    // The filter's frame just moved
    if (u.update == UpdateResult::kRelocalized && map_) map_->Clear();
  }
  if (vio() && u.kind != TagUpdate::Kind::kNone) u.nis = eskf_->lastNis();
  out->after_tags = state();
}

void Estimator::UpdateFromMap(int64_t stamp_ns, EstimatorFrame* out) {
  const auto t_map = Clock::now();
  const Pose body = vio() ? eskf_->pose() : pose_filter_->pose();
  auto m =
      map_->Process(stamp_ns, left_, right_, vo_.matcher(), Rigid(body * X_));
  if (m) {
    m->T_world_body = Rigid(m->T_world_body * X_inv_);
    m->covariance = Ad_X_ * m->covariance * Ad_X_.transpose();
    out->map_update =
        vio() ? eskf_->UpdateFieldPose(*m) : pose_filter_->UpdateFieldPose(*m);
  }
  out->map_ms = MsSince(t_map);
}

}  // namespace vio
