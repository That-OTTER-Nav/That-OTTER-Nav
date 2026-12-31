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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <map>
#include <numbers>
#include <stdexcept>
#include <utility>

#ifdef __linux__
#include <sched.h>
#endif

namespace vio {

namespace {

// Median feature motion (px per frame) below which the image is still
constexpr double kStillFlow_px = 0.5;
// Frames remembered for a late result; one that takes longer is dropped
constexpr size_t kMaxSteps = 256;
// ... and above which it surely moves, even if VO cannot tell how
constexpr double kFastFlow_px = 5.0;
// Whether a start was in motion is decided from the images this soon after it.
// Later ones could show a robot that was at rest and has just set off.
constexpr int64_t kStartCheck_ns = 150'000'000;
// The tight solve does not go across IMU readings further apart than this
constexpr int64_t kWindowGap_ns = 60'000'000;
// After a start in motion, views are remembered once the tilt is this well
// known (rad), or after this long
constexpr double kTiltFound = 0.02;
constexpr int64_t kTiltWait_ns = 3'000'000'000;

using Clock = std::chrono::steady_clock;

double MsSince(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start)
      .count();
}

// Keeps the calling thread, and those it starts, on these cores. Cores that
// the process may not use leave it where it was.
void RunOn(const std::vector<int>& cpus) {
#ifdef __linux__
  if (cpus.empty()) return;
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int c : cpus) {
    if (c >= 0 && c < CPU_SETSIZE) CPU_SET(c, &set);
  }
  sched_setaffinity(0, sizeof(set), &set);
#else
  static_cast<void>(cpus);
#endif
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
      rectifier_(cam0, cam1, options.tracking_width),
      vo_(VoSetup(rectifier_, options.vo)),
      tags_(std::move(tags)),
      X_(rectifier_.bodyFromRectifiedLeft()),
      X_inv_(X_.inverse()),
      Ad_X_(Adjoint(X_)) {
  if (vio()) eskf_.emplace(options_.imu);
  if (options_.tight) {
    if (!vio()) throw std::invalid_argument("tight needs the IMU");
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
  // Each its own: the map may run on another thread. Every frame waits for the
  // one that finds features, so it gets the whole NPU.
  const auto open = [&](int core) -> std::shared_ptr<XFeat> {
    try {
      return xfeats_.emplace_back(
          std::make_shared<XFeat>(options_.xfeat_model, core));
    } catch (const std::exception& e) {
      xfeat_problem_ = e.what();  // VIO works without it
      return nullptr;
    }
  };
  if (options_.xfeat_recover) vo_.RecoverWith(open(XFeat::kAllCores));
  if (options_.map_reuse) {
    map_.emplace(rectifier_.camera(), options_.map,
                 options_.xfeat_places ? open(1) : nullptr);
  }
  if (!vio() && (tags_ || map_)) pose_filter_.emplace();
}

std::string Estimator::xfeatProblem() const {
  if (!xfeat_problem_.empty()) return xfeat_problem_;
  for (const auto& x : xfeats_) {
    if (std::string p = x->problem(); !p.empty()) return p;
  }
  return "";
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
  Forget();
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
  Forget();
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
  ClearMap();  // its views are in the frame just left
  Forget();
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
    PropagateImu(stamp_ns);
    if (!first_) {
      predicted = Rigid(X_inv_ * previous_.inverse() * eskf_->pose() * X_);
    }
  }
  first_ = false;
  out.vo = vo_.Process(stamp_ns, left_, right_, predicted);

  Step step = MakeStep(stamp_ns, out.vo);
  ApplyVo(step, &out);
  Chain(previous_);
  out.after_vo = state();
  double waited_ms = 0.0;
  Save(&step);
  step.T_world_body = state().T_world_body;
  if (options_.background.on && (tags_ || map_ || window_)) {
    steps_.push_back(std::move(step));
    waited_ms = Collect(stamp_ns, &out);
    UpdateFindingTilt(stamp_ns);
    HandOut(stamp_ns, raw_left);
    if (window_) HandOutWindow(stamp_ns, out.vo);
  } else {
    if (window_) {
      steps_.clear();
      steps_.push_back(std::move(step));
      HandOutWindow(stamp_ns, out.vo);
      if (window_job_.result.valid()) {
        if (TakeWindow(window_job_.result.get(), &out)) Rerun(0, &out);
      }
      step = std::move(steps_.back());
      steps_.clear();
    }
    if (tags_) {
      const auto t_tags = Clock::now();
      step.tags = FindTags(stamp_ns, raw_left);
      ApplyTags(&step, &out);
      out.tag_ms = MsSince(t_tags);
    }
    // Not before a tag has placed the filter: its first absolute pose sets
    // where it is on the field, and a remembered view only knows the start
    UpdateFindingTilt(stamp_ns);
    if (map_ && placed() && !finding_tilt_) {
      const auto t_map = Clock::now();
      step.map = map_->Process(stamp_ns, left_, right_, vo_.matcher(),
                               Rigid(state().T_world_body * X_));
      ApplyMap(&step, &out);
      out.map_ms = MsSince(t_map);
    }
  }
  // Readings that nothing goes back to
  const uint64_t needed = steps_.empty() ? next_imu_ : steps_.front().next_imu;
  for (; imu_base_ < needed; ++imu_base_) imu_.pop_front();

  const FilterState s = state();
  out.T_world_body = previous_ = s.T_world_body;
  out.velocity = s.velocity;
  if (vio()) {
    out.covariance = eskf_->poseCovariance();
    out.tilt_sigma = eskf_->tiltSigma();
    out.timestamp_ns = eskf_->timestamp_ns();
  } else {
    out.covariance =
        pose_filter_ ? pose_filter_->covariance()
                     : Mat6(Ad_X_ * out.vo.pose_covariance * Ad_X_.transpose());
    out.timestamp_ns = stamp_ns;
  }
  out.placed = placed();
  out.total_ms = MsSince(t_start) - waited_ms;
  return out;
}

void Estimator::PropagateImu(int64_t stamp_ns) {
  const int64_t taken = eskf_->ImageTime(stamp_ns);
  for (; next_imu_ - imu_base_ < imu_.size(); ++next_imu_) {
    const ImuSample& s = imu_[next_imu_ - imu_base_];
    if (s.timestamp_ns > taken) break;
    if (next_imu_ >= next_still_) {
      if (s.timestamp_ns > start_ns_) still_.Add(s);
      if (window_) AddWindowImu(s);
      next_still_ = next_imu_ + 1;
    }
    eskf_->Propagate(s);
  }
  eskf_->PropagateToImage(stamp_ns, NextImu());
}

const ImuSample* Estimator::NextImu() const {
  const size_t i = next_imu_ - imu_base_;
  return i < imu_.size() ? &imu_[i] : nullptr;
}

Estimator::Step Estimator::MakeStep(int64_t stamp_ns, const VoFrame& r) {
  Step step;
  step.stamp_ns = stamp_ns;
  if (!vio()) {
    if (!pose_filter_ || r.first) return step;
    if (r.pnp_failed) {
      // Coast on the last motion, with much less confidence
      step.motion = last_motion_;
      step.covariance = last_cov_ * 100.0;
      return step;
    }
    step.motion = last_motion_ = X_ * r.motion * X_inv_;
    step.covariance = last_cov_ =
        Ad_X_ * r.motion_covariance * Ad_X_.transpose();
    return step;
  }
  const bool vo_blind = r.first || r.pnp_failed;
  if (!vo_blind) {
    step.motion = X_ * r.motion * X_inv_;
    step.covariance = Ad_X_ * r.motion_covariance * Ad_X_.transpose();
  }
  if (check_start_ && ShowsMovingStart(stamp_ns, r)) {
    step.moving_start = finding_tilt_ = true;
    ClearMap();  // a view from before has the wrong tilt
  }
  // At rest, while VO is blind (sitting on the floor, most of the view is too
  // close for stereo): the tracked features do not move in the image, or the
  // IMU is quiet. Only then: with a working PnP, VO's own motion already holds
  // the velocity, and slow flight past distant features (EuRoC's Machine Hall)
  // also moves them under a pixel.
  const bool image_still =
      r.median_flow_px >= 0.0 && r.median_flow_px < kStillFlow_px;
  step.at_rest = image_still || still_.IsStationary();
  if (vo_blind && step.at_rest) {
    step.still_gyro = still_.meanGyro();
  }
  // Both have to say so: slow flight past distant features hardly moves them,
  // and a steady drive is as quiet as rest
  if (options_.imu.rest_gyro_sigma > 0.0 && image_still &&
      still_.IsStationary()) {
    step.rest_gyro = still_.meanGyro();
  }
  return step;
}

void Estimator::ApplyVo(const Step& step, EstimatorFrame* out) {
  if (!vio()) {
    if (step.motion) {
      pose_filter_->Predict(step.stamp_ns, *step.motion, step.covariance);
    }
    return;
  }
  UpdateResult result = UpdateResult::kApplied;
  if (step.motion) {
    result = eskf_->UpdateRelativePose(*step.motion, step.covariance);
  } else {
    eskf_->ClonePose();  // coast on the IMU
  }
  if (step.moving_start) {
    const Eskf::Options& o = options_.imu;
    // On a slope "level" is wrong. A tag sees that, so one that came first
    // keeps its say, and the next ones correct the rest.
    if (options_.level_up && !eskf_->hasFieldPose()) {
      eskf_->SetUp(*options_.level_up, o.moving_start_robot_tilt);
    } else {
      eskf_->WidenTilt(o.moving_start_tilt);
    }
  }
  if (step.still_gyro) eskf_->UpdateStationary(*step.still_gyro);
  if (step.rest_gyro) eskf_->UpdateGyroBias(*step.rest_gyro);
  if (!out) return;
  out->vo_update = result;
  out->stationary = step.still_gyro.has_value();
  out->at_rest = step.at_rest;
  out->vo_nis = eskf_->lastNis();
}

void Estimator::AddWindowImu(const ImuSample& s) {
  if (!s.has_gyro || !s.has_accel) return;
  imu_gap_ |=
      has_imu_ && s.timestamp_ns - last_imu_.timestamp_ns > kWindowGap_ns;
  const double dt =
      static_cast<double>(s.timestamp_ns - window_until_ns_) * 1e-9;
  if (has_imu_ && window_until_ns_ > 0 && dt > 0.0) {
    // As the Eskf takes them: on the line between two readings
    const ImuSample from = Eskf::Between(last_imu_, s, window_until_ns_);
    window_steps_.push_back(
        {0.5 * (from.gyro + s.gyro), 0.5 * (from.accel + s.accel), dt});
  }
  if (dt > 0.0) window_until_ns_ = s.timestamp_ns;
  last_imu_ = s;
  has_imu_ = true;
}

bool Estimator::SeesTags(int64_t stamp_ns) const {
  return last_tag_ns_ &&
         stamp_ns - *last_tag_ns_ <
             static_cast<int64_t>(options_.window.after_tags_s * 1e9);
}

void Estimator::HandOutWindow(int64_t stamp_ns, const VoFrame& vo) {
  if (window_job_.result.valid()) return;
  if (SeesTags(stamp_ns)) {
    window_->Stop();
    window_steps_.clear();
    tight_active_ = false;
    return;
  }
  const bool running = tight_active_ = window_->running();
  if (running && stamp_ns - window_from_ns_ <
                     static_cast<int64_t>(options_.window.period_s * 1e9)) {
    return;
  }
  // Begin once the start is settled and VO has measured the speed
  if (!running && (vo.first || vo.pnp_failed || check_start_)) return;
  // The IMU up to the image: towards the next reading if it is here, else
  // holding the last one
  const int64_t taken_ns = eskf_->timestamp_ns();
  imu_gap_ |= has_imu_ && taken_ns - last_imu_.timestamp_ns > kWindowGap_ns;
  if (std::exchange(imu_gap_, false) && running) {
    // The window takes every reading for a good one: leave it to the filter
    window_->Stop();
    window_steps_.clear();
    window_until_ns_ = taken_ns;
    tight_active_ = false;
    return;
  }
  if (has_imu_ && taken_ns > window_until_ns_) {
    if (window_until_ns_ > 0) {
      const ImuSample* next = NextImu();
      const ImuSample& end =
          next && next->has_gyro && next->has_accel ? *next : last_imu_;
      const ImuSample from = Eskf::Between(last_imu_, end, window_until_ns_);
      const ImuSample to = Eskf::Between(last_imu_, end, taken_ns);
      window_steps_.push_back({0.5 * (from.gyro + to.gyro),
                               0.5 * (from.accel + to.accel),
                               (taken_ns - window_until_ns_) * 1e-9});
    }
    window_until_ns_ = taken_ns;
  }
  std::vector<Preintegration::Step> steps;
  std::swap(steps, window_steps_);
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
  if (!running) {
    StartWindow(stamp_ns, sightings);
    return;
  }
  constexpr double kMaxGap = 0.5;  // s, as in the Eskf
  for (const auto& s : steps) {
    if (s.dt > kMaxGap) {
      window_->Stop();
      return;
    }
  }
  auto solve = [this, steps = std::move(steps),
                sightings = std::move(sightings),
                disparity = vo_.matcher().disparityError()] {
    // Else this is VIO's own thread
    if (options_.background.on) RunOn(options_.background.cpus);
    const auto start = Clock::now();
    WindowResult r;
    r.motion = window_->Add(steps, sightings, disparity);
    r.ms = MsSince(start);
    return r;
  };
  window_job_ = {std::async(options_.background.on ? std::launch::async
                                                   : std::launch::deferred,
                            std::move(solve)),
                 stamp_ns, false};
}

void Estimator::StartWindow(
    int64_t stamp_ns, const std::vector<InertialWindow::Sighting>& sightings) {
  InertialWindow::State s;
  const Pose pose = eskf_->pose();
  s.R = pose.linear();
  s.p = pose.translation();
  s.v = eskf_->velocity();
  s.bg = eskf_->gyroBias();
  s.ba = eskf_->accelBias();
  const auto largest = [this](int at) {
    return std::sqrt(
        eskf_->covariance().block<3, 3>(at, at).diagonal().maxCoeff());
  };
  InertialWindow::StartSigma sigma;
  sigma.tilt = std::fmax(eskf_->tiltSigma(), 1e-3);
  sigma.speed = largest(3);
  sigma.gyro_bias = largest(9);
  sigma.accel_bias = largest(12);
  window_->Start(s, sigma, sightings);
  window_starved_ = 0;
  window_from_ns_ = stamp_ns;
  window_from_ = chain_;
}

Estimator::Step* Estimator::TakeWindow(WindowResult result,
                                       EstimatorFrame* out) {
  out->window_ms = result.ms;
  Step* step = window_job_.stale ? nullptr : FindStep(window_job_.stamp_ns);
  if (!step || !result.motion || SeesTags(step->stamp_ns)) {
    window_->Stop();
    return nullptr;
  }
  const double dt = (step->stamp_ns - window_from_ns_) * 1e-9;
  window_from_ns_ = step->stamp_ns;
  if (result.motion->points < options_.window.min_points) {
    // The filter's own motion stands in
    window_from_ = step->chain;
    if (++window_starved_ >= 5) window_->Stop();
    return nullptr;
  }
  window_starved_ = 0;
  const Pose chain = Rigid(window_from_ * result.motion->T_prev_curr);
  // Next to the filter, which does not run away as an optimization can: the
  // gyro knows a turn this short far better than that
  const Pose off = step->chain.inverse() * chain;
  constexpr double kDeg = std::numbers::pi / 180.0;
  if (LogSO3(off.linear()).norm() >
          options_.window.max_turn_error_dps * kDeg * dt ||
      off.translation().norm() > options_.window.max_speed_error * dt) {
    window_->Stop();
    out->tight_refused = true;
    return nullptr;
  }
  window_from_ = chain;
  step->tight = chain;
  out->tight = true;
  return step;
}

void Estimator::ApplyTight(const Step& step) {
  if (!step.tight) return;
  eskf_->Follow(Rigid(eskf_->pose() * chain_.inverse() * *step.tight));
  chain_ = *step.tight;
}

bool Estimator::ShowsMovingStart(int64_t stamp_ns, const VoFrame& vo) {
  if (stamp_ns - start_ns_ > kStartCheck_ns) {
    check_start_ = false;
    return false;
  }
  const double dt = (stamp_ns - last_start_stamp_ns_) * 1e-9;
  last_start_stamp_ns_ = stamp_ns;
  // The image must move, whatever the speed says: at rest that is only noise
  // (up to 0.07 m/s in the simulated drives, but never 0.2 px)
  if (vo.first || vo.median_flow_px < 0.0) return false;
  if (vo.pnp_failed) {
    // Too fast for VO, or nothing to see
    if (vo.median_flow_px < kFastFlow_px) return false;
    check_start_ = false;
    return true;
  }
  check_start_ = false;
  const Vec3 step = (X_ * vo.motion * X_inv_).translation();
  return vo.median_flow_px > kStillFlow_px && dt > 0.0 &&
         step.norm() / dt >= options_.imu.moving_start_speed;
}

// Until the tilt is known, views would be remembered askew
void Estimator::UpdateFindingTilt(int64_t stamp_ns) {
  if (!finding_tilt_) return;
  finding_tilt_ =
      eskf_->tiltSigma() > kTiltFound && stamp_ns - start_ns_ < kTiltWait_ns;
}

Estimator::Step::Tags Estimator::FindTags(int64_t stamp_ns,
                                          const cv::Mat& raw_left) const {
  const auto start = Clock::now();
  Step::Tags t;
  t.detections = tags_->Detect(raw_left);
  t.result = tags_->Localize(stamp_ns, t.detections);
  t.detect_ms = MsSince(start);
  return t;
}

PoseMeasurement Estimator::RefineTags(const Step& step) const {
  const TagLocalizer::Result& tr = step.tags->result;
  PoseMeasurement m = *tr.measurement;
  // Not placed yet: the first round starts from the tags' own pose
  bool near = false;
  if (eskf_->localized() && options_.tag_rounds > 0) {
    const auto n = tags_->LocalizeNear(step.stamp_ns, step.tags->detections,
                                       eskf_->pose(), tr.sigma_px);
    if (!n) return m;
    m = *n;
    near = true;
  }
  for (int i = near ? 1 : 0; i < options_.tag_rounds; ++i) {
    // Where the filter would be with this one, and what the corners say there
    Eskf trial = *eskf_;
    const UpdateResult result = trial.UpdateFieldPose(m);
    // The filter and the tags disagree: whether to believe them is judged by
    // their own pose
    if (result == UpdateResult::kRejected) return *tr.measurement;
    const auto n = tags_->LocalizeNear(step.stamp_ns, step.tags->detections,
                                       trial.pose(), tr.sigma_px);
    if (!n) return *tr.measurement;
    m = *n;
  }
  return m;
}

void Estimator::ApplyTags(Step* step, EstimatorFrame* out) {
  Step::Tags& t = *step->tags;
  TagUpdate u;
  u.stamp_ns = step->stamp_ns;
  u.detect_ms = t.detect_ms;
  const TagLocalizer::Result& tr = t.result;
  if (tr.known > 0 && (!last_tag_ns_ || *last_tag_ns_ < step->stamp_ns)) {
    last_tag_ns_ = step->stamp_ns;
  }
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
    position = tags_->LocalizePosition(step->stamp_ns, t.detections,
                                       eskf_->pose().linear());
  }

  const FilterState before = state();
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
    u.update = vio() ? eskf_->UpdateFieldPose(RefineTags(*step))
                     : pose_filter_->UpdateFieldPose(*tr.measurement);
    u.outcome = u.update == UpdateResult::kApplied    ? "applied"
                : u.update == UpdateResult::kRejected ? "rejected"
                                                      : "relocalized";
    // The filter's frame just moved, unless this is a repeat of that
    if (u.update == UpdateResult::kRelocalized && !t.relocalized) {
      t.relocalized = true;
      ClearMap();
    }
  }
  if (t.reported) return;
  t.reported = true;
  if (vio() && u.kind != TagUpdate::Kind::kNone) u.nis = eskf_->lastNis();
  u.detections = t.detections;
  u.result = tr;
  out->before_tags = before;
  out->after_tags = state();
  out->tags = std::move(u);
}

void Estimator::ApplyMap(Step* step, EstimatorFrame* out) {
  if (!step->map) return;
  PoseMeasurement m = *step->map;
  m.T_world_body = Rigid(m.T_world_body * X_inv_);
  m.covariance = Ad_X_ * m.covariance * Ad_X_.transpose();
  const UpdateResult result =
      vio() ? eskf_->UpdateFieldPose(m) : pose_filter_->UpdateFieldPose(m);
  if (step->map_reported) return;
  step->map_reported = true;
  out->map_update = result;
}

void Estimator::Chain(const Pose& before) {
  chain_ = Rigid(chain_ * before.inverse() * state().T_world_body);
}

void Estimator::Save(Step* step) const {
  step->eskf = eskf_;
  step->pose_filter = pose_filter_;
  step->next_imu = next_imu_;
  step->chain = chain_;
}

double Estimator::Collect(int64_t stamp_ns, EstimatorFrame* out) {
  double waited_ms = 0.0;
  const auto ready = [&](auto& job, double pretend_ms) {
    if (!job.result.valid()) return false;
    if (pretend_ms <= 0.0) {
      return job.result.wait_for(std::chrono::seconds(0)) ==
             std::future_status::ready;
    }
    if (stamp_ns < job.stamp_ns + static_cast<int64_t>(pretend_ms * 1e6)) {
      return false;
    }
    const auto start = Clock::now();
    job.result.wait();
    waited_ms += MsSince(start);
    return true;
  };
  const Step* first = nullptr;
  while (!given_tags_.empty() && given_tags_.begin()->first <= stamp_ns) {
    auto given = given_tags_.extract(given_tags_.begin());
    Step* step = FindStep(given.key());
    if (!step || step->tags) continue;
    Step::Tags t;
    t.detections = std::move(given.mapped());
    t.result = tags_->Localize(given.key(), t.detections);
    step->tags = std::move(t);
    if (!first) first = step;
  }
  if (ready(tag_job_, options_.background.tags_ms)) {
    Step::Tags tags = tag_job_.result.get();
    Step* step = tag_job_.stale ? nullptr : FindStep(tag_job_.stamp_ns);
    if (step && !step->tags) {
      step->tags = std::move(tags);
      if (!first || step->stamp_ns < first->stamp_ns) first = step;
    }
  }
  if (ready(window_job_, options_.background.window_ms)) {
    Step* step = TakeWindow(window_job_.result.get(), out);
    if (step && (!first || step->stamp_ns < first->stamp_ns)) first = step;
  }
  std::optional<KeyframeMap::Keyframe> view;
  if (ready(map_job_, options_.background.map_ms)) {
    KeyframeMap::Found found = map_job_.result.get();
    Step* step = map_job_.stale ? nullptr : FindStep(map_job_.stamp_ns);
    if (step) {
      view = std::move(found.view);
      if (found.measurement) {
        step->map = std::move(found.measurement);
        if (!first || step->stamp_ns < first->stamp_ns) first = step;
      }
    }
  }
  if (first) {
    const auto start = Clock::now();
    size_t i = 0;
    while (&steps_[i] != first) ++i;
    Rerun(i, out);
    out->rerun_ms = MsSince(start);
  }
  // At the pose the frame has now. Not if the filter's frame moved just now.
  if (view && !map_job_.stale) {
    map_->Add(std::move(*view),
              Rigid(FindStep(map_job_.stamp_ns)->T_world_body * X_));
  }
  // Frames that nothing is being looked for in, except this one
  const auto oldest = [&](const auto& job) {
    return job.result.valid() && !job.stale ? job.stamp_ns : stamp_ns;
  };
  const int64_t keep =
      std::min({oldest(tag_job_), oldest(map_job_), oldest(window_job_),
                GetsTags(stamp_ns) ? stamp_ns - kTagsLate_ns : stamp_ns});
  while (steps_.size() > 1 &&
         (steps_.front().stamp_ns < keep || steps_.size() > kMaxSteps)) {
    steps_.pop_front();
  }
  return waited_ms;
}

void Estimator::HandOut(int64_t stamp_ns, const cv::Mat& raw_left) {
  if (tags_ && !tag_job_.result.valid() && !GetsTags(stamp_ns)) {
    // A copy: the caller's image may be gone before the thread is done
    tag_job_ = {std::async(std::launch::async,
                           [this, stamp_ns, image = raw_left.clone()] {
                             RunOn(options_.background.cpus);
                             return FindTags(stamp_ns, image);
                           }),
                stamp_ns, false};
  }
  if (!map_ || !placed() || finding_tilt_ || map_job_.result.valid()) return;
  auto job = map_->Plan(stamp_ns, Rigid(state().T_world_body * X_));
  if (!job) return;
  // The rectifier writes the next frame into new images, except where it
  // passes the caller's through
  const bool own = left_.data != raw_left.data;
  map_job_ = {
      std::async(std::launch::async,
                 [this, job = std::move(*job), matcher = vo_.matcher(),
                  left = own ? std::move(left_) : left_.clone(),
                  right = own ? std::move(right_) : right_.clone()]() mutable {
                   RunOn(options_.background.cpus);
                   return map_->Run(job, left, right, matcher);
                 }),
      stamp_ns, false};
}

void Estimator::Rerun(size_t first, EstimatorFrame* out) {
  eskf_ = steps_[first].eskf;
  pose_filter_ = steps_[first].pose_filter;
  next_imu_ = steps_[first].next_imu;
  chain_ = steps_[first].chain;
  for (size_t i = first; i < steps_.size(); ++i) {
    Step& step = steps_[i];
    if (i > first) {
      if (vio()) PropagateImu(step.stamp_ns);
      ApplyVo(step, nullptr);
      Chain(steps_[i - 1].T_world_body);
    }
    // Saved with it: from then on it is part of what the filter was
    ApplyTight(step);
    Save(&step);
    if (step.tags) ApplyTags(&step, out);
    if (step.map) ApplyMap(&step, out);
    step.T_world_body = state().T_world_body;
  }
}

Estimator::Step* Estimator::FindStep(int64_t stamp_ns) {
  for (Step& s : steps_) {
    if (s.stamp_ns == stamp_ns) return &s;
  }
  return nullptr;
}

void Estimator::AddTags(int64_t stamp_ns,
                        std::vector<TagDetection> detections) {
  if (!tags_ || !options_.background.on) return;
  if (!last_given_ns_ || *last_given_ns_ < stamp_ns) last_given_ns_ = stamp_ns;
  given_tags_[stamp_ns] = std::move(detections);
  // Of images that never came
  while (given_tags_.size() > kMaxSteps) given_tags_.erase(given_tags_.begin());
}

bool Estimator::GetsTags(int64_t stamp_ns) const {
  return last_given_ns_ && stamp_ns - *last_given_ns_ < kTagsLate_ns;
}

void Estimator::ClearMap() {
  if (!map_) return;
  map_->Clear();
  map_job_.stale = true;
  for (Step& s : steps_) s.map.reset();
}

void Estimator::Forget() {
  steps_.clear();
  tag_job_.stale = map_job_.stale = window_job_.stale = true;
}

}  // namespace vio
