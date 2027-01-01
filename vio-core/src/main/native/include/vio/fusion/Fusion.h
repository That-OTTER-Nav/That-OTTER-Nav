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
#include <optional>

#include <Eigen/Core>

#include "vio/imu/Imu.h"
#include "vio/math/Se3.h"

// The fusion filters (Phase 3 steps 5 and 6).
//
//   PoseFilter  mode a (VO only) and the heading-only path of mode b: VO
//               motion drives the pose; fused yaw from an IMU that reports
//               nothing else corrects the heading.
//   Eskf        mode b with a raw IMU: a loosely coupled error-state Kalman
//               filter. IMU readings propagate the state; each VO motion is a
//               relative-pose update against a clone of the previous frame's
//               pose (stochastic cloning).
//
// Both take AprilTag field poses (multi-tag PnP) as absolute updates. Until
// the first one arrives the world frame is the body frame at start-up
// (gravity-aligned for the Eskf); the first accepted field pose moves the
// filter into the WPILib field frame.
namespace vio {

// A pose measurement with its covariance (right perturbation, [rot; trans])
struct PoseMeasurement {
  int64_t timestamp_ns = 0;
  Pose T_world_body = Pose::Identity();
  Mat6 covariance = Mat6::Identity();
};

// A field position measured with the body's rotation given (tags that pin the
// yaw poorly: the filter supplies the rotation, so the gyro does). The
// position depends on that rotation, which the update has to know.
struct PositionMeasurement {
  int64_t timestamp_ns = 0;
  Vec3 p_world_body = Vec3::Zero();
  // From the corner noise alone, in the world frame
  Mat3 covariance = Mat3::Identity();
  // d position / d rotation, for a right perturbation R Exp(dtheta)
  Mat3 d_rotation = Mat3::Zero();
};

// Outcome of a measurement update
enum class UpdateResult { kApplied, kRejected, kRelocalized };

// Chi-square gates for 1, 3 and 6 degrees of freedom at about p = 1e-4
constexpr double kChi2Gate1 = 15.1;
constexpr double kChi2Gate3 = 21.1;
constexpr double kChi2Gate6 = 27.9;

class PoseFilter {
 public:
  struct Options {
    // Re-anchor on a field pose whose innovation fails the gate this many
    // times in a row (the VO drifted far, or the first tag was wrong)
    int relocalize_after_rejections = 5;
    // Fused-yaw device: the drift of its heading (rad/s), from its preset
    double yaw_drift = 0.0;
    double yaw_noise = 0.001;  // rad
  };

  PoseFilter() : PoseFilter(Options{}) {}
  explicit PoseFilter(const Options& options);

  void Reset(const Pose& T_world_body = Pose::Identity(),
             const Mat6& covariance = Mat6::Identity() * 1e-6);

  // Body motion since the previous frame, with covariance
  void Predict(int64_t timestamp_ns, const Pose& motion, const Mat6& cov);

  // Fused yaw from a heading-only IMU, in its own (arbitrary) zero
  UpdateResult UpdateYaw(int64_t timestamp_ns, double yaw);

  // A field pose from AprilTags
  UpdateResult UpdateFieldPose(const PoseMeasurement& m);

  const Pose& pose() const { return pose_; }
  Mat6 covariance() const { return P_.topLeftCorner<6, 6>(); }
  bool localized() const { return localized_; }
  // The current pose is already in the frame field poses are given in, so the
  // next one corrects it instead of replacing it
  void MarkLocalized() { localized_ = true; }
  int64_t timestamp_ns() const { return timestamp_ns_; }

 private:
  Options options_;
  Pose pose_ = Pose::Identity();
  // [rot(3) trans(3) yaw_offset(1)]
  Eigen::Matrix<double, 7, 7> P_ = Eigen::Matrix<double, 7, 7>::Identity();
  double yaw_offset_ = 0.0;
  bool has_yaw_ = false;
  bool localized_ = false;
  int rejections_ = 0;
  int64_t timestamp_ns_ = 0;
};

class Eskf {
 public:
  static constexpr int kN = 22;  // 15 + cloned pose (6) + time offset
  using Cov = Eigen::Matrix<double, kN, kN>;

  struct Options {
    double gyro_noise_density = 1e-4;   // rad/s/sqrt(Hz)
    double accel_noise_density = 1e-3;  // m/s^2/sqrt(Hz)
    double gyro_bias_random_walk = 1e-5;
    double accel_bias_random_walk = 1e-3;
    double gyro_initial_bias = 1e-3;   // rad/s
    double accel_initial_bias = 0.05;  // m/s^2
    // Gyro scale (fraction) and axis-misalignment (rad) errors, 1 sigma.
    // They are not states: they act as attitude noise in proportion to the
    // turn rate (scale along each gyro axis, misalignment across the turn
    // axis), correlated over gyro_scale_correlation_s
    double gyro_scale_error = 0.0;
    double gyro_misalignment = 0.0;
    double gyro_scale_correlation_s = 1.0;
    // Robot-tuned inflation of the IMU noise: vibration adds a lot to the
    // datasheet figures (Pigeon 2.0 User's Guide, 2.5)
    double noise_inflation = 1.0;
    // The accelerometer's own share, on top of noise_inflation: vibration
    // reaches it far more than the gyro
    double accel_inflation = 1.0;
    // Between readings further apart than stale_after (s), and past the last
    // one, the robot may have done anything: how fast its turn rate (rad/s^2)
    // and acceleration (m/s^3) may have moved away from what was read, 1 sigma.
    // Without this the filter trusts a reading it holds as much as a new one,
    // and rejects the cameras' motion when that disagrees. 0: off.
    double stale_after = 0.01;
    double stale_gyro = 10.0;
    double stale_accel = 100.0;
    // Field poses: rejected this many times in a row, the filter re-anchors
    // on the next one. VO motions: rejected this many times in a row, the
    // filter recovers (UpdateRelativePose).
    int relocalize_after_rejections = 5;
    // VO motions, rejected over and over: is the filter's speed wrong, or do
    // the cameras follow something that moves, such as another robot? A wrong
    // speed leaves VO's rotation equal to the gyro's (to within this per
    // motion, rad), and stays wrong by the same amount: to within
    // recovery_speed (m/s) plus what the IMU may add, recovery_accel (m/s^2).
    // Only such motions count. If they differ from the filter's speed by more
    // than the IMU can have added since VO last agreed, they must also go on
    // for recovery_after (s): a robot passing by is out of view by then. After
    // recovery_at_last (s) of rejections of any kind it recovers whatever they
    // look like. These are times, not frames, as what misleads the cameras
    // stays in view as long at any frame rate. Off: any
    // relocalize_after_rejections in a row.
    bool recovery_check = true;
    double recovery_rotation = 0.01;
    double recovery_speed = 0.5;
    double recovery_accel = 1.0;
    // Half a frame under 1 and 2.5 s at 20 frames a second, so that jitter in
    // the stamps does not add a frame
    double recovery_after = 0.975;
    double recovery_at_last = 2.475;
    // Stationary updates (UpdateStationary): velocity and turn rate held at
    // zero with these 1-sigma values
    double stationary_velocity_sigma = 0.01;  // m/s
    double stationary_rate_sigma = 2e-3;      // rad/s
    // Whenever the body stands still, blind or not: how well the mean gyro
    // reading then gives the gyro's bias, 1 sigma (rad/s). 0: off, and VO's
    // motion alone shows the bias.
    double rest_gyro_sigma = 0.0;
    // Tag poses: errors the corner noise does not cover (tag map, camera
    // mounting, lens calibration), 1 sigma, added to every field pose
    double field_sigma_m = 0.0;
    double field_sigma_rad = 0.0;
    // Those errors repeat from frame to frame, so a stream of frames says less
    // than as many independent ones: a field pose that comes less than this
    // after the last one counts for that fraction of a measurement
    double field_correlation_s = 0.0;
    // Field poses past the gate are normally dropped. With this, they still
    // count, with their covariance raised until they just pass, up to this
    // many times the gate; beyond it they are dropped. 1: off.
    double field_soft_gate = 1.0;
    // Re-anchor only when the rejected field poses agree with each other (they
    // move the way the filter moves), and correct the tilt too when they
    // disagree with it. Off: any rejections in a row, roll and pitch kept.
    bool consistent_relocalize = true;
    // Camera time offset, estimated online: image time stamps read this much
    // too early against the IMU clock. 1-sigma of the initial guess (s);
    // 0: not estimated, the stamps are taken as they are.
    double time_offset_sigma = 0.02;
    double time_offset_initial = 0.0;
    // How fast the offset may wander (s/sqrt(s)). It is a property of the
    // camera and its driver, so nearly constant: one that follows late frames
    // would fit their lag instead of the clock's.
    double time_offset_walk = 1e-5;
    // A start in motion (WidenTilt): how far the levelling may be off then,
    // 1 sigma (rad). An accelerating body's readings are not gravity alone:
    // 1 m/s^2 tilts them by 0.1 rad. 0: off.
    double moving_start_tilt = 0.2;
    // It counts as one when the first images show at least this speed (m/s)
    double moving_start_speed = 0.1;
    // The same for a robot, which drives about level whatever the
    // accelerometer reads (EstimatorOptions::level_up). On a bump of the 2026
    // field it is 0.25 rad off level: much tighter than this, and a start there
    // goes worse than without knowing what is level.
    double moving_start_robot_tilt = 0.1;

    static Options FromPreset(const ImuPreset& preset);
  };

  explicit Eskf(const Options& options);

  // Start levelled from the mean accelerometer reading: roll and pitch from
  // gravity, yaw 0, at the origin, speed unknown. The world frame is then the
  // gravity-aligned start-up frame.
  // `accel_std` is the spread of the readings behind the mean (m/s^2): on an
  // accelerating or shaking body the mean is not gravity alone, so the tilt is
  // trusted less. 0: steady.
  void InitializeFromGravity(int64_t timestamp_ns, const Vec3& mean_accel,
                             double accel_std = 0.0);
  // Start at a known pose and velocity
  void Initialize(int64_t timestamp_ns, const Pose& T_world_body,
                  const Vec3& velocity, const Mat6& pose_covariance);
  // Move to a known pose and velocity, keeping the IMU biases and their
  // uncertainty: a pose reset (the start of autonomous) after the biases
  // were learned while the robot sat disabled
  void ResetPose(int64_t timestamp_ns, const Pose& T_world_body,
                 const Vec3& velocity, const Mat6& pose_covariance);
  // Move to a known pose between updates: the velocity turns along with the
  // attitude and keeps its uncertainty, and field poses correct the new pose
  // instead of replacing it
  void Place(const Pose& T_world_body, const Mat6& pose_covariance);
  // The tilt is not known as well as it was taken to be: its uncertainty
  // becomes at least sigma (rad). Right after an image's update.
  void WidenTilt(double sigma);
  // The body's `up` direction points up, to within sigma (rad): turns the
  // attitude there by the shortest way, and the velocity with it
  void SetUp(const Vec3& up, double sigma);
  // Take over the pose that a better estimate of the last motions leads to.
  // Everything else stays, the uncertainty too. Right after an image's update.
  void Follow(const Pose& T_world_body);
  // Uncertainty of the tilt (rad): the larger of its two directions
  double tiltSigma() const;
  bool initialized() const { return initialized_; }

  // Propagate to one IMU reading (gyro and accel), on the straight line from
  // the one before to it
  void Propagate(const ImuSample& sample);
  // Propagate to a time between IMU samples (a camera frame): on the line to
  // the `next` reading if that is here, else holding the last one. What was
  // held is made up for when the next reading comes.
  void PropagateTo(int64_t timestamp_ns, const ImuSample* next = nullptr);
  // The reading at a time between two others, on the line between them
  static ImuSample Between(const ImuSample& a, const ImuSample& b,
                           int64_t timestamp_ns);
  // The IMU time at which an image with this stamp was taken, by the current
  // estimate of the time offset
  int64_t ImageTime(int64_t stamp_ns) const;
  // Propagate to when the image was taken; the updates that follow are about
  // that image
  void PropagateToImage(int64_t stamp_ns, const ImuSample* next = nullptr);
  double timeOffset() const { return td_; }
  double timeOffsetSigma() const;

  // Relative-pose update: body motion from the cloned pose (previous frame)
  // to now, with covariance (right perturbation). Then re-clones.
  //
  // After relocalize_after_rejections rejections in a row the filter has
  // lost track of its velocity, attitude or biases (it was coasting on the
  // IMU with nothing to correct them), and every later motion would be
  // rejected too. It recovers instead: velocity and position from this
  // motion's translation, without the gate, unless the motions look like
  // those of another robot (recovery_check). Biases and attitude are kept:
  // they do not drift while the filter coasts, only the velocity does.
  // Returns kRelocalized then.
  UpdateResult UpdateRelativePose(const Pose& motion, const Mat6& cov);

  // The body is at rest: velocity zero, and the gyro reads only its bias.
  // `mean_gyro` is the mean gyro reading over the still window
  // (StationaryDetector). Corrects velocity and gyro bias, and through the
  // velocity, accelerometer bias and tilt.
  UpdateResult UpdateStationary(const Vec3& mean_gyro);
  // The gyro's bias alone, at rest (Options::rest_gyro_sigma). However long
  // the rest, the bias gets no surer than that sigma.
  void UpdateGyroBias(const Vec3& mean_gyro);
  // Clone the current pose without an update (first frame)
  void ClonePose();

  UpdateResult UpdateFieldPose(const PoseMeasurement& m);
  // A field position solved with this filter's rotation at this moment.
  // Rejected until a field pose has placed the filter on the field, and never
  // re-anchors: it says nothing independent about the rotation.
  UpdateResult UpdateFieldPosition(const PositionMeasurement& m);

  Pose pose() const;
  const Vec3& velocity() const { return v_; }
  const Vec3& gyroBias() const { return bg_; }
  const Vec3& accelBias() const { return ba_; }
  // Pose covariance, [rot; trans] as a right perturbation
  Mat6 poseCovariance() const;
  const Cov& covariance() const { return P_; }
  // A pose on the field has gone into the attitude, not just a place given by
  // the robot: a tag, which sees the slope that the robot stands on
  bool hasFieldPose() const { return has_field_; }
  bool localized() const { return localized_; }
  // The current pose is already in the frame field poses are given in, so the
  // next one corrects it instead of replacing it
  void MarkLocalized() { localized_ = true; }
  int64_t timestamp_ns() const { return timestamp_ns_; }
  // Normalized innovation squared of the last update (gated or not)
  double lastNis() const { return last_nis_; }

 private:
  void Inject(const Eigen::Matrix<double, kN, 1>& dx);
  // Integrate one gyro and accel value from now until `until_ns`; the
  // readings are `age` older than stale_after (s)
  void Step(int64_t until_ns, const Vec3& gyro, const Vec3& accel, double age);
  // last_sample_ has just come: add what holding the one before it, since
  // held_from_ns, left out
  void MakeUp(const ImuSample& last, int64_t held_from_ns);
  // The noise of a step of dt whose readings are `age` old (s)
  void AddStaleNoise(double age, double dt, Cov* Q) const;
  void Relocalize(const PoseMeasurement& m);
  // Moving enough for an image to say anything about the time offset
  bool OffsetShows() const;
  // How much one more field measurement now is worth (field_correlation_s)
  double FieldWeight() const;
  bool AgreesWithRejected(const PoseMeasurement& m) const;
  // Pose at the image's time, which moves with the time offset estimate
  void ImagePose(Vec3* p, Mat3* R) const;
  template <int M>
  UpdateResult Update(const Eigen::Matrix<double, M, 1>& r,
                      const Eigen::Matrix<double, M, kN>& H,
                      const Eigen::Matrix<double, M, M>& R, double gate,
                      double soft_gate = 1.0);

  Options options_;
  bool initialized_ = false;
  bool localized_ = false;
  int rejections_ = 0;
  double last_nis_ = 0.0;
  // Whether to believe the motion just rejected over the filter's own speed.
  // `speed_error`: VO's minus the filter's, in the world (m/s);
  // `rotation_error`: between VO's rotation and the gyro's (rad)
  bool ShouldRecover(const Vec3& speed_error, double rotation_error);
  int relative_rejections_ = 0;
  int64_t rejected_since_ns_ = 0;
  // Those of them that agree with each other, and the first of these
  int consistent_rejections_ = 0;
  Vec3 first_speed_error_ = Vec3::Zero();
  int64_t first_rejected_ns_ = 0;
  int64_t consistent_since_ns_ = 0;
  int64_t speed_known_ns_ = 0;  // when VO last agreed with the filter
  int64_t clone_timestamp_ns_ = 0;
  int64_t timestamp_ns_ = 0;
  ImuSample last_sample_;
  // Since when last_sample_ has been held, if it is
  std::optional<int64_t> held_from_ns_;
  Vec3 rate_ = Vec3::Zero();  // gyro, averaged over kRateFilter
  bool has_sample_ = false;
  // Nominal state: world position, velocity, attitude (R_world_body),
  // biases, and the cloned pose
  Vec3 p_ = Vec3::Zero(), v_ = Vec3::Zero();
  Mat3 R_ = Mat3::Identity();
  Vec3 bg_ = Vec3::Zero(), ba_ = Vec3::Zero();
  double td_ = 0.0;  // camera time offset (s): image time = stamp + td
  int64_t image_stamp_ns_ = 0;
  bool has_image_ = false;
  int64_t last_field_ns_ = 0;
  bool has_field_ = false;
  PoseMeasurement last_rejected_;
  Pose pose_at_rejected_ = Pose::Identity();
  Vec3 p_clone_ = Vec3::Zero();
  Mat3 R_clone_ = Mat3::Identity();
  // Error state: [dp dv dtheta dbg dba | dp_clone dtheta_clone | dtd];
  // attitude errors are local (R = R_hat Exp(dtheta)), position errors in the
  // world
  Cov P_ = Cov::Identity();
};

// Decides from the IMU alone whether the body is at rest: over the last
// window_s, the gyro and accelerometer barely vary. Steady motion in a
// straight line also looks still to an IMU, so pair it with a second opinion
// (the replay asks that VO saw no motion, or had none to give).
class StationaryDetector {
 public:
  struct Options {
    double window_s = 0.4;
    double gyro_std = 0.01;   // rad/s, per axis
    double accel_std = 0.08;  // m/s^2, per axis
  };
  StationaryDetector() : StationaryDetector(Options{}) {}
  explicit StationaryDetector(const Options& options) : options_(options) {}

  void Add(const ImuSample& sample);
  bool IsStationary() const;
  Vec3 meanGyro() const;
  // Vibration (m/s^2): the accelerometer's change from one reading to the
  // next, which the robot's own motion hardly shows in
  double Vibration() const;

 private:
  Options options_;
  std::deque<ImuSample> window_;
};

}  // namespace vio
