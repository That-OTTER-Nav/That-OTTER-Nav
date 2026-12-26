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

#include <cmath>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "vio/math/Se3.h"

// IMU device models (Phase 3, step 4): presets for the FRC/FTC sensors in
// vio-core/imu-presets.json, and a simulator that turns true motion into what
// such a device would report. Shared with the dataset tools, which read the
// same JSON (devTools/datasets/imu_models.py).
namespace vio {

// One IMU reading in the body (IMU) frame.
struct ImuSample {
  int64_t timestamp_ns = 0;
  bool has_gyro = false;
  bool has_accel = false;
  bool has_yaw = false;
  Vec3 gyro = Vec3::Zero();   // angular rate, rad/s
  Vec3 accel = Vec3::Zero();  // specific force, m/s^2 (reads +g up when still)
  double yaw = 0.0;           // fused yaw, rad, in the device's own frame
};

struct ImuOutputs {
  bool raw_gyro = false;
  bool raw_accel = false;
  bool fused_yaw = false;
  bool fused_quaternion = false;
  bool timestamped = false;  // samples carry the time they were measured
  bool gyro_z_only = false;  // single-axis gyro (ADXRS450)
};

// SI units throughout; see the "about" block of imu-presets.json. A range or
// LSB of 0 means no saturation or quantization.
struct ImuModel {
  double rate_hz = 100.0;
  double latency_s = 0.0;
  double gyro_range = 0.0, gyro_lsb = 0.0;
  double gyro_noise_density = 0.0;     // rad/s/sqrt(Hz)
  double gyro_bias_random_walk = 0.0;  // rad/s^2/sqrt(Hz)
  double gyro_initial_bias = 0.0;      // rad/s, 1 sigma per axis
  double gyro_scale_error = 0.0;       // fraction, 1 sigma
  double gyro_misalignment = 0.0;      // rad, 1 sigma
  double accel_range = 0.0, accel_lsb = 0.0;
  double accel_noise_density = 0.0;     // m/s^2/sqrt(Hz)
  double accel_bias_random_walk = 0.0;  // m/s^3/sqrt(Hz)
  double accel_initial_bias = 0.0;      // m/s^2, 1 sigma per axis
  double accel_scale_error = 0.0;
  double yaw_drift = 0.0;  // rad/s, 1 sigma of the fused-yaw rate error
  double yaw_noise = 0.0;  // rad, white noise on fused yaw
};

struct ImuPreset {
  std::string name;
  std::string device;
  std::string transport;
  ImuOutputs outputs;
  ImuModel model;

  // Every preset in a presets file. Throws std::runtime_error if the file is
  // missing, malformed, or a preset lacks a model field or its provenance.
  static std::vector<ImuPreset> LoadAll(const std::string& path);
  // One preset by name; throws std::runtime_error if absent.
  static ImuPreset Load(const std::string& path, const std::string& name);
  // One entry of a presets file. Throws std::exception as LoadAll does.
  static ImuPreset FromJson(const std::string& json);
};

// Deterministic normal samples: the same seed gives the same stream with
// every compiler (std::normal_distribution does not), so a dataset seed
// reproduces on Windows, Linux and the Orange Pi alike.
class Rng {
 public:
  explicit Rng(uint64_t seed) : state_(seed) {}
  uint64_t NextU64();
  double Uniform();  // [0, 1)
  double Normal();   // N(0, 1)
  // x, then y, then z (not Vec3(Normal(), Normal(), Normal()): C++ leaves
  // the order of constructor arguments to the compiler)
  Vec3 Normal3() {
    Vec3 v;
    v.x() = Normal();
    v.y() = Normal();
    v.z() = Normal();
    return v;
  }

 private:
  uint64_t state_;
  bool has_spare_ = false;
  double spare_ = 0.0;
};

// Turns true motion into a device's readings: per-run scale and misalignment
// errors and initial biases, bias random walks, white noise, saturation,
// quantization, and drift on the fused yaw.
class ImuSimulator {
 public:
  ImuSimulator(const ImuPreset& preset, uint64_t seed);

  // gyro_true: body angular rate (rad/s). accel_true: body specific force
  // (m/s^2). yaw_true: body yaw in the world (rad). Call in time order, at
  // the preset's rate.
  ImuSample Sample(int64_t t_ns, const Vec3& gyro_true, const Vec3& accel_true,
                   double yaw_true);

  // When the reading reaches the coprocessor, and the timestamp it carries
  // (a device without its own timestamps is stamped on arrival)
  int64_t ArrivalNs(int64_t t_ns) const;

  const ImuPreset& preset() const { return preset_; }
  const Vec3& gyroBias() const { return gyro_bias_; }
  const Vec3& accelBias() const { return accel_bias_; }

 private:
  ImuPreset preset_;
  Rng rng_;
  Mat3 gyro_error_, accel_error_;  // (I + scale) * misalignment
  Vec3 gyro_bias_, accel_bias_;
  double yaw_rate_error_ = 0.0;
  double yaw_error_ = 0.0;
  double yaw_scale_ = 1.0;
  double unwrapped_yaw_ = 0.0, last_yaw_ = 0.0;
  bool has_last_yaw_ = false;
  int64_t last_ns_ = 0;
  bool started_ = false;
};

// Specific force an accelerometer feels: R_world_body^T (a_world - g_world),
// with gravity g_world = (0, 0, -9.80665).
Vec3 SpecificForce(const Mat3& R_world_body, const Vec3& accel_world);

constexpr double kGravity = 9.80665;

// Turns a real IMU's readings into what a worse device would have read on
// the same motion, keeping what the real recording has and a simulator
// would not (vibration, the real sensor's own errors):
// 1. Averages down to the device's rate (a device faster than the source
//    keeps the source's rate: there is nothing to add between samples).
// 2. Turns the body by a mount error the filter is not told about.
// 3. Adds the device's scale, misalignment and initial-bias errors, and only
//    the white noise and bias random walk it has beyond the source (sqrt of
//    the difference of squares), then saturates and quantizes.
// 4. Stamps readings on arrival when the device has no timestamps.
class ImuDegrader {
 public:
  // Chassis vibration added to the accelerometer: band-limited noise, level
  // in the world (x, y horizontal, z vertical), full strength once the body
  // moves faster than full_speed_mps and none at rest (motors off).
  struct Vibration {
    double band_lo_hz = 4.0, band_hi_hz = 22.0;
    double horizontal_rms = 0.0, vertical_rms = 0.0;  // m/s^2 per axis
    double full_speed_mps = 0.3;
    // Robot-to-robot spread: each seed's level is drawn log-normal
    double robot_log_sd = 0.0;
    int tones = 64;  // random sinusoids per axis

    // Swerve robots, fitted to FRC logs (devTools/datasets README, IMU
    // characterization): accelerometer while driving, 2-25 Hz, ~3.1 m/s^2
    // RMS per horizontal axis (3467 2026 Pigeon 2, StuyPulse 2024) and
    // ~6.4 m/s^2 vertical (StuyPulse), spread evenly over 4-22 Hz;
    // log-normal spread sigma 0.2 between robots (frcsim/variations.py)
    static Vibration Swerve() {
      Vibration v;
      v.horizontal_rms = 3.1;
      v.vertical_rms = 6.4;
      v.robot_log_sd = 0.2;
      return v;
    }
    // Per-axis RMS averaged over the three axes, at full strength
    double Rms() const {
      return std::sqrt((2.0 * horizontal_rms * horizontal_rms +
                        vertical_rms * vertical_rms) /
                       3.0);
    }
  };
  // The body's attitude and speed at time t, for vibration; false if unknown
  // (no vibration then)
  using BodyState =
      std::function<bool(int64_t t_ns, Mat3* R_world_body, double* speed)>;

  struct Source {
    double rate_hz = 200.0;
    double gyro_noise_density = 0.0, gyro_bias_random_walk = 0.0;
    double accel_noise_density = 0.0, accel_bias_random_walk = 0.0;
  };

  ImuDegrader(const ImuPreset& target, const Source& source, uint64_t seed,
              double mount_error_rad = 0.0);

  // source: readings with gyro and accel, in time order. body: needed when
  // vibration is set, called in time order
  std::vector<ImuSample> Degrade(const std::vector<ImuSample>& source,
                                 const BodyState& body = {});

  void SetVibration(const Vibration& v) { vibration_ = v; }
  // This seed's vibration scale (the robot drawn from the spread)
  double vibrationScale() const;

  double rateHz() const { return excess_.model.rate_hz; }
  // What ImuSimulator adds on top of the source (the noise figures are the
  // excess, not the device's)
  const ImuPreset& excess() const { return excess_; }
  const Mat3& mount() const { return mount_; }

 private:
  ImuPreset excess_;
  uint64_t seed_;
  Mat3 mount_;
  Vibration vibration_;
};

}  // namespace vio
