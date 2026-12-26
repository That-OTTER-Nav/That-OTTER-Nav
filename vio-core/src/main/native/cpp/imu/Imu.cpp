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

#include "vio/imu/Imu.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <wpi/json.h>

namespace vio {

namespace {

constexpr const char* kModelFields[] = {"rate_hz",
                                        "latency_s",
                                        "gyro_range",
                                        "gyro_lsb",
                                        "gyro_noise_density",
                                        "gyro_bias_random_walk",
                                        "gyro_initial_bias",
                                        "gyro_scale_error",
                                        "gyro_misalignment",
                                        "accel_range",
                                        "accel_lsb",
                                        "accel_noise_density",
                                        "accel_bias_random_walk",
                                        "accel_initial_bias",
                                        "accel_scale_error",
                                        "yaw_drift",
                                        "yaw_noise"};

ImuPreset Parse(const wpi::json& p) {
  ImuPreset out;
  out.name = p.at("name").get<std::string>();
  out.device = p.at("device").get<std::string>();
  out.transport = p.at("transport").get<std::string>();
  const wpi::json& o = p.at("outputs");
  out.outputs.raw_gyro = o.at("raw_gyro").get<bool>();
  out.outputs.raw_accel = o.at("raw_accel").get<bool>();
  out.outputs.fused_yaw = o.at("fused_yaw").get<bool>();
  out.outputs.fused_quaternion = o.at("fused_quaternion").get<bool>();
  out.outputs.timestamped = o.at("timestamped").get<bool>();
  out.outputs.gyro_z_only =
      o.contains("gyro_axes") && o.at("gyro_axes").get<std::string>() == "z";

  const wpi::json& m = p.at("model");
  const wpi::json& prov = p.at("provenance");
  const bool ideal = out.name == "ideal";
  for (const char* field : kModelFields) {
    if (!m.contains(field)) {
      throw std::runtime_error("preset " + out.name + ": model lacks " + field);
    }
    if (!ideal && !prov.contains(field)) {
      throw std::runtime_error("preset " + out.name + ": no provenance for " +
                               field);
    }
  }
  ImuModel& d = out.model;
  d.rate_hz = m.at("rate_hz").get<double>();
  d.latency_s = m.at("latency_s").get<double>();
  d.gyro_range = m.at("gyro_range").get<double>();
  d.gyro_lsb = m.at("gyro_lsb").get<double>();
  d.gyro_noise_density = m.at("gyro_noise_density").get<double>();
  d.gyro_bias_random_walk = m.at("gyro_bias_random_walk").get<double>();
  d.gyro_initial_bias = m.at("gyro_initial_bias").get<double>();
  d.gyro_scale_error = m.at("gyro_scale_error").get<double>();
  d.gyro_misalignment = m.at("gyro_misalignment").get<double>();
  d.accel_range = m.at("accel_range").get<double>();
  d.accel_lsb = m.at("accel_lsb").get<double>();
  d.accel_noise_density = m.at("accel_noise_density").get<double>();
  d.accel_bias_random_walk = m.at("accel_bias_random_walk").get<double>();
  d.accel_initial_bias = m.at("accel_initial_bias").get<double>();
  d.accel_scale_error = m.at("accel_scale_error").get<double>();
  d.yaw_drift = m.at("yaw_drift").get<double>();
  d.yaw_noise = m.at("yaw_noise").get<double>();
  if (d.rate_hz <= 0.0) {
    throw std::runtime_error("preset " + out.name + ": rate_hz must be > 0");
  }
  return out;
}

double Quantize(double v, double lsb) {
  return lsb > 0.0 ? std::round(v / lsb) * lsb : v;
}

double Saturate(double v, double range) {
  if (range <= 0.0) return v;
  return std::fmax(-range, std::fmin(range, v));
}

// (I + diag(scale)) * small rotation: a fixed per-device error
Mat3 SensorError(Rng& rng, double scale_sigma, double misalignment_sigma) {
  Mat3 scale = Mat3::Identity();
  for (int i = 0; i < 3; ++i) scale(i, i) += scale_sigma * rng.Normal();
  return scale * ExpSO3(misalignment_sigma * rng.Normal3());
}

}  // namespace

std::vector<ImuPreset> ImuPreset::LoadAll(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot read IMU presets " + path);
  std::vector<ImuPreset> out;
  try {
    const wpi::json j = wpi::json::parse(file);
    if (j.at("format").get<std::string>() != "photonvision-vio-imu-presets") {
      throw std::runtime_error("not a photonvision-vio-imu-presets file");
    }
    for (const auto& p : j.at("presets")) out.push_back(Parse(p));
  } catch (const std::exception& e) {
    throw std::runtime_error(path + ": " + e.what());
  }
  return out;
}

ImuPreset ImuPreset::Load(const std::string& path, const std::string& name) {
  for (auto& p : LoadAll(path)) {
    if (p.name == name) return p;
  }
  throw std::runtime_error(path + ": no IMU preset named " + name);
}

ImuPreset ImuPreset::FromJson(const std::string& json) {
  return Parse(wpi::json::parse(json));
}

uint64_t Rng::NextU64() {
  // splitmix64: tiny, fast, and the same on every platform
  uint64_t z = (state_ += 0x9E3779B97F4A7C15ull);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
  return z ^ (z >> 31);
}

double Rng::Uniform() {
  return static_cast<double>(NextU64() >> 11) * 0x1.0p-53;
}

double Rng::Normal() {
  if (has_spare_) {
    has_spare_ = false;
    return spare_;
  }
  // Box-Muller
  double u1 = Uniform();
  while (u1 <= 0.0) u1 = Uniform();
  const double u2 = Uniform();
  const double r = std::sqrt(-2.0 * std::log(u1));
  const double a = 2.0 * 3.14159265358979323846 * u2;
  spare_ = r * std::sin(a);
  has_spare_ = true;
  return r * std::cos(a);
}

Vec3 SpecificForce(const Mat3& R_world_body, const Vec3& accel_world) {
  return R_world_body.transpose() * (accel_world + Vec3(0.0, 0.0, kGravity));
}

ImuSimulator::ImuSimulator(const ImuPreset& preset, uint64_t seed)
    : preset_(preset), rng_(seed) {
  const ImuModel& m = preset_.model;
  gyro_error_ = SensorError(rng_, m.gyro_scale_error, m.gyro_misalignment);
  accel_error_ = SensorError(rng_, m.accel_scale_error, 0.0);
  gyro_bias_ = m.gyro_initial_bias * rng_.Normal3();
  accel_bias_ = m.accel_initial_bias * rng_.Normal3();
  yaw_rate_error_ = m.yaw_drift * rng_.Normal();
  yaw_scale_ = 1.0 + m.gyro_scale_error * rng_.Normal();
}

int64_t ImuSimulator::ArrivalNs(int64_t t_ns) const {
  return t_ns + static_cast<int64_t>(preset_.model.latency_s * 1e9);
}

ImuSample ImuSimulator::Sample(int64_t t_ns, const Vec3& gyro_true,
                               const Vec3& accel_true, double yaw_true) {
  const ImuModel& m = preset_.model;
  const double dt =
      started_ ? static_cast<double>(t_ns - last_ns_) * 1e-9 : 0.0;
  started_ = true;
  last_ns_ = t_ns;
  if (dt > 0.0) {
    gyro_bias_ += m.gyro_bias_random_walk * std::sqrt(dt) * rng_.Normal3();
    accel_bias_ += m.accel_bias_random_walk * std::sqrt(dt) * rng_.Normal3();
    yaw_error_ += yaw_rate_error_ * dt;
  }
  // White noise of a sample at the device rate: density * sqrt(rate)
  const double root_rate = std::sqrt(m.rate_hz);

  ImuSample s;
  s.timestamp_ns = preset_.outputs.timestamped ? t_ns : ArrivalNs(t_ns);
  if (preset_.outputs.raw_gyro) {
    Vec3 g = gyro_error_ * gyro_true + gyro_bias_ +
             m.gyro_noise_density * root_rate * rng_.Normal3();
    if (preset_.outputs.gyro_z_only) g.x() = g.y() = 0.0;
    for (int i = 0; i < 3; ++i) {
      g[i] = Quantize(Saturate(g[i], m.gyro_range), m.gyro_lsb);
    }
    s.gyro = g;
    s.has_gyro = true;
  }
  if (preset_.outputs.raw_accel) {
    Vec3 a = accel_error_ * accel_true + accel_bias_ +
             m.accel_noise_density * root_rate * rng_.Normal3();
    for (int i = 0; i < 3; ++i) {
      a[i] = Quantize(Saturate(a[i], m.accel_range), m.accel_lsb);
    }
    s.accel = a;
    s.has_accel = true;
  }
  if (preset_.outputs.fused_yaw) {
    // Scale the unwrapped yaw: the device integrates its rate, so a scale
    // error accumulates over turns
    unwrapped_yaw_ = has_last_yaw_
                         ? unwrapped_yaw_ + WrapAngle(yaw_true - last_yaw_)
                         : yaw_true;
    last_yaw_ = yaw_true;
    has_last_yaw_ = true;
    s.yaw = WrapAngle(unwrapped_yaw_ * yaw_scale_ + yaw_error_ +
                      m.yaw_noise * rng_.Normal());
    s.has_yaw = true;
  }
  return s;
}

namespace {
double Excess(double device, double source) {
  return std::sqrt(std::max(0.0, device * device - source * source));
}
}  // namespace

ImuDegrader::ImuDegrader(const ImuPreset& target, const Source& source,
                         uint64_t seed, double mount_error_rad)
    : excess_(target), seed_(seed) {
  if (!target.outputs.raw_gyro || !target.outputs.raw_accel ||
      target.outputs.gyro_z_only) {
    throw std::invalid_argument(target.name +
                                ": needs a 3-axis gyro and accelerometer");
  }
  if (source.rate_hz <= 0.0) {
    throw std::invalid_argument("source IMU rate must be positive");
  }
  ImuModel& m = excess_.model;
  m.rate_hz = std::min(m.rate_hz, source.rate_hz);
  m.gyro_noise_density =
      Excess(m.gyro_noise_density, source.gyro_noise_density);
  m.accel_noise_density =
      Excess(m.accel_noise_density, source.accel_noise_density);
  m.gyro_bias_random_walk =
      Excess(m.gyro_bias_random_walk, source.gyro_bias_random_walk);
  m.accel_bias_random_walk =
      Excess(m.accel_bias_random_walk, source.accel_bias_random_walk);
  excess_.outputs.fused_yaw = excess_.outputs.fused_quaternion = false;
  // The mount error: a random axis, its own stream so the device's errors
  // do not change with it
  Rng rng(seed * 2654435761ULL + 17);
  mount_ = ExpSO3(mount_error_rad * rng.Normal3().normalized());
}

double ImuDegrader::vibrationScale() const {
  Rng rng(seed_ * 40503ULL + 29);
  return std::exp(vibration_.robot_log_sd * rng.Normal());
}

std::vector<ImuSample> ImuDegrader::Degrade(
    const std::vector<ImuSample>& source, const BodyState& body) {
  ImuSimulator sim(excess_, seed_);
  std::vector<ImuSample> out;
  if (source.empty()) return out;
  // Vibration: per world axis, random sinusoids over the band
  struct Tone {
    double w, phase, amp;
  };
  std::vector<Tone> tones[3];
  const Vibration& v = vibration_;
  const bool vibrate = v.Rms() > 0.0 && v.tones > 0 && body;
  if (vibrate) {
    Rng rng(seed_ * 69069ULL + 3);
    const double scale = vibrationScale();
    const double rms[3] = {v.horizontal_rms, v.horizontal_rms, v.vertical_rms};
    for (int axis = 0; axis < 3; ++axis) {
      for (int k = 0; k < v.tones; ++k) {
        const double hz =
            v.band_lo_hz + (v.band_hi_hz - v.band_lo_hz) * rng.Uniform();
        tones[axis].push_back({2.0 * std::numbers::pi * hz,
                               2.0 * std::numbers::pi * rng.Uniform(),
                               scale * rms[axis] * std::sqrt(2.0 / v.tones)});
      }
    }
  }
  const auto period =
      static_cast<int64_t>(std::llround(1e9 / excess_.model.rate_hz));
  const int64_t start = source.front().timestamp_ns;
  Vec3 gyro = Vec3::Zero(), accel = Vec3::Zero();
  double t_sum = 0.0;
  int n = 0;
  int64_t bin = 0;
  auto flush = [&] {
    if (n == 0) return;
    const auto t = start + static_cast<int64_t>(std::llround(t_sum / n));
    out.push_back(
        sim.Sample(t, mount_ * (gyro / n), mount_ * (accel / n), 0.0));
    gyro = accel = Vec3::Zero();
    t_sum = 0.0;
    n = 0;
  };
  for (const ImuSample& s : source) {
    if (!s.has_gyro || !s.has_accel) continue;
    const int64_t b = (s.timestamp_ns - start) / period;
    if (b != bin) {
      flush();
      bin = b;
    }
    gyro += s.gyro;
    accel += s.accel;
    Mat3 R;
    double speed = 0.0;
    if (vibrate && body(s.timestamp_ns, &R, &speed)) {
      const double t = static_cast<double>(s.timestamp_ns - start) * 1e-9;
      Vec3 a_world = Vec3::Zero();
      for (int axis = 0; axis < 3; ++axis) {
        for (const Tone& tone : tones[axis]) {
          a_world[axis] += tone.amp * std::sin(tone.w * t + tone.phase);
        }
      }
      accel +=
          std::min(1.0, speed / v.full_speed_mps) * R.transpose() * a_world;
    }
    t_sum += static_cast<double>(s.timestamp_ns - start);
    ++n;
  }
  flush();
  return out;
}

}  // namespace vio
