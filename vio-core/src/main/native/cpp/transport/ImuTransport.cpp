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

#include "vio/transport/ImuTransport.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace vio {

namespace {

template <typename T>
void Put(std::vector<uint8_t>& out, T value) {
  uint8_t bytes[sizeof(T)];
  std::memcpy(bytes, &value, sizeof(T));
  if constexpr (std::endian::native == std::endian::big) {
    std::reverse(bytes, bytes + sizeof(T));
  }
  out.insert(out.end(), bytes, bytes + sizeof(T));
}

template <typename T>
T Get(std::span<const uint8_t> in, size_t& pos) {
  uint8_t bytes[sizeof(T)];
  std::memcpy(bytes, in.data() + pos, sizeof(T));
  if constexpr (std::endian::native == std::endian::big) {
    std::reverse(bytes, bytes + sizeof(T));
  }
  pos += sizeof(T);
  T value;
  std::memcpy(&value, bytes, sizeof(T));
  return value;
}

ImuSample Interpolate(const ImuSample& a, const ImuSample& b, int64_t t_ns) {
  if (b.timestamp_ns == a.timestamp_ns) return a;
  const double f = static_cast<double>(t_ns - a.timestamp_ns) /
                   static_cast<double>(b.timestamp_ns - a.timestamp_ns);
  ImuSample s;
  s.timestamp_ns = t_ns;
  s.has_gyro = a.has_gyro && b.has_gyro;
  s.has_accel = a.has_accel && b.has_accel;
  s.has_yaw = a.has_yaw && b.has_yaw;
  s.gyro = a.gyro + (b.gyro - a.gyro) * f;
  s.accel = a.accel + (b.accel - a.accel) * f;
  s.yaw = WrapAngle(a.yaw + WrapAngle(b.yaw - a.yaw) * f);
  return s;
}

}  // namespace

std::vector<uint8_t> ImuWireSample::Encode() const {
  std::vector<uint8_t> out;
  out.reserve(kSize);
  Put<uint8_t>(out, kVersion);
  Put<uint8_t>(out, static_cast<uint8_t>((sample.has_gyro ? 1 : 0) |
                                         (sample.has_accel ? 2 : 0) |
                                         (sample.has_yaw ? 4 : 0)));
  Put<uint16_t>(out, sequence);
  // Round to the microsecond, toward the nearest (floor division for
  // negative times)
  const int64_t us = static_cast<int64_t>(
      std::floor((static_cast<double>(sample.timestamp_ns) + 500.0) / 1000.0));
  Put<int64_t>(out, us);
  for (int i = 0; i < 3; ++i)
    Put<float>(out, static_cast<float>(sample.gyro[i]));
  for (int i = 0; i < 3; ++i) {
    Put<float>(out, static_cast<float>(sample.accel[i]));
  }
  Put<float>(out, static_cast<float>(sample.yaw));
  Put<uint32_t>(out, 0);
  return out;
}

std::optional<ImuWireSample> ImuWireSample::Decode(
    std::span<const uint8_t> bytes) {
  if (bytes.size() < kSize) return std::nullopt;
  size_t pos = 0;
  if (Get<uint8_t>(bytes, pos) != kVersion) return std::nullopt;
  const uint8_t flags = Get<uint8_t>(bytes, pos);
  ImuWireSample w;
  w.sequence = Get<uint16_t>(bytes, pos);
  w.sample.timestamp_ns = Get<int64_t>(bytes, pos) * 1000;
  for (int i = 0; i < 3; ++i) w.sample.gyro[i] = Get<float>(bytes, pos);
  for (int i = 0; i < 3; ++i) w.sample.accel[i] = Get<float>(bytes, pos);
  w.sample.yaw = Get<float>(bytes, pos);
  w.sample.has_gyro = flags & 1;
  w.sample.has_accel = flags & 2;
  w.sample.has_yaw = flags & 4;
  if (!w.sample.gyro.allFinite() || !w.sample.accel.allFinite() ||
      !std::isfinite(w.sample.yaw)) {
    return std::nullopt;
  }
  return w;
}

ImuSampleBuffer::ImuSampleBuffer(double rate_hz, double window_s)
    : period_ns_(1e9 / rate_hz),
      window_ns_(static_cast<int64_t>(window_s * 1e9)) {}

bool ImuSampleBuffer::Insert(const ImuSample& sample) {
  const int64_t t = sample.timestamp_ns;
  if (samples_.empty()) {
    samples_.push_back(sample);
    return true;
  }
  if (t < newest_ns() - window_ns_) return false;
  if (t > newest_ns()) {
    const double gap = static_cast<double>(t - newest_ns());
    if (gap > 1.5 * period_ns_) {
      ++gaps_;
      dropped_ += std::llround(gap / period_ns_) - 1;
    }
    samples_.push_back(sample);
  } else {
    auto it = std::lower_bound(
        samples_.begin(), samples_.end(), t,
        [](const ImuSample& s, int64_t v) { return s.timestamp_ns < v; });
    if (it != samples_.end() && it->timestamp_ns == t) return false;
    ++out_of_order_;
    // A late reading fills a gap counted as dropped
    if (dropped_ > 0) --dropped_;
    samples_.insert(it, sample);
  }
  while (samples_.front().timestamp_ns < newest_ns() - window_ns_) {
    samples_.pop_front();
  }
  return true;
}

std::optional<ImuSample> ImuSampleBuffer::At(int64_t t_ns) const {
  if (samples_.empty() || t_ns < oldest_ns() || t_ns > newest_ns()) {
    return std::nullopt;
  }
  auto it = std::lower_bound(
      samples_.begin(), samples_.end(), t_ns,
      [](const ImuSample& s, int64_t v) { return s.timestamp_ns < v; });
  if (it->timestamp_ns == t_ns) return *it;
  return Interpolate(*(it - 1), *it, t_ns);
}

std::vector<ImuSample> ImuSampleBuffer::Between(int64_t t0_ns,
                                                int64_t t1_ns) const {
  std::vector<ImuSample> out;
  const auto a = At(t0_ns), b = At(t1_ns);
  if (!a || !b || t1_ns < t0_ns) return out;
  out.push_back(*a);
  for (const auto& s : samples_) {
    if (s.timestamp_ns > t0_ns && s.timestamp_ns < t1_ns) out.push_back(s);
  }
  if (t1_ns > t0_ns) out.push_back(*b);
  return out;
}

ClockOffsetEstimator::ClockOffsetEstimator(double window_s)
    : window_ns_(static_cast<int64_t>(window_s * 1e9)) {}

void ClockOffsetEstimator::Add(int64_t remote_ns, int64_t local_receive_ns) {
  const int64_t delta = local_receive_ns - remote_ns;
  while (!pairs_.empty() && pairs_.back().delta_ns >= delta) pairs_.pop_back();
  pairs_.push_back({local_receive_ns, delta});
  while (pairs_.front().local_ns < local_receive_ns - window_ns_) {
    pairs_.pop_front();
  }
}

std::optional<int64_t> ClockOffsetEstimator::offset_ns() const {
  if (pairs_.empty()) return std::nullopt;
  return pairs_.front().delta_ns;
}

int64_t ClockOffsetEstimator::ToLocal(int64_t remote_ns) const {
  return remote_ns + offset_ns().value_or(0);
}

}  // namespace vio
