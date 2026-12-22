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

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <vector>

#include "vio/imu/Imu.h"

// Getting IMU readings from the robot controller to the coprocessor (Phase 3
// step 7): a wire format for one reading, a buffer that orders, bounds and
// interpolates readings that arrive late, out of order or not at all, and an
// estimate of the offset between the two clocks.
namespace vio {

// One reading on the wire: 44 bytes, little-endian.
//   u8  version (1)
//   u8  flags: bit 0 gyro, bit 1 accel, bit 2 yaw
//   u16 sequence number (wraps; gaps mark dropped readings)
//   i64 timestamp, microseconds, sender's clock
//   f32 gyro x, y, z (rad/s)
//   f32 accel x, y, z (m/s^2)
//   f32 yaw (rad)
//   u32 reserved (0)
struct ImuWireSample {
  static constexpr size_t kSize = 44;
  static constexpr uint8_t kVersion = 1;

  uint16_t sequence = 0;
  ImuSample sample;

  // Timestamps are rounded to the microsecond and floats to f32
  std::vector<uint8_t> Encode() const;
  // nullopt if the bytes are short or of another version
  static std::optional<ImuWireSample> Decode(std::span<const uint8_t> bytes);
};

// Readings in time order, for a time window. Readings that arrive out of
// order are put in place; repeats of a timestamp are dropped.
class ImuSampleBuffer {
 public:
  // rate_hz: the device's nominal rate, to spot dropped readings.
  // window_s: how much history to keep.
  explicit ImuSampleBuffer(double rate_hz, double window_s = 2.0);

  // false if the reading was a repeat or older than the window
  bool Insert(const ImuSample& sample);

  // The readings to integrate from t0_ns to t1_ns: those inside, with
  // readings interpolated at t0 and t1 added at the ends. Empty if the
  // buffer does not cover [t0, t1].
  std::vector<ImuSample> Between(int64_t t0_ns, int64_t t1_ns) const;

  // A reading interpolated at t_ns (linear in gyro, accel and yaw), or
  // nullopt outside the buffer
  std::optional<ImuSample> At(int64_t t_ns) const;

  // Gaps longer than 1.5 periods seen so far, and the readings they lost
  int64_t gaps() const { return gaps_; }
  int64_t dropped() const { return dropped_; }
  int64_t outOfOrder() const { return out_of_order_; }

  size_t size() const { return samples_.size(); }
  bool empty() const { return samples_.empty(); }
  int64_t newest_ns() const { return samples_.back().timestamp_ns; }
  int64_t oldest_ns() const { return samples_.front().timestamp_ns; }

 private:
  double period_ns_;
  int64_t window_ns_;
  std::deque<ImuSample> samples_;
  int64_t gaps_ = 0, dropped_ = 0, out_of_order_ = 0;
};

// Offset between the sender's clock and ours: local = remote + offset.
//
// Each reading gives local_receive - remote_stamp = offset + latency, with
// latency >= 0 and occasionally near its minimum, so the lower envelope over
// a sliding window tracks the offset (and the smallest latency, which is
// included). A clock drift of tens of ppm moves it by well under the window.
class ClockOffsetEstimator {
 public:
  explicit ClockOffsetEstimator(double window_s = 10.0);

  void Add(int64_t remote_ns, int64_t local_receive_ns);
  std::optional<int64_t> offset_ns() const;
  int64_t ToLocal(int64_t remote_ns) const;

 private:
  struct Pair {
    int64_t local_ns;
    int64_t delta_ns;
  };
  int64_t window_ns_;
  std::deque<Pair> pairs_;  // monotone in delta: a sliding-window minimum
};

}  // namespace vio
