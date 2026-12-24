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

#include <cmath>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "vio/transport/ImuTransport.h"

namespace vio {
namespace {

ImuSample Reading(int64_t t_ns, double value) {
  ImuSample s;
  s.timestamp_ns = t_ns;
  s.has_gyro = s.has_accel = s.has_yaw = true;
  s.gyro = Vec3::Constant(value);
  s.accel = Vec3(0, 0, kGravity) + Vec3::Constant(value);
  s.yaw = value;
  return s;
}

TEST(ImuWireTest, RoundTrips) {
  ImuWireSample w;
  w.sequence = 65535;
  w.sample = Reading(1'234'567'890'123, 0.25);
  w.sample.has_accel = false;
  const std::vector<uint8_t> bytes = w.Encode();
  ASSERT_EQ(bytes.size(), ImuWireSample::kSize);
  const auto back = ImuWireSample::Decode(bytes);
  ASSERT_TRUE(back.has_value());
  EXPECT_EQ(back->sequence, 65535);
  EXPECT_EQ(back->sample.timestamp_ns, 1'234'567'890'000);  // to the us
  EXPECT_TRUE(back->sample.has_gyro);
  EXPECT_FALSE(back->sample.has_accel);
  EXPECT_TRUE(back->sample.has_yaw);
  EXPECT_FLOAT_EQ(static_cast<float>(back->sample.gyro.x()), 0.25f);
  EXPECT_FLOAT_EQ(static_cast<float>(back->sample.yaw), 0.25f);
}

TEST(ImuWireTest, IsLittleEndian) {
  ImuWireSample w;
  w.sequence = 0x0102;
  w.sample.timestamp_ns = 1000;  // 1 us
  const std::vector<uint8_t> bytes = w.Encode();
  EXPECT_EQ(bytes[0], ImuWireSample::kVersion);
  EXPECT_EQ(bytes[2], 0x02);
  EXPECT_EQ(bytes[3], 0x01);
  EXPECT_EQ(bytes[4], 0x01);  // timestamp, low byte first
  EXPECT_EQ(bytes[11], 0x00);
}

TEST(ImuWireTest, RejectsBadBytes) {
  std::vector<uint8_t> bytes = ImuWireSample{}.Encode();
  EXPECT_FALSE(ImuWireSample::Decode(
                   std::span<const uint8_t>(bytes.data(), bytes.size() - 1))
                   .has_value());
  bytes[0] = 2;  // a future version
  EXPECT_FALSE(ImuWireSample::Decode(bytes).has_value());
  ImuWireSample nan;
  nan.sample.yaw = std::nan("");
  EXPECT_FALSE(ImuWireSample::Decode(nan.Encode()).has_value());
}

TEST(ImuSampleBufferTest, OrdersLateReadingsAndDropsRepeats) {
  ImuSampleBuffer buffer(100.0);
  EXPECT_TRUE(buffer.Insert(Reading(0, 0)));
  EXPECT_TRUE(buffer.Insert(Reading(20'000'000, 2)));
  EXPECT_EQ(buffer.gaps(), 1);
  EXPECT_EQ(buffer.dropped(), 1);
  EXPECT_TRUE(buffer.Insert(Reading(10'000'000, 1)));  // arrives late
  EXPECT_EQ(buffer.outOfOrder(), 1);
  EXPECT_EQ(buffer.dropped(), 0);
  EXPECT_FALSE(buffer.Insert(Reading(10'000'000, 1)));  // a repeat
  ASSERT_EQ(buffer.size(), 3u);
  const auto all = buffer.Between(0, 20'000'000);
  ASSERT_EQ(all.size(), 3u);
  for (size_t i = 0; i < all.size(); ++i) {
    EXPECT_NEAR(all[i].gyro.x(), static_cast<double>(i), 1e-12);
  }
}

TEST(ImuSampleBufferTest, CountsDroppedReadings) {
  ImuSampleBuffer buffer(200.0);
  for (int i = 0; i < 100; ++i) {
    if (i >= 40 && i < 43) continue;  // three lost
    buffer.Insert(Reading(i * 5'000'000LL, i));
  }
  EXPECT_EQ(buffer.gaps(), 1);
  EXPECT_EQ(buffer.dropped(), 3);
}

TEST(ImuSampleBufferTest, InterpolatesTheEnds) {
  ImuSampleBuffer buffer(100.0);
  for (int i = 0; i <= 10; ++i) buffer.Insert(Reading(i * 10'000'000LL, i));
  const auto span = buffer.Between(15'000'000, 42'000'000);
  ASSERT_EQ(span.size(), 5u);  // 15, 20, 30, 40, 42 ms
  EXPECT_EQ(span.front().timestamp_ns, 15'000'000);
  EXPECT_NEAR(span.front().gyro.x(), 1.5, 1e-12);
  EXPECT_EQ(span.back().timestamp_ns, 42'000'000);
  EXPECT_NEAR(span.back().accel.z(), kGravity + 4.2, 1e-12);
  EXPECT_TRUE(buffer.Between(50'000'000, 120'000'000).empty());  // past end
}

TEST(ImuSampleBufferTest, InterpolatesYawAcrossTheWrap) {
  ImuSampleBuffer buffer(100.0);
  buffer.Insert(Reading(0, 3.1));
  buffer.Insert(Reading(10'000'000, -3.1));
  const auto mid = buffer.At(5'000'000);
  ASSERT_TRUE(mid.has_value());
  EXPECT_NEAR(std::abs(mid->yaw), 3.14159265, 1e-6);
}

TEST(ImuSampleBufferTest, KeepsOnlyTheWindow) {
  ImuSampleBuffer buffer(100.0, 0.5);
  for (int i = 0; i < 200; ++i) buffer.Insert(Reading(i * 10'000'000LL, i));
  EXPECT_LE(buffer.newest_ns() - buffer.oldest_ns(), 500'000'000);
  EXPECT_FALSE(buffer.Insert(Reading(0, 0)));  // too old
}

TEST(ClockOffsetEstimatorTest, TracksTheOffsetThroughJitter) {
  // Robot clock 3.2 s behind ours; latency 4-30 ms, at least 4 ms
  constexpr int64_t offset = 3'200'000'000;
  constexpr int64_t min_latency = 4'000'000;
  ClockOffsetEstimator clock;
  EXPECT_FALSE(clock.offset_ns().has_value());
  Rng rng(9);
  for (int i = 0; i < 2000; ++i) {
    const int64_t remote = i * 2'500'000LL;
    const int64_t latency =
        min_latency + static_cast<int64_t>(26e6 * std::pow(rng.Uniform(), 3));
    clock.Add(remote, remote + offset + latency);
  }
  ASSERT_TRUE(clock.offset_ns().has_value());
  // The estimate includes the smallest latency, which is what we want:
  // ToLocal then gives the earliest the reading could have arrived
  EXPECT_GE(*clock.offset_ns(), offset + min_latency);
  EXPECT_LT(*clock.offset_ns(), offset + min_latency + 500'000);
  EXPECT_EQ(clock.ToLocal(0), *clock.offset_ns());
}

TEST(ClockOffsetEstimatorTest, FollowsAStepAfterTheWindow) {
  ClockOffsetEstimator clock(1.0);
  for (int i = 0; i < 400; ++i) {
    const int64_t remote = i * 10'000'000LL;
    const int64_t step = i < 200 ? 0 : 50'000'000;  // the robot clock reset
    clock.Add(remote, remote + 1'000'000'000 + step);
  }
  EXPECT_EQ(*clock.offset_ns(), 1'050'000'000);
}

}  // namespace
}  // namespace vio
