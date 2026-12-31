/*
 * MIT License
 *
 * Copyright (c) PhotonVision
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include "photon/PhotonVio.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <networktables/NetworkTable.h>
#include <wpi/Endian.h>

#include "TimeSync.h"

static constexpr size_t IMU_READING_BYTES = 44;
static constexpr uint8_t IMU_WIRE_VERSION = 1;
static constexpr uint8_t HAS_GYRO_AND_ACCEL = 3;

static constexpr size_t QUEUE_LENGTH = 20;
static constexpr nt::PubSubOptions EVERY_VALUE{.pollStorage = QUEUE_LENGTH,
                                               .periodic = 0.01,
                                               .sendAll = true,
                                               .keepDuplicates = true};

// The parts of an estimate are sent with the same timestamp, but each is
// converted to the robot's clock by itself. Estimates are at least several
// milliseconds apart.
static constexpr int64_t SAME_TIME_MICROS = 1000;

static void WriteFloat(uint8_t* to, double value) {
  wpi::support::endian::write32le(
      to, std::bit_cast<uint32_t>(static_cast<float>(value)));
}

/** Removes everything up to a time, and returns the value from that time. */
template <typename T>
static auto Take(std::deque<T>& from, int64_t time)
    -> std::optional<decltype(T::value)> {
  while (!from.empty() && from.front().time < time - SAME_TIME_MICROS) {
    from.pop_front();
  }
  if (from.empty() || from.front().time > time + SAME_TIME_MICROS) {
    return std::nullopt;
  }
  auto value = std::move(from.front().value);
  from.pop_front();
  return value;
}

template <typename T>
static void AddAll(std::deque<T>& to, const std::vector<T>& values) {
  to.insert(to.end(), values.begin(), values.end());
}

template <typename T>
static void Trim(std::deque<T>& values) {
  while (values.size() > QUEUE_LENGTH) {
    values.pop_front();
  }
}

namespace photon {

PhotonVio::PhotonVio(std::string_view hostname,
                     nt::NetworkTableInstance instance,
                     std::string_view imuTopic)
    : m_instance(instance),
      m_imuPublisher(instance.GetRawTopic(imuTopic).Publish(
          "raw", {.sendAll = true, .keepDuplicates = true})) {
  auto table = instance.GetTable("photonvision")
                   ->GetSubTable("vio")
                   ->GetSubTable(hostname);
  m_poseSubscriber =
      table->GetStructTopic<frc::Pose3d>("pose").Subscribe({}, EVERY_VALUE);
  m_stdDevsSubscriber =
      table->GetDoubleArrayTopic("stdDevs").Subscribe({}, EVERY_VALUE);
  m_stdDevs3dSubscriber =
      table->GetDoubleArrayTopic("stdDevs3d").Subscribe({}, EVERY_VALUE);
  m_velocitySubscriber = table->GetStructTopic<frc::Translation3d>("velocity")
                             .Subscribe({}, EVERY_VALUE);
  m_onFieldSubscriber =
      table->GetBooleanTopic("onField").Subscribe(false, EVERY_VALUE);
  m_statusSubscriber = table->GetStringTopic("status").Subscribe("");
  m_fieldPosePublisher = table->GetDoubleArrayTopic("fieldPose")
                             .Publish({.periodic = 0.01, .sendAll = true});
  m_fieldPoseIdSubscriber = table->GetIntegerTopic("fieldPoseId").Subscribe(0);

  // PhotonVision needs the robot's clock to place the IMU readings in time
  detail::InitTspServer();
}

void PhotonVio::SendImu(std::span<const ImuReading> readings) {
  if (readings.empty()) {
    return;
  }
  std::vector<uint8_t> bytes(IMU_READING_BYTES * readings.size());
  uint8_t* p = bytes.data();
  for (const ImuReading& r : readings) {
    p[0] = IMU_WIRE_VERSION;
    p[1] = HAS_GYRO_AND_ACCEL;
    wpi::support::endian::write16le(p + 2, m_imuSequence++);
    wpi::support::endian::write64le(
        p + 4, std::llround(units::microsecond_t{r.timestamp}.value()));
    WriteFloat(p + 12, r.gyroX.value());
    WriteFloat(p + 16, r.gyroY.value());
    WriteFloat(p + 20, r.gyroZ.value());
    WriteFloat(p + 24, r.accelX.value());
    WriteFloat(p + 28, r.accelY.value());
    WriteFloat(p + 32, r.accelZ.value());
    // The rest stays 0: no yaw; reserved
    p += IMU_READING_BYTES;
  }
  m_imuPublisher.Set(bytes);
  m_instance.Flush();
}

void PhotonVio::SetFieldPose(const frc::Pose3d& robot,
                             units::meter_t positionStdDev,
                             units::radian_t headingStdDev,
                             std::optional<units::second_t> timestamp) {
  if (!(positionStdDev > 0_m) || !(headingStdDev > 0_rad)) {
    throw std::invalid_argument("The standard deviations must be above zero");
  }
  const auto& q = robot.Rotation().GetQuaternion();
  const std::array<double, 9> said{robot.X().value(),
                                   robot.Y().value(),
                                   robot.Z().value(),
                                   q.W(),
                                   q.X(),
                                   q.Y(),
                                   q.Z(),
                                   positionStdDev.value(),
                                   headingStdDev.value()};
  const int64_t now = nt::Now();
  if (m_fieldPoseId == 0 || IsFieldPoseApplied() || said != m_fieldPose) {
    // Different after a restart of the robot code too
    m_fieldPoseId = std::max(now, m_fieldPoseId + 1);
    m_fieldPose = said;
  }
  std::array<double, 11> value;
  value[0] = static_cast<double>(m_fieldPoseId);
  value[1] = timestamp ? std::round(units::microsecond_t{*timestamp}.value())
                       : static_cast<double>(now);
  std::copy(said.begin(), said.end(), value.begin() + 2);
  m_fieldPosePublisher.Set(value);
}

bool PhotonVio::IsFieldPoseApplied() const {
  return m_fieldPoseId != 0 && m_fieldPoseIdSubscriber.GetTopic().Exists() &&
         m_fieldPoseIdSubscriber.Get() == m_fieldPoseId;
}

std::vector<VioEstimate> PhotonVio::GetAllUnreadEstimates() {
  // The pose is sent after the values that belong to it, so read it before them
  const auto poses = m_poseSubscriber.ReadQueue();
  AddAll(m_stdDevs, m_stdDevsSubscriber.ReadQueue());
  AddAll(m_stdDevs3d, m_stdDevs3dSubscriber.ReadQueue());
  AddAll(m_velocities, m_velocitySubscriber.ReadQueue());
  AddAll(m_onFields, m_onFieldSubscriber.ReadQueue());

  std::vector<VioEstimate> out;
  out.reserve(poses.size());
  for (const auto& pose : poses) {
    const auto s = Take(m_stdDevs, pose.time);
    const auto all = Take(m_stdDevs3d, pose.time);
    const auto v = Take(m_velocities, pose.time);
    const auto onField = Take(m_onFields, pose.time);
    if (!s || s->size() != 3 || !all || all->size() != 6 || !v) {
      continue;
    }
    out.push_back(
        {.estimatedPose = pose.value,
         .timestamp = units::microsecond_t{static_cast<double>(pose.time)},
         .stdDevs = {(*s)[0], (*s)[1], (*s)[2]},
         .stdDevs3d = {(*all)[0], (*all)[1], (*all)[2], (*all)[3], (*all)[4],
                       (*all)[5]},
         // Sent as a translation, meaning meters per second
         .velocity = {units::meters_per_second_t{v->X().value()},
                      units::meters_per_second_t{v->Y().value()},
                      units::meters_per_second_t{v->Z().value()}},
         .onField = onField.value_or(false)});
  }
  Trim(m_stdDevs);
  Trim(m_stdDevs3d);
  Trim(m_velocities);
  Trim(m_onFields);
  return out;
}

VioStatus PhotonVio::GetStatus() const {
  // The last value stays readable after PhotonVision disconnects
  if (!m_statusSubscriber.GetTopic().Exists()) {
    return VioStatus::kUnavailable;
  }
  const std::string name = m_statusSubscriber.Get();
  if (name == "off") return VioStatus::kOff;
  if (name == "starting") return VioStatus::kStarting;
  if (name == "waitingForImu") return VioStatus::kWaitingForImu;
  if (name == "waitingForTag") return VioStatus::kWaitingForTag;
  if (name == "running") return VioStatus::kRunning;
  if (name == "error") return VioStatus::kError;
  return VioStatus::kUnavailable;
}

}  // namespace photon
