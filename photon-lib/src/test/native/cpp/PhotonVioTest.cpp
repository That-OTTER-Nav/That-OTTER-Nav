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

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <fmt/format.h>
#include <frc/estimator/DifferentialDrivePoseEstimator.h>
#include <gtest/gtest.h>
#include <networktables/IntegerTopic.h>
#include <networktables/NetworkTable.h>
#include <photon/PhotonVio.h>

using photon::VioStatus;

// Two readings. The same bytes are in the Java and Python tests, and in
// photon-core's ImuTopicTest, which decodes them
static const std::string TWO_READINGS =
    "01030000c0cf6a0000000000cdcccc3dcdcc4cbe9a99993e0000803f000000c000001c4100"
    "00000000000000"
    "0103010048e36a0000000000cdcccc3dcdcc4cbe9a99993e0000803f000000c000001c4100"
    "00000000000000";

class PhotonVioTest : public ::testing::Test {
 protected:
  static constexpr nt::PubSubOptions kAll{.sendAll = true,
                                          .keepDuplicates = true};

  nt::NetworkTableInstance inst = nt::NetworkTableInstance::Create();
  photon::PhotonVio vio{photon::PhotonVio::kDefaultHostname, inst};

  // PhotonVision's side
  std::shared_ptr<nt::NetworkTable> table =
      inst.GetTable("/photonvision/vio/thatotternav");
  nt::StructPublisher<frc::Pose3d> pose =
      table->GetStructTopic<frc::Pose3d>("pose").Publish(kAll);
  nt::DoubleArrayPublisher stdDevs =
      table->GetDoubleArrayTopic("stdDevs").Publish(kAll);
  nt::DoubleArrayPublisher stdDevs3d =
      table->GetDoubleArrayTopic("stdDevs3d").Publish(kAll);
  nt::StructPublisher<frc::Translation3d> velocity =
      table->GetStructTopic<frc::Translation3d>("velocity").Publish(kAll);
  nt::BooleanPublisher onField =
      table->GetBooleanTopic("onField").Publish(kAll);
  nt::StringPublisher status = table->GetStringTopic("status").Publish();

  ~PhotonVioTest() override { nt::NetworkTableInstance::Destroy(inst); }

  void SendRest(int64_t micros, double x, bool isOnField) {
    stdDevs.Set(std::vector{0.1 * x, 0.2, 0.03}, micros);
    stdDevs3d.Set(std::vector{0.1 * x, 0.2, 0.3, 0.01, 0.05, 0.03}, micros);
    velocity.Set({units::meter_t{x}, 0_m, -1_m}, micros);
    onField.Set(isOnField, micros);
  }

  void SendPose(int64_t micros, double x) {
    pose.Set({units::meter_t{x}, 2_m, 0.5_m, {0_rad, 0_rad, 1_rad}}, micros);
  }
};

TEST_F(PhotonVioTest, CoprocessorsAreToldApartByHostname) {
  photon::PhotonVio rear{"rear", inst};
  status.Set("running");
  EXPECT_EQ(photon::VioStatus::kRunning, vio.GetStatus());
  EXPECT_EQ(photon::VioStatus::kUnavailable, rear.GetStatus());
  SendRest(1'000'000, 1, true);
  SendPose(1'000'000, 1);
  EXPECT_EQ(0u, rear.GetAllUnreadEstimates().size());
  EXPECT_EQ(1u, vio.GetAllUnreadEstimates().size());
}

TEST_F(PhotonVioTest, SendsReadingsInTheWireFormat) {
  auto received =
      inst.GetRawTopic("/photonvision/vio/imu").Subscribe("raw", {});
  vio.SendImu(std::vector<photon::ImuReading>{});
  EXPECT_TRUE(received.Get().empty());
  photon::ImuReading r{.timestamp = 7_s,
                       .gyroX = 0.1_rad_per_s,
                       .gyroY = -0.2_rad_per_s,
                       .gyroZ = 0.3_rad_per_s,
                       .accelX = 1_mps_sq,
                       .accelY = -2_mps_sq,
                       .accelZ = 9.75_mps_sq};
  std::vector two{r, r};
  two[1].timestamp = 7.005_s;
  vio.SendImu(two);
  std::string hex;
  for (uint8_t b : received.Get()) {
    hex += fmt::format("{:02x}", b);
  }
  EXPECT_EQ(TWO_READINGS, hex);
  // The sequence number goes on in the next call
  vio.SendImu(r);
  ASSERT_EQ(44u, received.Get().size());
  EXPECT_EQ(2, received.Get()[2]);
}

TEST_F(PhotonVioTest, PutsEachEstimateTogether) {
  for (int i = 1; i <= 3; i++) {
    SendRest(i * 1'000'000, i, i != 2);
    SendPose(i * 1'000'000, i);
  }
  const auto got = vio.GetAllUnreadEstimates();
  ASSERT_EQ(3u, got.size());
  for (int i = 1; i <= 3; i++) {
    const auto& e = got[i - 1];
    EXPECT_NEAR(i, e.timestamp.value(), 1e-9);
    EXPECT_EQ(i, e.estimatedPose.X().value());
    EXPECT_EQ(2, e.estimatedPose.Y().value());
    EXPECT_NEAR(1, e.estimatedPose.Rotation().Z().value(), 1e-9);
    EXPECT_NEAR(0.1 * i, e.stdDevs[0], 1e-12);
    EXPECT_EQ(0.2, e.stdDevs[1]);
    EXPECT_EQ(0.03, e.stdDevs[2]);
    EXPECT_EQ(0.3, e.stdDevs3d[2]);
    EXPECT_EQ(0.05, e.stdDevs3d[4]);
    EXPECT_NEAR(0.1 * i, e.PoseEstimator3dStdDevs()[0], 1e-12);
    EXPECT_EQ(0.05, e.PoseEstimator3dStdDevs()[3]);
    EXPECT_EQ(i, e.velocity.x.value());
    EXPECT_EQ(-1, e.velocity.z.value());
    EXPECT_EQ(i != 2, e.onField);
  }
  EXPECT_TRUE(vio.GetAllUnreadEstimates().empty());
}

TEST_F(PhotonVioTest, WaitsForThePoseOfValuesAlreadyReceived) {
  SendRest(1'000'000, 1, true);
  EXPECT_TRUE(vio.GetAllUnreadEstimates().empty());
  SendPose(1'000'000, 1);
  const auto got = vio.GetAllUnreadEstimates();
  ASSERT_EQ(1u, got.size());
  EXPECT_TRUE(got[0].onField);
}

TEST_F(PhotonVioTest, NeverUsesValuesOfAnotherPose) {
  SendRest(1'000'000, 1, true);
  SendPose(1'000'000, 1);
  // Its own values got lost
  SendPose(1'030'000, 2);
  EXPECT_EQ(1u, vio.GetAllUnreadEstimates().size());
  // Not on the field unless said for this very pose
  stdDevs.Set(std::vector{1.0, 1.0, 1.0}, 1'060'000);
  stdDevs3d.Set(std::vector{1.0, 1.0, 1.0, 1.0, 1.0, 1.0}, 1'060'000);
  velocity.Set({}, 1'060'000);
  SendPose(1'060'000, 3);
  const auto got = vio.GetAllUnreadEstimates();
  ASSERT_EQ(1u, got.size());
  EXPECT_FALSE(got[0].onField);
}

TEST_F(PhotonVioTest, KeepsOnlyTheNewestEstimates) {
  for (int i = 1; i <= 100; i++) {
    SendRest(i * 20'000, i, true);
    SendPose(i * 20'000, i);
  }
  const auto got = vio.GetAllUnreadEstimates();
  ASSERT_EQ(20u, got.size());
  EXPECT_EQ(100, got[19].estimatedPose.X().value());
  EXPECT_EQ(100, got[19].velocity.x.value());
}

TEST_F(PhotonVioTest, MovesAWpilibPoseEstimator) {
  frc::DifferentialDriveKinematics kinematics{0.6_m};
  frc::DifferentialDrivePoseEstimator estimator{
      kinematics, 0_rad, 0_m, 0_m, {}};
  for (int i = 0; i <= 10; i++) {
    estimator.UpdateWithTime(1_s + i * 20_ms, 0_rad, 0_m, 0_m);
  }
  SendRest(1'100'000, 1, true);
  SendPose(1'100'000, 1);
  for (const auto& e : vio.GetAllUnreadEstimates()) {
    if (e.onField) {
      estimator.AddVisionMeasurement(e.estimatedPose.ToPose2d(), e.timestamp,
                                     e.stdDevs);
    }
  }
  const double x = estimator.GetEstimatedPosition().X().value();
  EXPECT_GT(x, 0.01);
  EXPECT_LT(x, 1);
}

TEST_F(PhotonVioTest, TellsVioWhereTheRobotIs) {
  auto received = table->GetDoubleArrayTopic("fieldPose").Subscribe({});
  const frc::Pose3d robot{
      1.5_m, -2.25_m, 0.125_m,
      frc::Rotation3d{frc::Quaternion{0.5, 0.5, -0.5, 0.5}}};
  EXPECT_FALSE(vio.IsFieldPoseApplied());
  vio.SetFieldPose(robot, 5_cm, 0.02_rad, 7_s);
  const auto first = received.Get();
  ASSERT_EQ(11u, first.size());
  EXPECT_GT(first[0], 0);
  // As photon-core's FieldPoseTopicTest reads it
  const std::vector sent{7e6, 1.5,  -2.25, 0.125, 0.5,
                         0.5, -0.5, 0.5,   0.05,  0.02};
  for (size_t i = 0; i < sent.size(); i++) {
    EXPECT_NEAR(sent[i], first[i + 1], 1e-12) << i;
  }
  EXPECT_FALSE(vio.IsFieldPoseApplied());

  // Repeated until it was applied
  vio.SetFieldPose(robot, 5_cm, 0.02_rad, 7.02_s);
  EXPECT_EQ(first[0], received.Get()[0]);
  EXPECT_EQ(7.02e6, received.Get()[1]);
  auto applied = table->GetIntegerTopic("fieldPoseId").Publish();
  applied.Set(static_cast<int64_t>(first[0]));
  EXPECT_TRUE(vio.IsFieldPoseApplied());

  // Then it is another one, as a different pose is
  vio.SetFieldPose(robot, 5_cm, 0.02_rad, 9_s);
  const double second = received.Get()[0];
  EXPECT_GT(second, first[0]);
  EXPECT_FALSE(vio.IsFieldPoseApplied());
  vio.SetFieldPose({}, 5_cm, 0.02_rad);
  EXPECT_GT(received.Get()[0], second);

  // PhotonVision is gone
  applied.Set(static_cast<int64_t>(received.Get()[0]));
  EXPECT_TRUE(vio.IsFieldPoseApplied());
  applied = {};
  EXPECT_FALSE(vio.IsFieldPoseApplied());
  EXPECT_THROW(vio.SetFieldPose(robot, 0_m, 0.02_rad), std::invalid_argument);
}

TEST_F(PhotonVioTest, TellsWhatVioIsDoing) {
  EXPECT_EQ(VioStatus::kUnavailable, vio.GetStatus());
  const std::vector<std::pair<std::string, VioStatus>> all{
      {"off", VioStatus::kOff},
      {"starting", VioStatus::kStarting},
      {"waitingForImu", VioStatus::kWaitingForImu},
      {"waitingForTag", VioStatus::kWaitingForTag},
      {"running", VioStatus::kRunning},
      {"error", VioStatus::kError},
      {"something new", VioStatus::kUnavailable},
      {"running", VioStatus::kRunning}};
  for (const auto& [name, expected] : all) {
    status.Set(name);
    EXPECT_EQ(expected, vio.GetStatus()) << name;
  }
  // PhotonVision is gone
  status = {};
  EXPECT_EQ(VioStatus::kUnavailable, vio.GetStatus());
}
