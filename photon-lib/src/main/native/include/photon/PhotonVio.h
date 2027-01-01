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

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>
#include <deque>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Translation3d.h>
#include <networktables/BooleanTopic.h>
#include <networktables/DoubleArrayTopic.h>
#include <networktables/IntegerTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/RawTopic.h>
#include <networktables/StringTopic.h>
#include <networktables/StructTopic.h>
#include <units/acceleration.h>
#include <units/angle.h>
#include <units/angular_velocity.h>
#include <units/length.h>
#include <units/time.h>
#include <units/velocity.h>
#include <wpi/array.h>

namespace photon {

/** What VIO is doing. */
enum class VioStatus {
  /** PhotonVision is not connected, or VIO has not been switched on since it
     started. */
  kUnavailable,
  /** Switched off, or calibrating. */
  kOff,
  /** Switched on, no camera images used yet. */
  kStarting,
  /** No usable IMU readings yet. */
  kWaitingForImu,
  /** AprilTags are on, none has been seen yet and SetFieldPose was not used, so
     the position on the field is unknown. */
  kWaitingForTag,
  /** Giving estimates. */
  kRunning,
  /** Something is wrong. The VIO page says what. */
  kError
};

/**
 * One reading of the IMU's gyro and accelerometer, in the IMU's own axes: not
 * turned into the robot's or the field's.
 */
struct ImuReading {
  /** When it was measured, on the clock of frc::Timer::GetFPGATimestamp(). The
   * time the IMU gives for the reading is better than the time it was read, but
   * must first be converted to this clock. */
  units::second_t timestamp;
  units::radians_per_second_t gyroX;
  units::radians_per_second_t gyroY;
  units::radians_per_second_t gyroZ;
  /** The acceleration includes gravity: when still, the axis pointing up reads
   * +9.8 m/s². */
  units::meters_per_second_squared_t accelX;
  units::meters_per_second_squared_t accelY;
  units::meters_per_second_squared_t accelZ;
};

/** The robot's velocity in the frame of the pose it comes with. */
struct VioVelocity {
  units::meters_per_second_t x;
  units::meters_per_second_t y;
  units::meters_per_second_t z;
};

/** One estimate of where the robot is. */
struct VioEstimate {
  /** The robot's pose: on the field if onField, else relative to where VIO
   * started. */
  frc::Pose3d estimatedPose;
  /** When the images were taken, on the clock WPILib's pose estimators use. */
  units::second_t timestamp;
  /** Standard deviations of x (meters), y (meters) and heading (radians), as
   * WPILib's pose estimators take them. */
  wpi::array<double, 3> stdDevs;
  /** For robot code that uses the whole pose: standard deviations of x, y and z
   * (meters), roll, pitch and yaw (radians). Roll and pitch are about the
   * robot's forward and left directions, taken level. */
  wpi::array<double, 6> stdDevs3d;
  VioVelocity velocity;
  /** Whether the pose is on the field: true once an AprilTag was seen or a pose
   * from SetFieldPose was applied. Never give a pose to a field-relative pose
   * estimator when this is false. */
  bool onField;

  /** The standard deviations as WPILib's 3D pose estimators take them, such as
   * frc::SwerveDrivePoseEstimator3d: x, y and z (meters), and one angle
   * (radians) for roll, pitch and yaw: the largest of the three. */
  wpi::array<double, 4> PoseEstimator3dStdDevs() const {
    return {stdDevs3d[0], stdDevs3d[1], stdDevs3d[2],
            std::max({stdDevs3d[3], stdDevs3d[4], stdDevs3d[5]})};
  }
};

/**
 * Visual-inertial odometry running in PhotonVision: sends it the robot's IMU
 * readings and receives its estimates. Set it up on the VIO page of the web UI.
 *
 * With VIO on several coprocessors, create one for each, by its hostname. Send
 * the IMU's readings through only one of them: all coprocessors get them.
 */
class PhotonVio {
 public:
  /** The hostname of a coprocessor that was not renamed. */
  static constexpr std::string_view kDefaultHostname = "thatotternav";

  /** The topic PhotonVision reads IMU readings from, unless changed on the VIO
   * page. */
  static constexpr std::string_view kDefaultImuTopic = "/photonvision/vio/imu";

  /**
   * Constructs a PhotonVio.
   *
   * @param hostname The coprocessor's hostname, as in its network settings
   * @param instance The NetworkTableInstance to use. This can be a custom
   * instance in simulation, but should *usually* be the default NTInstance from
   * {@link NetworkTableInstance::getDefault}
   * @param imuTopic The topic for the IMU readings, as set on the VIO page
   */
  explicit PhotonVio(std::string_view hostname = kDefaultHostname,
                     nt::NetworkTableInstance instance =
                         nt::NetworkTableInstance::GetDefault(),
                     std::string_view imuTopic = kDefaultImuTopic);

  /**
   * Sends IMU readings to PhotonVision, right away. Call this 100 times a
   * second or more, from a frc::Notifier: TimedRobot::AddPeriodic waits for
   * the main loop, and readings go missing. If the IMU collects readings
   * between calls, give all of them, oldest first. Always call it from the
   * same thread, which need not be the one that calls the rest.
   *
   * @param readings The readings since the last call
   */
  void SendImu(std::span<const ImuReading> readings);

  /**
   * Sends one IMU reading to PhotonVision, right away.
   *
   * @param reading The reading
   */
  void SendImu(const ImuReading& reading) { SendImu(std::span{&reading, 1}); }

  /**
   * Tells VIO where the robot is on the field, so that it does not have to see
   * an AprilTag first. Tags correct the pose from then on. PhotonVision can
   * miss this, because it is still starting or starts over, so repeat it until
   * it was applied, for example in DisabledPeriodic:
   *
   * <pre>
   * if (!vio.IsFieldPoseApplied()) {
   *   vio.SetFieldPose(startingPose, 5_cm, 2_deg);
   * }
   * </pre>
   *
   * Repeating a pose that was not applied yet does not apply it twice.
   *
   * @param robot The robot's pose on the field, in the blue alliance's
   * coordinates. With an IMU, VIO knows the roll and pitch better and ignores
   * these.
   * @param positionStdDev How far off the position may be: 1 standard deviation
   * @param headingStdDev How far off the heading may be: 1 standard deviation
   * @param timestamp When the robot was there, on the clock of
   * frc::Timer::GetFPGATimestamp(), at most 2 seconds ago. By default now.
   * @throws std::invalid_argument if a standard deviation is not above zero
   */
  void SetFieldPose(const frc::Pose3d& robot, units::meter_t positionStdDev,
                    units::radian_t headingStdDev,
                    std::optional<units::second_t> timestamp = std::nullopt);

  /**
   * Whether VIO's estimates include the pose last given to SetFieldPose.
   *
   * @return True if so. False if none was given, and again after VIO starts
   * over.
   */
  bool IsFieldPoseApplied() const;

  /**
   * The estimates received since the last call, oldest first. Calling this
   * function clears the internal queue, so call it exactly ONCE per loop of
   * your robot code. The queue holds 20 estimates; older ones are lost if this
   * is not called often enough.
   *
   * @return The estimates, possibly none
   */
  std::vector<VioEstimate> GetAllUnreadEstimates();

  /**
   * What VIO is doing.
   *
   * @return The status
   */
  VioStatus GetStatus() const;

 private:
  nt::NetworkTableInstance m_instance;
  nt::RawPublisher m_imuPublisher;
  nt::StructSubscriber<frc::Pose3d> m_poseSubscriber;
  nt::DoubleArraySubscriber m_stdDevsSubscriber;
  nt::DoubleArraySubscriber m_stdDevs3dSubscriber;
  nt::StructSubscriber<frc::Translation3d> m_velocitySubscriber;
  nt::BooleanSubscriber m_onFieldSubscriber;
  nt::StringSubscriber m_statusSubscriber;
  nt::DoubleArrayPublisher m_fieldPosePublisher;
  nt::IntegerSubscriber m_fieldPoseIdSubscriber;

  // Received, but the pose they belong to has not been
  std::deque<nt::TimestampedDoubleArray> m_stdDevs;
  std::deque<nt::TimestampedDoubleArray> m_stdDevs3d;
  std::deque<nt::Timestamped<frc::Translation3d>> m_velocities;
  std::deque<nt::TimestampedBoolean> m_onFields;

  uint16_t m_imuSequence = 0;

  // The last SetFieldPose: its id, and what it said without the time
  int64_t m_fieldPoseId = 0;
  std::array<double, 9> m_fieldPose{};
};

}  // namespace photon
