#
# MIT License
#
# Copyright (c) PhotonVision
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
#


import struct
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Any, Deque, List, Optional, Tuple

import ntcore
from wpimath.geometry import Pose3d, Translation3d

from .timesync.timeSyncServer import inst

# Version, what is valid, sequence number, time (us), gyro, accelerometer, yaw, reserved
_IMU_READING = struct.Struct("<BBHq3f3ffI")
_IMU_WIRE_VERSION = 1
_HAS_GYRO_AND_ACCEL = 3

_QUEUE_LENGTH = 20

# The parts of an estimate are sent with the same timestamp, but each is converted to the robot's
# clock by itself. Estimates are at least several milliseconds apart.
_SAME_TIME_MICROS = 1000


class VioStatus(Enum):
    """What VIO is doing."""

    kUnavailable = ""
    """PhotonVision is not connected, or VIO has not been switched on since it started"""

    kOff = "off"
    """Switched off, or calibrating"""

    kStarting = "starting"
    """Switched on, no camera images used yet"""

    kWaitingForImu = "waitingForImu"
    """No usable IMU readings yet"""

    kWaitingForTag = "waitingForTag"
    """AprilTags are on, none has been seen yet and setFieldPose was not used, so the position on the
    field is unknown"""

    kRunning = "running"
    """Giving estimates"""

    kError = "error"
    """Something is wrong. The VIO page says what."""


@dataclass
class ImuReading:
    """One reading of the IMU's gyro and accelerometer, in the IMU's own axes: not turned into the
    robot's or the field's."""

    timestampSeconds: float
    """When it was measured, on the clock of wpilib.Timer.getFPGATimestamp(). The time the IMU gives
    for the reading is better than the time it was read, but must first be converted to this clock."""

    gyro: Tuple[float, float, float]
    """The angular rate about x, y and z, in radians per second"""

    accel: Tuple[float, float, float]
    """The acceleration along x, y and z, in meters per second squared. Includes gravity: when still,
    the axis pointing up reads +9.8."""


@dataclass
class VioEstimate:
    """One estimate of where the robot is"""

    estimatedPose: Pose3d
    """The robot's pose: on the field if onField, else relative to where VIO started"""

    timestampSeconds: float
    """When the images were taken, on the clock WPILib's pose estimators use"""

    stdDevs: Tuple[float, float, float]
    """Standard deviations of x (meters), y (meters) and heading (radians), as WPILib's pose
    estimators take them"""

    stdDevs3d: Tuple[float, float, float, float, float, float]
    """For robot code that uses the whole pose: standard deviations of x, y and z (meters), roll, pitch
    and yaw (radians). Roll and pitch are about the robot's forward and left directions, taken level."""

    velocity: Translation3d
    """The robot's velocity in the pose's frame, in meters per second"""

    onField: bool
    """Whether the pose is on the field: true once an AprilTag was seen or a pose from setFieldPose was
    applied. Never give a pose to a field-relative pose estimator when this is false."""

    def poseEstimator3dStdDevs(self) -> Tuple[float, float, float, float]:
        """The standard deviations as WPILib's 3D pose estimators take them, such as
        SwerveDrive4PoseEstimator3d: x, y and z (meters), and one angle (radians) for roll, pitch and
        yaw: the largest of the three."""
        x, y, z, *angles = self.stdDevs3d
        return (x, y, z, max(angles))


def _take(values: Deque[Any], time: int) -> Optional[Any]:
    """Removes everything up to a time. Returns the value from that time, or None without one."""
    while values and values[0].time < time - _SAME_TIME_MICROS:
        values.popleft()
    if not values or values[0].time > time + _SAME_TIME_MICROS:
        return None
    return values.popleft().value


class PhotonVio:
    """Visual-inertial odometry running in PhotonVision: sends it the robot's IMU readings and
    receives its estimates. Set it up on the VIO page of the web UI.

    With VIO on several coprocessors, create one for each, by its hostname. Send the IMU's readings
    through only one of them: all coprocessors get them."""

    kDefaultHostname = "thatotternav"
    """The hostname of a coprocessor that was not renamed"""

    kDefaultImuTopic = "/photonvision/vio/imu"
    """The topic PhotonVision reads IMU readings from, unless changed on the VIO page"""

    def __init__(
        self,
        hostname: str = kDefaultHostname,
        instance: Optional[ntcore.NetworkTableInstance] = None,
        imuTopic: str = kDefaultImuTopic,
    ):
        """Constructs a PhotonVio.

        :param hostname: The coprocessor's hostname, as in its network settings.
        :param instance: The NetworkTableInstance to use, by default the default one.
        :param imuTopic: The topic for the IMU readings, as set on the VIO page.
        """
        if instance is None:
            instance = ntcore.NetworkTableInstance.getDefault()
        self._instance = instance
        self._imuPublisher = instance.getRawTopic(imuTopic).publish(
            "raw", ntcore.PubSubOptions(sendAll=True, keepDuplicates=True)
        )
        self._imuSequence = 0

        table = (
            instance.getTable("photonvision").getSubTable("vio").getSubTable(hostname)
        )
        everyValue = ntcore.PubSubOptions(
            pollStorage=_QUEUE_LENGTH, periodic=0.01, sendAll=True, keepDuplicates=True
        )
        self._poseSubscriber = table.getStructTopic("pose", Pose3d).subscribe(
            Pose3d(), everyValue
        )
        self._stdDevsSubscriber = table.getDoubleArrayTopic("stdDevs").subscribe(
            [], everyValue
        )
        self._stdDevs3dSubscriber = table.getDoubleArrayTopic("stdDevs3d").subscribe(
            [], everyValue
        )
        self._velocitySubscriber = table.getStructTopic(
            "velocity", Translation3d
        ).subscribe(Translation3d(), everyValue)
        self._onFieldSubscriber = table.getBooleanTopic("onField").subscribe(
            False, everyValue
        )
        self._statusTopic = table.getStringTopic("status")
        self._statusSubscriber = self._statusTopic.subscribe("")

        self._fieldPosePublisher = table.getDoubleArrayTopic("fieldPose").publish(
            ntcore.PubSubOptions(sendAll=True, periodic=0.01)
        )
        self._fieldPoseIdTopic = table.getIntegerTopic("fieldPoseId")
        self._fieldPoseIdSubscriber = self._fieldPoseIdTopic.subscribe(0)
        # The last setFieldPose: its id, and what it said without the time
        self._fieldPoseId = 0
        self._fieldPose: List[float] = []

        # Received, but the pose they belong to has not been
        self._stdDevs: Deque[Any] = deque()
        self._stdDevs3d: Deque[Any] = deque()
        self._velocities: Deque[Any] = deque()
        self._onFields: Deque[Any] = deque()

        # PhotonVision needs the robot's clock to place the IMU readings in time
        inst.start()

    def sendImu(self, *readings: ImuReading) -> None:
        """Sends IMU readings to PhotonVision, right away. Call this 100 times a second or more, from
        a wpilib.Notifier: TimedRobot.addPeriodic waits for the main loop, and readings go missing.
        If the IMU collects readings between calls, give all of them, oldest first. Always call it
        from the same thread, which need not be the one that calls the rest.

        :param readings: The readings since the last call.
        """
        if not readings:
            return
        data = bytearray()
        for r in readings:
            data += _IMU_READING.pack(
                _IMU_WIRE_VERSION,
                _HAS_GYRO_AND_ACCEL,
                self._imuSequence,
                round(r.timestampSeconds * 1e6),
                *r.gyro,
                *r.accel,
                0.0,
                0,
            )
            self._imuSequence = (self._imuSequence + 1) & 0xFFFF
        self._imuPublisher.set(bytes(data))
        self._instance.flush()

    def setFieldPose(
        self,
        robot: Pose3d,
        positionStdDev: float,
        headingStdDev: float,
        timestampSeconds: Optional[float] = None,
    ) -> None:
        """Tells VIO where the robot is on the field, so that it does not have to see an AprilTag
        first. Tags correct the pose from then on. PhotonVision can miss this, because it is still
        starting or starts over, so repeat it until it was applied, for example in disabledPeriodic::

            if not self.vio.isFieldPoseApplied():
                self.vio.setFieldPose(startingPose, 0.05, math.radians(2))

        Repeating a pose that was not applied yet does not apply it twice.

        :param robot: The robot's pose on the field, in the blue alliance's coordinates. With an IMU,
            VIO knows the roll and pitch better and ignores these.
        :param positionStdDev: How far off the position may be: 1 standard deviation, in meters.
        :param headingStdDev: How far off the heading may be: 1 standard deviation, in radians.
        :param timestampSeconds: When the robot was there, on the clock of
            wpilib.Timer.getFPGATimestamp(), at most 2 seconds ago. By default now.
        """
        if not positionStdDev > 0 or not headingStdDev > 0:
            raise ValueError("The standard deviations must be above zero")
        q = robot.rotation().getQuaternion()
        said = [
            robot.X(),
            robot.Y(),
            robot.Z(),
            q.W(),
            q.X(),
            q.Y(),
            q.Z(),
            positionStdDev,
            headingStdDev,
        ]
        now = ntcore._now()
        if self.isFieldPoseApplied() or said != self._fieldPose:
            # Different after a restart of the robot code too
            self._fieldPoseId = max(now, self._fieldPoseId + 1)
            self._fieldPose = said
        micros = now if timestampSeconds is None else round(timestampSeconds * 1e6)
        self._fieldPosePublisher.set([float(self._fieldPoseId), float(micros), *said])

    def isFieldPoseApplied(self) -> bool:
        """Whether VIO's estimates include the pose last given to setFieldPose. False if none was
        given, and again after VIO starts over."""
        return (
            self._fieldPoseId != 0
            and self._fieldPoseIdTopic.exists()
            and self._fieldPoseIdSubscriber.get() == self._fieldPoseId
        )

    def getAllUnreadEstimates(self) -> List[VioEstimate]:
        """
        The estimates received since the last call, oldest first. Calling this function clears the
        internal queue, so call it exactly ONCE per loop of your robot code. The queue holds 20
        estimates; older ones are lost if this is not called often enough.
        """
        # The pose is sent after the values that belong to it, so read it before them
        poses = self._poseSubscriber.readQueue()
        self._stdDevs.extend(self._stdDevsSubscriber.readQueue())
        self._stdDevs3d.extend(self._stdDevs3dSubscriber.readQueue())
        self._velocities.extend(self._velocitySubscriber.readQueue())
        self._onFields.extend(self._onFieldSubscriber.readQueue())

        ret = []
        for pose in poses:
            stdDevs = _take(self._stdDevs, pose.time)
            stdDevs3d = _take(self._stdDevs3d, pose.time)
            velocity = _take(self._velocities, pose.time)
            onField = _take(self._onFields, pose.time)
            if stdDevs is None or len(stdDevs) != 3 or velocity is None:
                continue
            if stdDevs3d is None or len(stdDevs3d) != 6:
                continue
            ret.append(
                VioEstimate(
                    pose.value,
                    pose.time * 1e-6,
                    (stdDevs[0], stdDevs[1], stdDevs[2]),
                    tuple(stdDevs3d),
                    velocity,
                    bool(onField),
                )
            )
        for values in (
            self._stdDevs,
            self._stdDevs3d,
            self._velocities,
            self._onFields,
        ):
            while len(values) > _QUEUE_LENGTH:
                values.popleft()
        return ret

    def getStatus(self) -> VioStatus:
        """What VIO is doing."""
        # The last value stays readable after PhotonVision disconnects
        if not self._statusTopic.exists():
            return VioStatus.kUnavailable
        try:
            return VioStatus(self._statusSubscriber.get())
        except ValueError:
            return VioStatus.kUnavailable
