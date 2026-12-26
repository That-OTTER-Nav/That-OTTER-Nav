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
    """AprilTags are on and none has been seen yet, so the position on the field is unknown"""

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

    velocity: Translation3d
    """The robot's velocity in the pose's frame, in meters per second"""

    onField: bool
    """Whether the pose is on the field. False without AprilTags. Never give a pose to a
    field-relative pose estimator when this is false."""


def _take(values: Deque[Any], time: int) -> Optional[Any]:
    """Removes everything up to a time. Returns the value from that time, or None without one."""
    while values and values[0].time < time - _SAME_TIME_MICROS:
        values.popleft()
    if not values or values[0].time > time + _SAME_TIME_MICROS:
        return None
    return values.popleft().value


class PhotonVio:
    """Visual-inertial odometry running in PhotonVision: sends it the robot's IMU readings and
    receives its estimates. Set it up on the VIO page of the web UI."""

    kDefaultImuTopic = "/photonvision/vio/imu"
    """The topic PhotonVision reads IMU readings from, unless changed on the VIO page"""

    def __init__(
        self,
        instance: Optional[ntcore.NetworkTableInstance] = None,
        imuTopic: str = kDefaultImuTopic,
    ):
        """Constructs a PhotonVio.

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

        table = instance.getTable("photonvision").getSubTable("vio")
        everyValue = ntcore.PubSubOptions(
            pollStorage=_QUEUE_LENGTH, periodic=0.01, sendAll=True, keepDuplicates=True
        )
        self._poseSubscriber = table.getStructTopic("pose", Pose3d).subscribe(
            Pose3d(), everyValue
        )
        self._stdDevsSubscriber = table.getDoubleArrayTopic("stdDevs").subscribe(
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

        # Received, but the pose they belong to has not been
        self._stdDevs: Deque[Any] = deque()
        self._velocities: Deque[Any] = deque()
        self._onFields: Deque[Any] = deque()

        # PhotonVision needs the robot's clock to place the IMU readings in time
        inst.start()

    def sendImu(self, *readings: ImuReading) -> None:
        """Sends IMU readings to PhotonVision, right away. Call this 100 times a second or more, for
        example from TimedRobot.addPeriodic. If the IMU collects readings between calls, give all of
        them, oldest first.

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

    def getAllUnreadEstimates(self) -> List[VioEstimate]:
        """
        The estimates received since the last call, oldest first. Calling this function clears the
        internal queue, so call it exactly ONCE per loop of your robot code. The queue holds 20
        estimates; older ones are lost if this is not called often enough.
        """
        # The pose is sent after the values that belong to it, so read it before them
        poses = self._poseSubscriber.readQueue()
        self._stdDevs.extend(self._stdDevsSubscriber.readQueue())
        self._velocities.extend(self._velocitySubscriber.readQueue())
        self._onFields.extend(self._onFieldSubscriber.readQueue())

        ret = []
        for pose in poses:
            stdDevs = _take(self._stdDevs, pose.time)
            velocity = _take(self._velocities, pose.time)
            onField = _take(self._onFields, pose.time)
            if stdDevs is None or len(stdDevs) != 3 or velocity is None:
                continue
            ret.append(
                VioEstimate(
                    pose.value,
                    pose.time * 1e-6,
                    (stdDevs[0], stdDevs[1], stdDevs[2]),
                    velocity,
                    bool(onField),
                )
            )
        for values in (self._stdDevs, self._velocities, self._onFields):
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
