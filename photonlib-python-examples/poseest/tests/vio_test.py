###################################################################################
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
###################################################################################

"""The pose follows VIO while no tag is in view, also when the wheels are wrong."""

import math

import drivetrain
import ntcore
import pytest
import robot
import wpilib
import wpilib.simulation
from photonlibpy.estimatedRobotPose import EstimatedRobotPose
from photonlibpy.targeting import PhotonPipelineResult
from wpimath.geometry import Pose2d, Pose3d, Translation3d
from wpimath.kinematics import SwerveModulePosition

kSpeed = 2.0  # m/s
kLoop = 0.02  # s


class Camera:
    """Sends a frame in every loop, without a tag in it"""

    def getAllUnreadResults(self):
        return [PhotonPipelineResult()]


class Coprocessor:
    """Publishes VIO's topics"""

    def __init__(self) -> None:
        nt = ntcore.NetworkTableInstance.getDefault()
        table = nt.getTable("/photonvision/vio/thatotternav")
        every = ntcore.PubSubOptions(sendAll=True, keepDuplicates=True)
        self.pose = table.getStructTopic("pose", Pose3d).publish(every)
        self.stdDevs = table.getDoubleArrayTopic("stdDevs").publish(every)
        self.stdDevs3d = table.getDoubleArrayTopic("stdDevs3d").publish(every)
        self.velocity = table.getStructTopic("velocity", Translation3d).publish(every)
        self.onField = table.getBooleanTopic("onField").publish(every)
        self.fieldPose = table.getDoubleArrayTopic("fieldPose").subscribe([])
        self.fieldPoseId = table.getIntegerTopic("fieldPoseId").publish()

    def send(self, pose: Pose2d, seconds: float, onField: bool = True) -> None:
        micros = round(seconds * 1e6)
        self.stdDevs.set([0.03, 0.03, 0.01], micros)
        self.stdDevs3d.set([0.03, 0.03, 0.03, 0.01, 0.01, 0.01], micros)
        self.velocity.set(Translation3d(), micros)
        self.onField.set(onField, micros)
        self.pose.set(Pose3d(pose), micros)


@pytest.fixture
def myRobot():
    r = robot.MyRobot()
    r.robotInit()
    r.cam = Camera()
    return r


def drive(r, seconds: float, sendVio) -> float:
    """Drives forward while the wheels turn 30 % too far. Returns how far off the pose is, in m."""
    start = drivetrain.kInitialPose
    begin = wpilib.Timer.getFPGATimestamp()
    true = start
    modules = (r.swerve.frontLeft, r.swerve.frontRight)
    modules += (r.swerve.backLeft, r.swerve.backRight)
    while (t := wpilib.Timer.getFPGATimestamp() - begin) < seconds:
        true = Pose2d(start.X() + kSpeed * t, start.Y(), start.rotation())
        for m in modules:
            m.getPosition = lambda d=1.3 * kSpeed * t: SwerveModulePosition(
                d, start.rotation()
            )
        sendVio(true, begin + t)
        r.robotPeriodic()
        wpilib.simulation.stepTimingAsync(kLoop)
    return r.swerve.getPose().translation().distance(true.translation())


@pytest.fixture(autouse=True)
def pausedClock():
    wpilib.simulation.pauseTiming()
    wpilib.simulation.stepTimingAsync(1)
    yield
    wpilib.simulation.resumeTiming()


def test_followsVioWithoutTags(myRobot) -> None:
    coprocessor = Coprocessor()
    assert drive(myRobot, 5, coprocessor.send) < 0.1


def test_keepsGoingOnTheWheelsWithoutVioAndTags(myRobot) -> None:
    # 30 % of 10 m: wrong, but it goes on
    assert drive(myRobot, 5, lambda pose, seconds: None) == pytest.approx(3, abs=0.1)


def test_leavesOutVioWhileItIsNotOnTheField(myRobot) -> None:
    coprocessor = Coprocessor()
    drive(myRobot, 1, lambda pose, s: coprocessor.send(Pose2d(), s, onField=False))
    assert myRobot.swerve.getPose().X() == pytest.approx(3.6, abs=0.1)


def test_tellsVioWhereTheRobotStands(myRobot) -> None:
    coprocessor = Coprocessor()
    myRobot.disabledInit()
    myRobot.disabledPeriodic()
    sent = coprocessor.fieldPose.get()
    start = drivetrain.kInitialPose
    assert sent[2:4] == pytest.approx([start.X(), start.Y()])
    assert sent[9:] == pytest.approx([0.05, math.radians(2)])
    # Again until VIO has it, and then no more
    coprocessor.fieldPoseId.set(int(sent[0]))
    wpilib.simulation.stepTimingAsync(kLoop)
    myRobot.disabledPeriodic()
    assert coprocessor.fieldPose.get() == sent


def test_usesTagsToo(myRobot) -> None:
    there = Pose3d(Pose2d(3, 1, 0))
    myRobot.camPoseEst.estimateCoprocMultiTagPose = lambda _: EstimatedRobotPose(
        there, wpilib.Timer.getFPGATimestamp(), []
    )
    for _ in range(250):
        myRobot.robotPeriodic()
        wpilib.simulation.stepTimingAsync(kLoop)
    assert myRobot.swerve.getPose().X() == pytest.approx(3, abs=0.1)
