#!/usr/bin/env python3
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


import math

import drivetrain
import wpilib
import wpimath.geometry
from photonlibpy import PhotonCamera, PhotonPoseEstimator, PhotonVio
from robotpy_apriltag import AprilTagField, AprilTagFieldLayout

kRobotToCam = wpimath.geometry.Transform3d(
    wpimath.geometry.Translation3d(0.5, 0.0, 0.5),
    wpimath.geometry.Rotation3d.fromDegrees(0.0, -30.0, 0.0),
)
# How far off a pose from that camera's tags may be: x (m), y (m), heading (rad)
kTagStdDevs = (0.9, 0.9, 0.9)


class MyRobot(wpilib.TimedRobot):
    def robotInit(self) -> None:
        """Robot initialization function"""
        self.controller = wpilib.XboxController(0)
        self.swerve = drivetrain.Drivetrain()
        self.cam = PhotonCamera("YOUR CAMERA NAME")
        self.camPoseEst = PhotonPoseEstimator(
            AprilTagFieldLayout.loadField(AprilTagField.kDefaultField),
            kRobotToCam,
        )
        # The coprocessor's hostname, if it is not "thatotternav", goes in the parentheses. With an
        # IMU connected to the robot controller, send its readings too: see "Sending IMU Readings"
        # in the documentation.
        self.vio = PhotonVio()

    def disabledInit(self) -> None:
        # Where the robot stands: at first the starting pose, after a match period where that ended
        self.standingPose = wpimath.geometry.Pose3d(self.swerve.getPose())

    def disabledPeriodic(self) -> None:
        # Puts VIO on the field before it has seen a tag. It can miss this while it starts.
        if not self.vio.isFieldPoseApplied():
            self.vio.setFieldPose(self.standingPose, 0.05, math.radians(2))

    def robotPeriodic(self) -> None:
        self.swerve.updateOdometry()

        # Time, pose, standard deviations
        measurements = []

        # VIO follows the robot with or without a tag in view
        for est in self.vio.getAllUnreadEstimates():
            if est.onField:
                measurements.append(
                    (est.timestampSeconds, est.estimatedPose, est.stdDevs)
                )

        # Tags from another camera. Not VIO's left one: VIO uses the tags in that one already.
        for result in self.cam.getAllUnreadResults():
            camEstPose = self.camPoseEst.estimateCoprocMultiTagPose(result)
            if camEstPose is None:
                camEstPose = self.camPoseEst.estimateLowestAmbiguityPose(result)
            if camEstPose is not None:
                measurements.append(
                    (
                        camEstPose.timestampSeconds,
                        camEstPose.estimatedPose,
                        kTagStdDevs,
                    )
                )

        # Oldest first: WPILib drops the newer measurements when it gets an older one
        for timestamp, pose, stdDevs in sorted(measurements, key=lambda m: m[0]):
            self.swerve.addVisionPoseEstimate(pose, timestamp, stdDevs)

        self.swerve.log()

    def teleopPeriodic(self) -> None:
        xSpeed = -1.0 * self.controller.getLeftY() * drivetrain.kMaxSpeed
        ySpeed = -1.0 * self.controller.getLeftX() * drivetrain.kMaxSpeed
        rot = -1.0 * self.controller.getRightX() * drivetrain.kMaxAngularSpeed

        self.swerve.drive(xSpeed, ySpeed, rot, True, self.getPeriod())

    def _simulationPeriodic(self) -> None:
        self.swerve.simulationPeriodic()
        return super()._simulationPeriodic()
