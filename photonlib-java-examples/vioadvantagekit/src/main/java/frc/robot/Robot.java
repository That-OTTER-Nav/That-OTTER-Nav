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
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.ADIS16470_IMU.IMUAxis;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.photonvision.PhotonVio;
import org.photonvision.PhotonVio.ImuReading;

/** Logs VIO with AdvantageKit. See README.md. */
public class Robot extends LoggedRobot {
    /** On a computer: replay the log this names, instead of connecting to a coprocessor. */
    private static final boolean REPLAY = System.getenv("AKIT_LOG_PATH") != null;

    /** The coprocessor's hostname, as in its network settings. */
    private static final String kCoprocessor = PhotonVio.kDefaultHostname;

    private static final Pose3d START = new Pose3d(2, 4, 0, new Rotation3d());

    // A robot's own wheels and gyro go in here. This example has none, and stands still
    private final DifferentialDrivePoseEstimator poseEstimator =
            new DifferentialDrivePoseEstimator(
                    new DifferentialDriveKinematics(0.6), Rotation2d.kZero, 0, 0, new Pose2d());

    private final Vio vio;
    private ADIS16470_IMU imu;
    private Notifier imuSender;

    public Robot() {
        Logger.recordMetadata("ProjectName", "vioadvantagekit");
        VioIO io;
        if (isReal()) {
            Logger.addDataReceiver(new WPILOGWriter()); // To a USB stick
            Logger.addDataReceiver(new NT4Publisher());
            var photonVio = new VioIOPhotonVio(kCoprocessor);
            startSendingImu(photonVio);
            io = photonVio;
        } else if (!REPLAY) {
            Logger.addDataReceiver(new WPILOGWriter());
            Logger.addDataReceiver(new NT4Publisher());
            io = new VioIOPhotonVio(kCoprocessor);
        } else {
            setUseTiming(false); // As fast as possible
            String log = LogFileUtil.findReplayLog();
            Logger.setReplaySource(new WPILOGReader(log));
            Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(log, "_sim")));
            io = new VioIO() {};
        }
        Logger.start();

        var field = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
        vio = new Vio(io, field, poseEstimator::addVisionMeasurement);
    }

    /** LoggedRobot has no addPeriodic, and its 20 ms loop is too slow for the IMU. */
    private void startSendingImu(VioIOPhotonVio to) {
        imu = new ADIS16470_IMU();
        imuSender =
                new Notifier(
                        () ->
                                to.sendImu(
                                        new ImuReading(
                                                Timer.getFPGATimestamp(),
                                                Math.toRadians(imu.getRate(IMUAxis.kX)),
                                                Math.toRadians(imu.getRate(IMUAxis.kY)),
                                                Math.toRadians(imu.getRate(IMUAxis.kZ)),
                                                imu.getAccelX(),
                                                imu.getAccelY(),
                                                imu.getAccelZ())));
        imuSender.setName("VIO IMU");
        imuSender.startPeriodic(0.005);
    }

    @Override
    public void robotPeriodic() {
        poseEstimator.updateWithTime(Timer.getTimestamp(), Rotation2d.kZero, 0, 0);
        vio.periodic();
        Logger.recordOutput("RobotPose", poseEstimator.getEstimatedPosition());
    }

    @Override
    public void disabledPeriodic() {
        vio.setStart(START);
    }
}
