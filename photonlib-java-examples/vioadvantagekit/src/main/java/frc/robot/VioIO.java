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

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import org.littletonrobotics.junction.AutoLog;
import org.photonvision.PhotonVio.VioStatus;

/**
 * Everything that comes from VIO, in one place, as AdvantageKit wants it: what {@link
 * #updateInputs} reads is logged every loop, and a replay gets it from the log instead.
 */
public interface VioIO {
    @AutoLog
    class VioIOInputs {
        /** The coprocessor is connected, and VIO has been on since it started. */
        public boolean connected = false;

        public VioStatus status = VioStatus.UNAVAILABLE;

        /** VIO's estimates include the pose last given to {@link VioIO#setFieldPose}. */
        public boolean fieldPoseApplied = false;

        /** All since the last loop, oldest first. */
        public Estimate[] estimates = {};

        // The rest is not for driving, but for finding out why the estimates are as they are. The
        // topics are described in vio-jni/README.md.

        /** What the VIO page warns of. */
        public String[] warnings = {};

        // How well the estimator is fed
        public double leftFps = 0;
        public double rightFps = 0;
        public double pairFps = 0;
        public double skewMs = 0;
        public double imuHz = 0;
        public long droppedPairs = 0;
        public boolean clockSynchronized = false;

        // How long it takes
        public double computeMs = 0;
        public double latencyMs = 0;

        // What the cameras see
        public long features = 0;
        public long withDepth = 0;
        public long inliers = 0;
        public boolean voLost = false;
        public boolean stationary = false;
        public long tagsSeen = 0;
        public long tagsUsed = 0;
        public String tagOutcome = "";
        public long mapViews = 0;

        // What it learned about the sensors
        public double[] gyroBias = {};
        public double[] accelBias = {};
        public double timeOffsetMs = 0;
        public double timeOffsetSigmaMs = 0;
        public double disparityOffsetPx = 0;
        public double disparityOffsetSigmaPx = 0;

        /** How often it failed and started over. */
        public long restarts = 0;
    }

    /** A PhotonVio.VioEstimate in types that can be logged. */
    record Estimate(
            double timestampSeconds,
            Pose3d pose,
            double xStdDev,
            double yStdDev,
            double headingStdDev,
            Translation3d velocity,
            boolean onField) {}

    default void updateInputs(VioIOInputs inputs) {}

    /** See {@link org.photonvision.PhotonVio#setFieldPose(Pose3d, double, double)}. */
    default void setFieldPose(Pose3d robot, double positionStdDev, double headingStdDev) {}
}
