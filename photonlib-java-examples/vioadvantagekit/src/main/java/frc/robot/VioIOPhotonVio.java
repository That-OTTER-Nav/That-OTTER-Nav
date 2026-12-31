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
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringArraySubscriber;
import edu.wpi.first.networktables.StringSubscriber;
import org.photonvision.PhotonVio;
import org.photonvision.PhotonVio.ImuReading;
import org.photonvision.PhotonVio.VioStatus;

/** VIO on a coprocessor. */
public class VioIOPhotonVio implements VioIO {
    private final PhotonVio vio;

    private final StringArraySubscriber warnings;
    private final DoubleSubscriber leftFps, rightFps, pairFps, skewMs, imuHz, computeMs, latencyMs;
    private final DoubleSubscriber timeOffsetMs, timeOffsetSigmaMs;
    private final DoubleSubscriber disparityOffsetPx, disparityOffsetSigmaPx;
    private final IntegerSubscriber droppedPairs, features, withDepth, inliers;
    private final IntegerSubscriber tagsSeen, tagsUsed, mapViews, restarts;
    private final BooleanSubscriber clockSynchronized, voLost, stationary;
    private final StringSubscriber tagOutcome;
    private final DoubleArraySubscriber gyroBias, accelBias;

    /**
     * @param hostname the coprocessor's, as in its network settings
     */
    public VioIOPhotonVio(String hostname) {
        this(NetworkTableInstance.getDefault(), hostname);
    }

    public VioIOPhotonVio(NetworkTableInstance nt, String hostname) {
        vio = new PhotonVio(nt, hostname);
        var table = nt.getTable("/photonvision/vio/" + hostname + "/diagnostics");
        warnings = table.getStringArrayTopic("warnings").subscribe(new String[0]);
        leftFps = table.getDoubleTopic("leftFps").subscribe(0);
        rightFps = table.getDoubleTopic("rightFps").subscribe(0);
        pairFps = table.getDoubleTopic("pairFps").subscribe(0);
        skewMs = table.getDoubleTopic("skewMs").subscribe(0);
        imuHz = table.getDoubleTopic("imuHz").subscribe(0);
        computeMs = table.getDoubleTopic("computeMs").subscribe(0);
        latencyMs = table.getDoubleTopic("latencyMs").subscribe(0);
        timeOffsetMs = table.getDoubleTopic("timeOffsetMs").subscribe(0);
        timeOffsetSigmaMs = table.getDoubleTopic("timeOffsetSigmaMs").subscribe(0);
        disparityOffsetPx = table.getDoubleTopic("disparityOffsetPx").subscribe(0);
        disparityOffsetSigmaPx = table.getDoubleTopic("disparityOffsetSigmaPx").subscribe(0);
        droppedPairs = table.getIntegerTopic("droppedPairs").subscribe(0);
        features = table.getIntegerTopic("features").subscribe(0);
        withDepth = table.getIntegerTopic("withDepth").subscribe(0);
        inliers = table.getIntegerTopic("inliers").subscribe(0);
        tagsSeen = table.getIntegerTopic("tagsSeen").subscribe(0);
        tagsUsed = table.getIntegerTopic("tagsUsed").subscribe(0);
        mapViews = table.getIntegerTopic("mapViews").subscribe(0);
        restarts = table.getIntegerTopic("restarts").subscribe(0);
        clockSynchronized = table.getBooleanTopic("clockSynchronized").subscribe(false);
        voLost = table.getBooleanTopic("voLost").subscribe(false);
        stationary = table.getBooleanTopic("stationary").subscribe(false);
        tagOutcome = table.getStringTopic("tagOutcome").subscribe("");
        gyroBias = table.getDoubleArrayTopic("gyroBias").subscribe(new double[0]);
        accelBias = table.getDoubleArrayTopic("accelBias").subscribe(new double[0]);
    }

    @Override
    public void updateInputs(VioIOInputs inputs) {
        inputs.status = vio.getStatus();
        inputs.connected = inputs.status != VioStatus.UNAVAILABLE;
        inputs.fieldPoseApplied = vio.isFieldPoseApplied();
        inputs.estimates =
                vio.getAllUnreadEstimates().stream()
                        .map(
                                e ->
                                        new Estimate(
                                                e.timestampSeconds(),
                                                e.estimatedPose(),
                                                e.stdDevs().get(0, 0),
                                                e.stdDevs().get(1, 0),
                                                e.stdDevs().get(2, 0),
                                                e.velocity(),
                                                e.onField()))
                        .toArray(Estimate[]::new);

        inputs.warnings = warnings.get();
        inputs.leftFps = leftFps.get();
        inputs.rightFps = rightFps.get();
        inputs.pairFps = pairFps.get();
        inputs.skewMs = skewMs.get();
        inputs.imuHz = imuHz.get();
        inputs.droppedPairs = droppedPairs.get();
        inputs.clockSynchronized = clockSynchronized.get();
        inputs.computeMs = computeMs.get();
        inputs.latencyMs = latencyMs.get();
        inputs.features = features.get();
        inputs.withDepth = withDepth.get();
        inputs.inliers = inliers.get();
        inputs.voLost = voLost.get();
        inputs.stationary = stationary.get();
        inputs.tagsSeen = tagsSeen.get();
        inputs.tagsUsed = tagsUsed.get();
        inputs.tagOutcome = tagOutcome.get();
        inputs.mapViews = mapViews.get();
        inputs.gyroBias = gyroBias.get();
        inputs.accelBias = accelBias.get();
        inputs.timeOffsetMs = timeOffsetMs.get();
        inputs.timeOffsetSigmaMs = timeOffsetSigmaMs.get();
        inputs.disparityOffsetPx = disparityOffsetPx.get();
        inputs.disparityOffsetSigmaPx = disparityOffsetSigmaPx.get();
        inputs.restarts = restarts.get();
    }

    @Override
    public void setFieldPose(Pose3d robot, double positionStdDev, double headingStdDev) {
        vio.setFieldPose(robot, positionStdDev, headingStdDev);
    }

    /**
     * Sends the IMU's readings, 100 times a second or more. It may be called from a thread of its
     * own, always the same one.
     */
    public void sendImu(ImuReading... readings) {
        vio.sendImu(readings);
    }
}
