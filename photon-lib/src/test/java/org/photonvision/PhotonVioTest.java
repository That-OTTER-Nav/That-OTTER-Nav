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

package org.photonvision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructPublisher;
import java.io.IOException;
import java.util.HexFormat;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.photonvision.PhotonVio.ImuReading;
import org.photonvision.PhotonVio.VioStatus;
import org.photonvision.jni.LibraryLoader;

class PhotonVioTest {
    // Two readings. The same bytes are in the C++ and Python tests, and in photon-core's
    // ImuTopicTest, which decodes them
    private static final String TWO_READINGS =
            "01030000c0cf6a0000000000cdcccc3dcdcc4cbe9a99993e0000803f000000c000001c410000000000000000"
                    + "0103010048e36a0000000000cdcccc3dcdcc4cbe9a99993e0000803f000000c000001c410000000000000000";

    private NetworkTableInstance nt;
    private PhotonVio vio;

    // PhotonVision's side
    private StructPublisher<Pose3d> pose;
    private DoubleArrayPublisher stdDevs;
    private DoubleArrayPublisher stdDevs3d;
    private StructPublisher<Translation3d> velocity;
    private BooleanPublisher onField;
    private StringPublisher status;

    @BeforeAll
    static void load() throws IOException {
        LibraryLoader.loadWpiLibraries();
    }

    @BeforeEach
    void start() {
        nt = NetworkTableInstance.create();
        vio = new PhotonVio(nt, PhotonVio.kDefaultHostname);
        var table = nt.getTable("/photonvision/vio/thatotternav");
        var all = PubSubOption.sendAll(true);
        var same = PubSubOption.keepDuplicates(true);
        pose = table.getStructTopic("pose", Pose3d.struct).publish(all, same);
        stdDevs = table.getDoubleArrayTopic("stdDevs").publish(all, same);
        stdDevs3d = table.getDoubleArrayTopic("stdDevs3d").publish(all, same);
        velocity = table.getStructTopic("velocity", Translation3d.struct).publish(all, same);
        onField = table.getBooleanTopic("onField").publish(all, same);
        status = table.getStringTopic("status").publish();
    }

    @AfterEach
    void stop() {
        vio.close();
        nt.close();
    }

    private void sendRest(long micros, double x, boolean isOnField) {
        stdDevs.set(new double[] {0.1 * x, 0.2, 0.03}, micros);
        stdDevs3d.set(new double[] {0.1 * x, 0.2, 0.3, 0.01, 0.05, 0.03}, micros);
        velocity.set(new Translation3d(x, 0, -1), micros);
        onField.set(isOnField, micros);
    }

    private void sendPose(long micros, double x) {
        pose.set(new Pose3d(x, 2, 0.5, new Rotation3d(0, 0, 1)), micros);
    }

    @Test
    void sendsReadingsInTheWireFormat() {
        try (var received = nt.getRawTopic("/photonvision/vio/imu").subscribe("raw", new byte[0])) {
            vio.sendImu();
            assertEquals(0, received.get().length);
            vio.sendImu(
                    new ImuReading(7.0, 0.1, -0.2, 0.3, 1, -2, 9.75),
                    new ImuReading(7.005, 0.1, -0.2, 0.3, 1, -2, 9.75));
            assertEquals(TWO_READINGS, HexFormat.of().formatHex(received.get()));
            // The sequence number goes on in the next call
            vio.sendImu(new ImuReading(7.01, 0, 0, 0, 0, 0, 0));
            assertEquals(44, received.get().length);
            assertEquals(2, received.get()[2]);
        }
    }

    @Test
    void putsEachEstimateTogether() {
        for (int i = 1; i <= 3; i++) {
            sendRest(i * 1_000_000L, i, i != 2);
            sendPose(i * 1_000_000L, i);
        }
        var got = vio.getAllUnreadEstimates();
        assertEquals(3, got.size());
        for (int i = 1; i <= 3; i++) {
            var e = got.get(i - 1);
            assertEquals(i, e.timestampSeconds(), 1e-9);
            assertEquals(new Translation3d(i, 2, 0.5), e.estimatedPose().getTranslation());
            assertEquals(1, e.estimatedPose().getRotation().getZ(), 1e-9);
            assertEquals(0.1 * i, e.stdDevs().get(0, 0), 1e-12);
            assertEquals(0.2, e.stdDevs().get(1, 0));
            assertEquals(0.03, e.stdDevs().get(2, 0));
            assertEquals(0.3, e.stdDevs3d().get(2, 0));
            assertEquals(0.05, e.stdDevs3d().get(4, 0));
            assertEquals(0.1 * i, e.poseEstimator3dStdDevs().get(0, 0), 1e-12);
            assertEquals(0.05, e.poseEstimator3dStdDevs().get(3, 0));
            assertEquals(new Translation3d(i, 0, -1), e.velocity());
            assertEquals(i != 2, e.onField());
        }
        assertTrue(vio.getAllUnreadEstimates().isEmpty());
    }

    @Test
    void waitsForThePoseOfValuesAlreadyReceived() {
        sendRest(1_000_000, 1, true);
        assertTrue(vio.getAllUnreadEstimates().isEmpty());
        sendPose(1_000_000, 1);
        var got = vio.getAllUnreadEstimates();
        assertEquals(1, got.size());
        assertTrue(got.get(0).onField());
    }

    @Test
    void neverUsesValuesOfAnotherPose() {
        sendRest(1_000_000, 1, true);
        sendPose(1_000_000, 1);
        // Its own values got lost
        sendPose(1_030_000, 2);
        assertEquals(1, vio.getAllUnreadEstimates().size());
        // Not on the field unless said for this very pose
        stdDevs.set(new double[] {1, 1, 1}, 1_060_000);
        stdDevs3d.set(new double[] {1, 1, 1, 1, 1, 1}, 1_060_000);
        velocity.set(new Translation3d(), 1_060_000);
        sendPose(1_060_000, 3);
        var got = vio.getAllUnreadEstimates();
        assertEquals(1, got.size());
        assertFalse(got.get(0).onField());
    }

    @Test
    void keepsOnlyTheNewestEstimates() {
        for (int i = 1; i <= 100; i++) {
            sendRest(i * 20_000L, i, true);
            sendPose(i * 20_000L, i);
        }
        var got = vio.getAllUnreadEstimates();
        assertEquals(20, got.size());
        assertEquals(100, got.get(19).estimatedPose().getX());
        assertEquals(100, got.get(19).velocity().getX());
    }

    @Test
    void movesAWpilibPoseEstimator() {
        var estimator =
                new DifferentialDrivePoseEstimator(
                        new DifferentialDriveKinematics(0.6), new Rotation2d(), 0, 0, new Pose2d());
        for (int i = 0; i <= 10; i++) {
            estimator.updateWithTime(1 + 0.02 * i, new Rotation2d(), 0, 0);
        }
        sendRest(1_100_000, 1, true);
        sendPose(1_100_000, 1);
        for (var e : vio.getAllUnreadEstimates()) {
            if (e.onField()) {
                estimator.addVisionMeasurement(
                        e.estimatedPose().toPose2d(), e.timestampSeconds(), e.stdDevs());
            }
        }
        double x = estimator.getEstimatedPosition().getX();
        assertTrue(x > 0.01 && x < 1, "x = " + x);
    }

    @Test
    void coprocessorsAreToldApartByHostname() {
        var rearTable = nt.getTable("/photonvision/vio/rear");
        try (var rear = new PhotonVio(nt, "rear");
                var rearStatus = rearTable.getStringTopic("status").publish()) {
            status.set("running");
            assertEquals(VioStatus.RUNNING, vio.getStatus());
            assertEquals(VioStatus.UNAVAILABLE, rear.getStatus());
            rearStatus.set("off");
            assertEquals(VioStatus.RUNNING, vio.getStatus());
            assertEquals(VioStatus.OFF, rear.getStatus());

            sendRest(1_000_000, 1, true);
            sendPose(1_000_000, 1);
            assertEquals(0, rear.getAllUnreadEstimates().size());
            assertEquals(1, vio.getAllUnreadEstimates().size());
        }
    }

    @Test
    void tellsVioWhereTheRobotIs() {
        var table = nt.getTable("/photonvision/vio/thatotternav");
        try (var received = table.getDoubleArrayTopic("fieldPose").subscribe(new double[0])) {
            var robot =
                    new Pose3d(1.5, -2.25, 0.125, new Rotation3d(new Quaternion(0.5, 0.5, -0.5, 0.5)));
            assertFalse(vio.isFieldPoseApplied());
            vio.setFieldPose(robot, 0.05, 0.02, 7);
            var got = received.get();
            // As photon-core's FieldPoseTopicTest reads it
            assertArrayEquals(
                    new double[] {got[0], 7_000_000, 1.5, -2.25, 0.125, 0.5, 0.5, -0.5, 0.5, 0.05, 0.02},
                    got,
                    1e-12);
            double id = got[0];
            assertTrue(id > 0);
            assertFalse(vio.isFieldPoseApplied());

            // Repeated until it was applied
            vio.setFieldPose(robot, 0.05, 0.02, 7.02);
            assertEquals(id, received.get()[0]);
            assertEquals(7_020_000, received.get()[1]);
            var applied = table.getIntegerTopic("fieldPoseId").publish();
            applied.set((long) id);
            assertTrue(vio.isFieldPoseApplied());

            // Then it is another one, as a different pose is
            vio.setFieldPose(robot, 0.05, 0.02, 9);
            double second = received.get()[0];
            assertTrue(second > id);
            assertFalse(vio.isFieldPoseApplied());
            vio.setFieldPose(new Pose3d(), 0.05, 0.02);
            assertTrue(received.get()[0] > second);

            // PhotonVision is gone
            applied.set((long) received.get()[0]);
            assertTrue(vio.isFieldPoseApplied());
            applied.close();
            assertFalse(vio.isFieldPoseApplied());
            assertThrows(IllegalArgumentException.class, () -> vio.setFieldPose(robot, 0, 0.02));
        }
    }

    @Test
    void tellsWhatVioIsDoing() {
        assertEquals(VioStatus.UNAVAILABLE, vio.getStatus());
        for (var s :
                new Object[][] {
                    {"off", VioStatus.OFF},
                    {"starting", VioStatus.STARTING},
                    {"waitingForImu", VioStatus.WAITING_FOR_IMU},
                    {"waitingForTag", VioStatus.WAITING_FOR_TAG},
                    {"running", VioStatus.RUNNING},
                    {"error", VioStatus.ERROR},
                    {"something new", VioStatus.UNAVAILABLE},
                    {"running", VioStatus.RUNNING},
                }) {
            status.set((String) s[0]);
            assertEquals(s[1], vio.getStatus());
        }
        // PhotonVision is gone
        status.close();
        assertEquals(VioStatus.UNAVAILABLE, vio.getStatus());
    }
}
