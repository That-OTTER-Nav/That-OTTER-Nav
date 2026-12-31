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

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.photonvision.PhotonVio.VioStatus;

class VioTest {
    private static final AprilTagFieldLayout FIELD =
            AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

    @BeforeAll
    static void start() {
        assertTrue(HAL.initialize(500, 0));
    }

    private static VioIO.Estimate estimate(double time, double x, double z, boolean onField) {
        return new VioIO.Estimate(
                time,
                new Pose3d(x, 2, z, new Rotation3d(0, 0, 1)),
                0.1,
                0.2,
                0.03,
                new Translation3d(1, 0, 0),
                onField);
    }

    /** What the coprocessor sends arrives in the inputs, and a replay reads the same from the log. */
    @Test
    void aReplayGetsWhatTheRobotGot() {
        var nt = NetworkTableInstance.create();
        PubSubOption[] all = {PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true)};
        var table = nt.getTable("/photonvision/vio/rear");
        try (var pose = table.getStructTopic("pose", Pose3d.struct).publish(all);
                var stdDevs = table.getDoubleArrayTopic("stdDevs").publish(all);
                var stdDevs3d = table.getDoubleArrayTopic("stdDevs3d").publish(all);
                var velocity = table.getStructTopic("velocity", Translation3d.struct).publish(all);
                var onField = table.getBooleanTopic("onField").publish(all);
                var status = table.getStringTopic("status").publish();
                var features = table.getIntegerTopic("diagnostics/features").publish();
                var gyroBias = table.getDoubleArrayTopic("diagnostics/gyroBias").publish();
                var warnings = table.getStringArrayTopic("diagnostics/warnings").publish()) {
            var io = new VioIOPhotonVio(nt, "rear");
            var inputs = new VioIOInputsAutoLogged();
            io.updateInputs(inputs);
            assertFalse(inputs.connected);

            status.set("running");
            features.set(123);
            gyroBias.set(new double[] {1, 2, 3});
            warnings.set(new String[] {"careful"});
            for (int i = 1; i <= 2; i++) {
                stdDevs.set(new double[] {0.1, 0.2, 0.03}, i * 1_000_000);
                stdDevs3d.set(new double[] {0.1, 0.2, 0.3, 0.01, 0.01, 0.03}, i * 1_000_000);
                velocity.set(new Translation3d(i, 0, 0), i * 1_000_000);
                onField.set(true, i * 1_000_000);
                pose.set(new Pose3d(i, 2, 0, new Rotation3d()), i * 1_000_000);
            }
            io.updateInputs(inputs);

            var log = new LogTable(0);
            inputs.toLog(log);
            var replayed = new VioIOInputsAutoLogged();
            replayed.fromLog(log);
            for (var got : new VioIOInputsAutoLogged[] {inputs, replayed}) {
                assertTrue(got.connected);
                assertEquals(VioStatus.RUNNING, got.status);
                assertEquals(123, got.features);
                assertArrayEquals(new double[] {1, 2, 3}, got.gyroBias);
                assertArrayEquals(new String[] {"careful"}, got.warnings);
                assertEquals(2, got.estimates.length);
                assertEquals(2, got.estimates[1].pose().getX());
                assertEquals(2, got.estimates[1].timestampSeconds(), 1e-9);
                assertEquals(0.03, got.estimates[1].headingStdDev());
                assertTrue(got.estimates[1].onField());
            }
        } finally {
            nt.close();
        }
    }

    @Test
    void onlyPosesOnTheFieldReachThePoseEstimator() {
        var sent = new ArrayList<Double>();
        var io =
                new VioIO() {
                    @Override
                    public void updateInputs(VioIOInputs inputs) {
                        inputs.connected = true;
                        inputs.status = VioStatus.RUNNING;
                        inputs.estimates =
                                new Estimate[] {
                                    estimate(1, 3, 0, true),
                                    estimate(2, 3, 0, false), // Where it started is not known
                                    estimate(3, -1, 0, true), // Outside
                                    estimate(4, 3, 2, true), // Flying
                                    estimate(5, 3, 0.1, true)
                                };
                    }
                };
        new Vio(
                        io,
                        FIELD,
                        (robot, time, stdDevs) -> {
                            sent.add(time);
                            assertEquals(0.2, stdDevs.get(1, 0));
                        })
                .periodic();
        assertEquals(List.of(1.0, 5.0), sent);
    }
}
