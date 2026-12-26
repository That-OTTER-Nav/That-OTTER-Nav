/*
 * Copyright (C) Photon Vision.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

package org.photonvision.vision.vio;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import java.util.concurrent.atomic.AtomicLong;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.common.LoadJNI;

public class FieldPoseTopicTest {
    // As photon-lib sends it, checked by PhotonVioTest in Java, C++ and Python
    private static final double[] SENT = {
        1, 7_000_000, 1.5, -2.25, 0.125, 0.5, 0.5, -0.5, 0.5, 0.05, 0.02
    };

    @BeforeAll
    static void load() {
        LoadJNI.loadLibraries();
    }

    @Test
    void readsThePoseOnOurClock() {
        var nt = NetworkTableInstance.create();
        var table = nt.getTable("/photonvision/vio");
        // The robot's clock is 5 s ahead
        var offset = new AtomicLong(5_000_000);
        try (var robot = table.getDoubleArrayTopic("fieldPose").publish(PubSubOption.sendAll(true));
                var topic = new FieldPoseTopic(table, offset::get)) {
            assertNull(topic.poll());
            robot.set(new double[] {9});
            robot.set(SENT);
            var got = topic.poll();
            assertEquals(1, got.id());
            assertEquals(2_000_000_000L, got.timeNanos());
            assertArrayEquals(new double[] {1.5, -2.25, 0.125, 0.5, 0.5, -0.5, 0.5}, got.pose());
            assertEquals(0.05, got.positionSigma());
            assertEquals(0.02, got.yawSigma());
            assertNull(topic.poll());

            // Nothing that could upset the estimator
            for (double[] change :
                    new double[][] {{0, 0}, {2, Double.NaN}, {5, 3}, {9, 0}, {10, -1}, {1, 1.0 / 0}}) {
                var bad = SENT.clone();
                bad[(int) change[0]] = change[1];
                robot.set(bad);
                assertNull(topic.poll());
            }
            robot.set(new double[0]);
            assertNull(topic.poll());

            // Without a common clock there is no telling when the robot was there
            offset.set(Long.MIN_VALUE);
            robot.set(new double[] {2, 7_000_000, 0, 0, 0, 1, 0, 0, 0, 0.05, 0.02});
            assertNull(topic.poll());
        } finally {
            nt.close();
        }
    }
}
