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
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.fasterxml.jackson.core.JsonProcessingException;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.common.LoadJNI;

public class VioPublisherTest {
    @BeforeAll
    static void load() {
        LoadJNI.loadLibraries();
    }

    @Test
    void robotCodeGetsThePoseWithTheImagesTime() throws JsonProcessingException {
        var nt = NetworkTableInstance.create();
        var table = nt.getTable("/photonvision/vio");
        var all = PubSubOption.keepDuplicates(true);
        try (var pose = table.getStructTopic("pose", Pose3d.struct).subscribe(new Pose3d(), all);
                var stdDevs = table.getDoubleArrayTopic("stdDevs").subscribe(new double[0], all);
                var stdDevs3d = table.getDoubleArrayTopic("stdDevs3d").subscribe(new double[0], all);
                var velocity =
                        table
                                .getStructTopic("velocity", Translation3d.struct)
                                .subscribe(new Translation3d(), all);
                var onField = table.getBooleanTopic("onField").subscribe(true, all);
                var fieldPoseId = table.getIntegerTopic("fieldPoseId").subscribe(-1);
                var publisher = new VioPublisher(table)) {
            assertEquals(0, fieldPoseId.get());
            assertFalse(onField.get());
            double h = Math.sqrt(0.5);
            long micros = NetworkTablesJNI.now();
            var json =
                    "{\"timestampNs\": "
                            + micros
                            + "000, \"pose\": [1, 2, 0.5, "
                            + h
                            + ", 0, 0, "
                            + h
                            + "], \"onField\": true, \"fieldPoseId\": 123, \"stdDevs\": [0.1, 0.2, 0.03], \"stdDevs3d\": [0.1, 0.2, 0.3, 0.01, 0.02, 0.03], \"velocity\": [1, 0, -1]}";
            publisher.frame(VioConfigJson.read(json));

            var got = pose.getAtomic();
            assertEquals(micros, got.timestamp);
            assertEquals(new Translation3d(1, 2, 0.5), got.value.getTranslation());
            assertEquals(Math.PI / 2, got.value.getRotation().getZ(), 1e-9);
            assertArrayEquals(new double[] {0.1, 0.2, 0.03}, stdDevs.get());
            assertArrayEquals(new double[] {0.1, 0.2, 0.3, 0.01, 0.02, 0.03}, stdDevs3d.get());
            assertEquals(new Translation3d(1, 0, -1), velocity.get());
            assertTrue(onField.get());
            assertEquals(123, fieldPoseId.get());
            publisher.notOnField();
            assertFalse(onField.get());
            assertEquals(0, fieldPoseId.get());

            // photon-lib needs every value with the pose's timestamp, also when nothing changed
            pose.readQueue();
            stdDevs.readQueue();
            stdDevs3d.readQueue();
            velocity.readQueue();
            onField.readQueue();
            // Not older than what notOnField sent, or NetworkTables leaves it out
            long later = NetworkTablesJNI.now();
            publisher.frame(VioConfigJson.read(json.replace("" + micros, "" + later)));
            assertEquals(later, pose.readQueue()[0].timestamp);
            assertEquals(later, stdDevs.readQueue()[0].timestamp);
            assertEquals(later, stdDevs3d.readQueue()[0].timestamp);
            assertEquals(later, velocity.readQueue()[0].timestamp);
            assertEquals(later, onField.readQueue()[0].timestamp);
        } finally {
            nt.close();
        }
    }
}
