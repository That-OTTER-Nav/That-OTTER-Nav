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

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawPublisher;
import java.util.HexFormat;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.photonvision.common.LoadJNI;

public class ImuTopicTest {
    private static final double[] READING = {0.1, -0.2, 0.3, 1, -2, 9.75};

    private NetworkTableInstance nt;
    private RawPublisher robot;

    @BeforeAll
    static void load() {
        LoadJNI.loadLibraries();
    }

    @BeforeEach
    void start() {
        nt = NetworkTableInstance.create();
        robot =
                nt.getRawTopic("/imu")
                        .publish("raw", PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
    }

    @AfterEach
    void stop() {
        robot.close();
        nt.close();
    }

    @Test
    void readsEverySampleOnOurClock() {
        // The robot's clock is 5 s ahead
        try (var topic = new ImuTopic(nt, "/imu", () -> 5_000_000)) {
            byte[] a = ImuTopic.encode(1, 7_000_000, READING, 0);
            byte[] b = ImuTopic.encode(2, 7_005_000, READING, 0);
            var both = new byte[a.length + b.length];
            System.arraycopy(a, 0, both, 0, a.length);
            System.arraycopy(b, 0, both, a.length, b.length);
            robot.set(both, 1_000_000);
            robot.set(ImuTopic.encode(3, 7_010_000, READING, 0), 1_010_000);

            var got = topic.poll();
            assertEquals(3, got.timesNanos().length);
            assertEquals(2_000_000_000L, got.timesNanos()[0]);
            assertEquals(2_005_000_000L, got.timesNanos()[1]);
            assertEquals(2_010_000_000L, got.timesNanos()[2]);
            assertEquals(18, got.values().length);
            for (int i = 0; i < 18; i++) assertEquals(READING[i % 6], got.values()[i], 1e-6);
            assertEquals(0, got.unusable());
            assertEquals(0, topic.poll().timesNanos().length);
        }
    }

    /** The bytes that photon-lib sends, checked by PhotonVioTest in Java, C++ and Python. */
    @Test
    void readsWhatPhotonLibSends() {
        try (var topic = new ImuTopic(nt, "/imu", () -> 0)) {
            robot.set(
                    HexFormat.of()
                            .parseHex(
                                    "01030000c0cf6a0000000000cdcccc3dcdcc4cbe9a99993e0000803f000000c000001c410000000000000000"
                                            + "0103010048e36a0000000000cdcccc3dcdcc4cbe9a99993e0000803f000000c000001c410000000000000000"));
            var got = topic.poll();
            assertEquals(0, got.unusable());
            assertArrayEquals(new long[] {7_000_000_000L, 7_005_000_000L}, got.timesNanos());
            assertEquals(12, got.values().length);
            for (int i = 0; i < 12; i++) assertEquals(READING[i % 6], got.values()[i], 1e-6);
        }
    }

    @Test
    void countsWhatItCannotUse() {
        try (var topic = new ImuTopic(nt, "/imu", () -> 0)) {
            byte[] headingOnly = ImuTopic.encode(1, 1, READING, 0.5);
            headingOnly[1] = 4;
            robot.set(headingOnly, 1);
            byte[] future = ImuTopic.encode(2, 2, READING, 0);
            future[0] = 9;
            robot.set(future, 2);
            robot.set(new byte[17], 3);
            var got = topic.poll();
            assertEquals(0, got.timesNanos().length);
            assertEquals(0, got.values().length);
            assertEquals(3, got.unusable());
        }
    }

    @Test
    void takesTheQuickestTripWithoutTimeSync() {
        var offset = new ImuTopic.ClockOffset();
        offset.add(1000, 3_001_500);
        offset.add(6000, 3_006_200); // the quickest: 0.2 ms
        offset.add(11000, 3_031_000);
        assertEquals(3_000_200, offset.get());
        // Forgotten once it is ten seconds old
        offset.add(11_000_000, 14_000_900);
        assertEquals(3_000_900, offset.get());
    }
}
