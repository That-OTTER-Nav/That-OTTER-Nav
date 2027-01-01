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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.util.Random;
import java.util.function.LongPredicate;
import java.util.stream.LongStream;
import org.junit.jupiter.api.Test;

public class ImuGapsTest {
    private static final long MS = 1_000_000;

    /** What is found in COUNT readings of an IMU with 200 a second, of which some are sent. */
    private static ImuGaps.Gaps of(int count, LongPredicate sent) {
        var gaps = new ImuGaps();
        gaps.add(LongStream.range(0, count).filter(sent).map(i -> i * 5 * MS).toArray());
        return gaps.get();
    }

    @Test
    void nothingIsMissing() {
        var g = of(1000, i -> true);
        assertEquals(0, g.missing(), 1e-9);
        assertEquals(5, g.longestMs(), 1e-9);
    }

    @Test
    void countsWhatWasNeverSent() {
        // The main loop holds up every fourth, then half of them
        var g = of(1001, i -> i % 4 != 1);
        assertEquals(0.25, g.missing(), 0.01);
        assertEquals(10, g.longestMs(), 1e-9);
        g = of(1001, i -> i % 8 < 4);
        assertEquals(0.5, g.missing(), 0.01);
        assertEquals(25, g.longestMs(), 1e-9);
    }

    @Test
    void unevenTimesAreNotMissingReadings() {
        // Stamped when read, up to 1 ms late
        var random = new Random(1);
        var gaps = new ImuGaps();
        for (int i = 0; i < 1000; i++) {
            gaps.add(new long[] {i * 5 * MS + (long) (random.nextDouble() * MS)});
        }
        assertEquals(0, gaps.get().missing(), 0.1);
    }

    @Test
    void aSlowerImuMissesNothing() {
        assertEquals(0, of(1001, i -> i % 2 == 0).missing(), 1e-9);
    }

    @Test
    void forgetsOldGapsAndStops() {
        var gaps = new ImuGaps();
        gaps.add(LongStream.range(0, 200).map(i -> i * 5 * MS).toArray());
        gaps.add(LongStream.range(220, 400).map(i -> i * 5 * MS).toArray());
        assertEquals(105, gaps.get().longestMs(), 1e-9);
        gaps.add(LongStream.range(400, 2500).map(i -> i * 5 * MS).toArray());
        assertEquals(5, gaps.get().longestMs(), 1e-9);

        // Robot code was restarted: that is no gap between readings
        gaps.add(new long[] {20_000 * MS});
        assertNull(gaps.get());
        gaps.add(LongStream.range(0, 200).map(i -> (20_005 + i * 5) * MS).toArray());
        assertNotNull(gaps.get());
        assertEquals(5, gaps.get().longestMs(), 1e-9);
        gaps.clear();
        assertNull(gaps.get());
    }
}
