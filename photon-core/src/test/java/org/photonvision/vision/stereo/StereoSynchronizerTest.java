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

package org.photonvision.vision.stereo;

import static org.junit.jupiter.api.Assertions.*;
import static org.photonvision.vision.stereo.StereoSide.LEFT;
import static org.photonvision.vision.stereo.StereoSide.RIGHT;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

public class StereoSynchronizerTest {
    static final long MS = 1_000_000;

    static TimestampedFrame<String> f(String name, long tMs) {
        return new TimestampedFrame<>(name, tMs * MS, tMs);
    }

    @Test
    public void pairsFramesWithinTolerance() {
        var s = new StereoSynchronizer<String>(new StereoSyncConfig(MS, 8));
        assertTrue(s.offer(LEFT, f("l0", 100)).isEmpty());
        var p = s.offer(RIGHT, new TimestampedFrame<>("r0", 100 * MS + 400_000, 0));
        assertEquals(1, p.size());
        assertEquals("l0", p.get(0).left().payload());
        assertEquals("r0", p.get(0).right().payload());
        assertEquals(400_000, p.get(0).skewNanos());
        assertEquals(100 * MS + 200_000, p.get(0).captureNanos());
        assertEquals(0, s.pending(LEFT) + s.pending(RIGHT));
    }

    @Test
    public void unmatchableFramesAreDropped() {
        var dropped = new ArrayList<String>();
        var s =
                new StereoSynchronizer<String>(
                        new StereoSyncConfig(MS, 8), fr -> dropped.add(fr.payload()));
        s.offer(LEFT, f("l0", 100));
        s.offer(LEFT, f("l1", 133));
        // Right frame at 133 ms: l0 can never match it or anything later.
        var p = s.offer(RIGHT, f("r1", 133));
        assertEquals(List.of("l0"), dropped);
        assertEquals(1, p.size());
        assertEquals("l1", p.get(0).left().payload());
        var st = s.stats();
        assertEquals(1, st.pairs());
        assertEquals(1, st.droppedLeft());
        assertEquals(0, st.droppedRight());
    }

    @Test
    public void prefersTheClosestFrame() {
        // Loose tolerance: r0 is acceptable for l0, but r1 (arrived too) is closer.
        var s = new StereoSynchronizer<String>(new StereoSyncConfig(20 * MS, 8));
        s.offer(RIGHT, f("r0", 90));
        s.offer(RIGHT, f("r1", 101));
        var p = s.offer(LEFT, f("l0", 100));
        assertEquals(1, p.size());
        assertEquals("r1", p.get(0).right().payload());
        assertEquals(1, s.stats().droppedRight());
    }

    @Test
    public void outOfOrderFramesAreRejected() {
        var s = new StereoSynchronizer<String>(new StereoSyncConfig(MS, 8));
        s.offer(LEFT, f("l1", 200));
        assertTrue(s.offer(LEFT, f("l0", 199)).isEmpty());
        assertTrue(s.offer(LEFT, f("dup", 200)).isEmpty());
        assertEquals(2, s.stats().outOfOrderLeft());
        assertEquals(2, s.stats().droppedLeft());
        assertEquals(1, s.pending(LEFT));
    }

    @Test
    public void stalledCameraCapsTheOtherQueue() {
        var dropped = new ArrayList<String>();
        var s =
                new StereoSynchronizer<String>(
                        new StereoSyncConfig(MS, 4), fr -> dropped.add(fr.payload()));
        for (int i = 0; i < 10; i++) s.offer(LEFT, f("l" + i, 100 + 33L * i));
        assertEquals(4, s.pending(LEFT));
        assertEquals(List.of("l0", "l1", "l2", "l3", "l4", "l5"), dropped);
        // The right camera comes back in time for l9.
        var p = s.offer(RIGHT, f("r", 100 + 33L * 9));
        assertEquals("l9", p.get(0).left().payload());
        s.flush();
        assertEquals(0, s.pending(LEFT));
        assertEquals(9, s.stats().droppedLeft());
    }

    @Test
    public void statsTrackSkew() {
        var s = new StereoSynchronizer<String>(new StereoSyncConfig(MS, 8));
        long[] skewsUs = {100, -300, 500};
        for (int i = 0; i < 3; i++) {
            s.offer(LEFT, new TimestampedFrame<>("l", (i + 1) * 33 * MS, i));
            s.offer(RIGHT, new TimestampedFrame<>("r", (i + 1) * 33 * MS + skewsUs[i] * 1000, i));
        }
        var st = s.stats();
        assertEquals(3, st.pairs());
        assertEquals(500_000, st.maxAbsSkewNanos());
        assertEquals(300_000, st.meanAbsSkewNanos(), 1e-6);
        assertEquals(
                Math.sqrt((100.0 * 100 + 300 * 300 + 500 * 500) / 3) * 1000, st.rmsSkewNanos(), 1e-3);
    }

    @Test
    public void configForFrameRate() {
        var hw = StereoSyncConfig.forFrameRate(60, StereoSyncConfig.TriggerMode.HARDWARE_TRIGGER);
        assertEquals(StereoSyncConfig.HARDWARE_TRIGGER_TOLERANCE_NANOS, hw.toleranceNanos());
        var free = StereoSyncConfig.forFrameRate(30, StereoSyncConfig.TriggerMode.FREE_RUN);
        assertTrue(free.toleranceNanos() < Math.round(1e9 / 30) / 2.0);
        assertTrue(free.toleranceNanos() > 16 * MS);
        // At very high rates the trigger tolerance is capped at half a period.
        assertEquals(
                Math.round(1e9 / 1000) / 2,
                StereoSyncConfig.forFrameRate(1000, StereoSyncConfig.TriggerMode.HARDWARE_TRIGGER)
                        .toleranceNanos());
        assertThrows(
                IllegalArgumentException.class,
                () -> StereoSyncConfig.forFrameRate(0, StereoSyncConfig.TriggerMode.FREE_RUN));
        assertThrows(IllegalArgumentException.class, () -> new StereoSyncConfig(-1, 4));
        assertThrows(IllegalArgumentException.class, () -> new StereoSyncConfig(1, 0));
    }
}
