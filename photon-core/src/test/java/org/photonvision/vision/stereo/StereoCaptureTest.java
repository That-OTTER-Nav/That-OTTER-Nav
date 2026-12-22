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

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.Supplier;
import org.junit.jupiter.api.Test;

/** Two real capture threads with simulated cameras (timestamps only, no images). */
public class StereoCaptureTest {
    static final long MS = 1_000_000;

    /** A camera producing frames every period with a fixed offset, paced at about 1 ms per frame. */
    static Supplier<Optional<TimestampedFrame<Long>>> camera(
            long offsetNanos, int count, AtomicInteger made) {
        var seq = new AtomicLong();
        return () -> {
            long k = seq.getAndIncrement();
            if (k >= count) {
                try {
                    Thread.sleep(5);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                }
                return Optional.empty();
            }
            // Pace like a real camera (much faster than 60 FPS, but never far ahead of the other).
            try {
                Thread.sleep(1);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return Optional.empty();
            }
            made.incrementAndGet();
            return Optional.of(new TimestampedFrame<>(k, 1_000 * MS + k * 16_667_000 + offsetNanos, k));
        };
    }

    @Test
    public void pairsAcrossThreads() throws Exception {
        int n = 200;
        var pairs = Collections.synchronizedList(new ArrayList<StereoPair<Long>>());
        var done = new CountDownLatch(n);
        var made = new AtomicInteger();
        var released = new AtomicInteger();
        var sync =
                new StereoSynchronizer<Long>(new StereoSyncConfig(MS, 64), f -> released.incrementAndGet());
        try (var cap =
                new StereoCapture<>(
                        camera(0, n, made),
                        camera(300_000, n, made),
                        sync,
                        p -> {
                            pairs.add(p);
                            done.countDown();
                        })) {
            cap.start();
            assertTrue(done.await(20, TimeUnit.SECONDS), "pairs: " + pairs.size());
        }
        assertEquals(2 * n, made.get());
        assertEquals(n, pairs.size());
        List<StereoPair<Long>> copy;
        synchronized (pairs) {
            copy = new ArrayList<>(pairs);
        }
        for (int i = 0; i < copy.size(); i++) {
            assertEquals(
                    copy.get(i).left().payload(),
                    copy.get(i).right().payload(),
                    "frame " + i + " paired with its partner");
            assertEquals(300_000, copy.get(i).skewNanos());
        }
        assertEquals(0, released.get());
    }

    @Test
    public void closeReleasesUnmatchedFrames() throws Exception {
        var made = new AtomicInteger();
        var released = new AtomicInteger();
        var sync =
                new StereoSynchronizer<Long>(new StereoSyncConfig(MS, 16), f -> released.incrementAndGet());
        // Right camera never delivers.
        var cap =
                new StereoCapture<Long>(
                        camera(0, 10, made), Optional::empty, sync, p -> fail("no pairs expected"));
        cap.start();
        long deadline = System.currentTimeMillis() + 5000;
        while (made.get() < 10 && System.currentTimeMillis() < deadline) Thread.sleep(5);
        cap.close();
        assertEquals(10, made.get());
        assertEquals(10, released.get(), "all ten left frames released (queued, then flushed)");
        assertEquals(0, sync.pending(StereoSide.LEFT));
    }
}
