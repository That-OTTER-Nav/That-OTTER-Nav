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

import java.util.ArrayDeque;
import java.util.Arrays;

/**
 * Which share of the IMU's readings is missing, and the longest time without one, over the last ten
 * seconds. It goes by the readings' times: readings that robot code never sent leave no other
 * trace. Thread-safe.
 */
class ImuGaps {
    private static final long WINDOW_NANOS = 10_000_000_000L;

    /** Longer than this, the readings have stopped: another matter, and VIO starts over. */
    private static final long STOPPED_NANOS = 500_000_000L;

    /** Fewer say little. */
    private static final int MIN_READINGS = 100;

    /**
     * @param missing the share of the readings, 0 to 1
     * @param longestMs between two readings
     */
    record Gaps(double missing, double longestMs) {}

    private final ArrayDeque<Long> times = new ArrayDeque<>();

    synchronized void add(long[] timesNanos) {
        for (long t : timesNanos) {
            if (!times.isEmpty()) {
                long step = t - times.peekLast();
                if (step <= 0) continue;
                if (step > STOPPED_NANOS) times.clear();
            }
            times.add(t);
        }
        while (!times.isEmpty() && times.peekLast() - times.peekFirst() > WINDOW_NANOS) times.poll();
    }

    /** Null while there are too few readings to tell. */
    synchronized Gaps get() {
        if (times.size() < MIN_READINGS) return null;
        var steps = new long[times.size() - 1];
        int n = 0;
        long last = times.peekFirst();
        for (long t : times) {
            if (t != last) steps[n++] = t - last;
            last = t;
        }
        Arrays.sort(steps);
        // The IMU's own period: gaps make steps longer, and up to three in four may be gaps. The
        // shortest step would be too short where the times are those of reading the IMU, which vary.
        double period = steps[n / 4];
        double expected = (times.peekLast() - times.peekFirst()) / period;
        return new Gaps(Math.max(0, 1 - n / expected), steps[n - 1] * 1e-6);
    }

    synchronized void clear() {
        times.clear();
    }
}
