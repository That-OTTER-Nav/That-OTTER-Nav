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

import java.util.ArrayDeque;

/**
 * Maps timestamps from a camera's own clock (e.g. sensor hardware timestamps) onto the host's
 * monotonic clock.
 *
 * <p>Each observation pairs the device timestamp of a frame with the host time it arrived. Arrival
 * = capture + offset + latency, with latency >= 0 and jittery, so the offset is estimated as the
 * minimum of (host - device) over a sliding window of recent frames. The window lets the estimate
 * follow slow drift between the clocks. The mapped time is never later than the arrival time.
 */
public class ClockDomainMapper {
    private final int window;
    private final ArrayDeque<Long> offsets = new ArrayDeque<>();
    private final ArrayDeque<Long> minQueue =
            new ArrayDeque<>(); // monotonic deque for the window min

    public ClockDomainMapper(int window) {
        if (window < 1) throw new IllegalArgumentException("window must be >= 1");
        this.window = window;
    }

    /** Records a frame: its device timestamp and the host time it arrived. */
    public synchronized void observe(long deviceNanos, long hostArrivalNanos) {
        long off = hostArrivalNanos - deviceNanos;
        offsets.addLast(off);
        while (!minQueue.isEmpty() && minQueue.peekLast() > off) minQueue.pollLast();
        minQueue.addLast(off);
        if (offsets.size() > window) {
            long removed = offsets.pollFirst();
            if (!minQueue.isEmpty() && minQueue.peekFirst() == removed) minQueue.pollFirst();
        }
    }

    public synchronized boolean hasEstimate() {
        return !offsets.isEmpty();
    }

    /** host = device + offset. Throws if nothing has been observed. */
    public synchronized long offsetNanos() {
        if (minQueue.isEmpty()) throw new IllegalStateException("no observations yet");
        return minQueue.peekFirst();
    }

    public long toHost(long deviceNanos) {
        return deviceNanos + offsetNanos();
    }
}
