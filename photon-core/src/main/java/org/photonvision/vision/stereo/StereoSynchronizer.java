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
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

/**
 * Pairs frames from two cameras by capture time. Thread-safe: each camera's capture thread calls
 * {@link #offer}.
 *
 * <p>Each side's frames must arrive in capture order; a frame older than the last one seen on its
 * side is dropped and counted as out of order. A frame is paired with the other side's frame
 * closest in time if they are within the tolerance. A frame that can no longer be paired (the other
 * side has moved past it by more than the tolerance) is dropped. If one camera stalls, the other's
 * queue is capped at {@code maxQueue} by dropping its oldest frames. Dropped frames are passed to
 * the drop listener so their buffers can be released.
 */
public class StereoSynchronizer<T> {
    private final StereoSyncConfig config;
    private final ArrayDeque<TimestampedFrame<T>> left = new ArrayDeque<>();
    private final ArrayDeque<TimestampedFrame<T>> right = new ArrayDeque<>();
    private final Consumer<TimestampedFrame<T>> onDrop;
    private long lastLeft = Long.MIN_VALUE, lastRight = Long.MIN_VALUE;
    private long pairs, droppedLeft, droppedRight, oooLeft, oooRight, maxAbsSkew;
    private double sumAbsSkew, sumSqSkew;

    public StereoSynchronizer(StereoSyncConfig config) {
        this(config, f -> {});
    }

    public StereoSynchronizer(StereoSyncConfig config, Consumer<TimestampedFrame<T>> onDrop) {
        this.config = config;
        this.onDrop = onDrop;
    }

    public StereoSyncConfig config() {
        return config;
    }

    /** Adds a frame and returns any pairs it completes, oldest first. */
    public synchronized List<StereoPair<T>> offer(StereoSide side, TimestampedFrame<T> frame) {
        var queue = side == StereoSide.LEFT ? left : right;
        long last = side == StereoSide.LEFT ? lastLeft : lastRight;
        if (frame.captureNanos() <= last) {
            if (side == StereoSide.LEFT) oooLeft++;
            else oooRight++;
            drop(side, frame);
            return List.of();
        }
        if (side == StereoSide.LEFT) lastLeft = frame.captureNanos();
        else lastRight = frame.captureNanos();
        queue.addLast(frame);

        var out = new ArrayList<StereoPair<T>>();
        match(out);
        while (left.size() > config.maxQueue()) drop(StereoSide.LEFT, left.pollFirst());
        while (right.size() > config.maxQueue()) drop(StereoSide.RIGHT, right.pollFirst());
        return out;
    }

    private void match(List<StereoPair<T>> out) {
        long tol = config.toleranceNanos();
        while (!left.isEmpty() && !right.isEmpty()) {
            var l = left.peekFirst();
            var r = right.peekFirst();
            long d = r.captureNanos() - l.captureNanos();
            if (d > tol) { // left is too old for this or any later right frame
                drop(StereoSide.LEFT, left.pollFirst());
                continue;
            }
            if (-d > tol) { // right is too old
                drop(StereoSide.RIGHT, right.pollFirst());
                continue;
            }
            // Within tolerance. If the next frame on either side is a closer match, prefer it.
            var r2 = second(right);
            if (r2 != null && Math.abs(r2.captureNanos() - l.captureNanos()) < Math.abs(d)) {
                drop(StereoSide.RIGHT, right.pollFirst());
                continue;
            }
            var l2 = second(left);
            if (l2 != null && Math.abs(r.captureNanos() - l2.captureNanos()) < Math.abs(d)) {
                drop(StereoSide.LEFT, left.pollFirst());
                continue;
            }
            left.pollFirst();
            right.pollFirst();
            record(d);
            out.add(new StereoPair<>(l, r));
        }
    }

    private static <F> F second(ArrayDeque<F> q) {
        if (q.size() < 2) return null;
        var it = q.iterator();
        it.next();
        return it.next();
    }

    private void record(long skew) {
        long a = Math.abs(skew);
        pairs++;
        maxAbsSkew = Math.max(maxAbsSkew, a);
        sumAbsSkew += a;
        sumSqSkew += (double) skew * skew;
    }

    private void drop(StereoSide side, TimestampedFrame<T> f) {
        if (side == StereoSide.LEFT) droppedLeft++;
        else droppedRight++;
        onDrop.accept(f);
    }

    /** Frames still waiting for a partner, per side. */
    public synchronized int pending(StereoSide side) {
        return side == StereoSide.LEFT ? left.size() : right.size();
    }

    /** Drops everything still waiting (e.g. at shutdown), so buffers are released. */
    public synchronized void flush() {
        while (!left.isEmpty()) drop(StereoSide.LEFT, left.pollFirst());
        while (!right.isEmpty()) drop(StereoSide.RIGHT, right.pollFirst());
    }

    public synchronized StereoSyncStats stats() {
        return new StereoSyncStats(
                pairs,
                droppedLeft,
                droppedRight,
                oooLeft,
                oooRight,
                maxAbsSkew,
                pairs == 0 ? 0 : sumAbsSkew / pairs,
                pairs == 0 ? 0 : Math.sqrt(sumSqSkew / pairs));
    }
}
