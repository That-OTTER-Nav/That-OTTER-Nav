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

import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.photonvision.common.hardware.compute.ComputeManager;
import org.photonvision.common.hardware.compute.ThreadRole;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameProvider;

/**
 * Runs one capture thread per camera and feeds a {@link StereoSynchronizer}; matched pairs go to
 * the consumer. A grabber returns empty when no frame is available (timeout or disconnect). Real
 * cameras ({@link #fromProvider}) and replay use the same path.
 */
public class StereoCapture<T> implements AutoCloseable {
    private static final Logger logger = new Logger(StereoCapture.class, LogGroup.Camera);

    private final StereoSynchronizer<T> sync;
    private final Consumer<StereoPair<T>> consumer;
    private final AtomicBoolean running = new AtomicBoolean();
    private final Thread leftThread, rightThread;

    public StereoCapture(
            Supplier<Optional<TimestampedFrame<T>>> leftGrabber,
            Supplier<Optional<TimestampedFrame<T>>> rightGrabber,
            StereoSynchronizer<T> sync,
            Consumer<StereoPair<T>> consumer) {
        this.sync = sync;
        this.consumer = consumer;
        this.leftThread = new Thread(() -> loop(StereoSide.LEFT, leftGrabber), "StereoCapture-left");
        this.rightThread =
                new Thread(() -> loop(StereoSide.RIGHT, rightGrabber), "StereoCapture-right");
        leftThread.setDaemon(true);
        rightThread.setDaemon(true);
    }

    /** Wraps a PhotonVision FrameProvider; frames carry their capture timestamp and sequence ID. */
    public static Supplier<Optional<TimestampedFrame<Frame>>> fromProvider(FrameProvider provider) {
        return () -> {
            Frame f = provider.get();
            if (f == null || f.timestampNanos <= 0) return Optional.empty();
            return Optional.of(new TimestampedFrame<>(f, f.timestampNanos, f.sequenceID));
        };
    }

    public void start() {
        if (running.compareAndSet(false, true)) {
            leftThread.start();
            rightThread.start();
        }
    }

    private void loop(StereoSide side, Supplier<Optional<TimestampedFrame<T>>> grabber) {
        ComputeManager.getInstance().applyToCurrentThread(ThreadRole.VISION);
        while (running.get() && !Thread.currentThread().isInterrupted()) {
            Optional<TimestampedFrame<T>> f;
            try {
                f = grabber.get();
            } catch (RuntimeException e) {
                logger.error("Stereo " + side + " capture failed", e);
                continue;
            }
            if (f.isEmpty()) continue;
            for (var pair : sync.offer(side, f.get())) {
                try {
                    consumer.accept(pair);
                } catch (RuntimeException e) {
                    logger.error("Stereo pair consumer failed", e);
                }
            }
        }
    }

    public StereoSynchronizer<T> synchronizer() {
        return sync;
    }

    /** Stops both threads, waits for them, and drops any unmatched frames. */
    @Override
    public void close() throws InterruptedException {
        running.set(false);
        leftThread.interrupt();
        rightThread.interrupt();
        if (leftThread.isAlive()) leftThread.join(2000);
        if (rightThread.isAlive()) rightThread.join(2000);
        sync.flush();
    }
}
