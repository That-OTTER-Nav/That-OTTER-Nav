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

package org.photonvision.vision.processes;

import java.util.function.Consumer;
import org.photonvision.common.hardware.compute.ComputeManager;
import org.photonvision.common.hardware.compute.ThreadRole;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameProvider;

/**
 * Takes a camera's frames on a thread of its own, so that whoever sees every frame (stereo VIO)
 * gets them at the camera's rate, however long the pipeline takes for one. The pipeline gets the
 * newest frame each time it asks; those in between are dropped.
 */
final class FrameCapture implements AutoCloseable {
    private final FrameProvider source;
    private final Consumer<Frame> everyFrame;
    private final Logger logger;
    private final Thread thread;

    // Guarded by this
    private Frame newest = null;
    private boolean closed = false;
    private long wanted = 0;

    /**
     * @param everyFrame sees each frame before the pipeline can have it, on the capture thread; the
     *     frame is only valid during the call
     */
    FrameCapture(FrameProvider source, Consumer<Frame> everyFrame) {
        this.source = source;
        this.everyFrame = everyFrame;
        logger = new Logger(FrameCapture.class, source.getName(), LogGroup.VisionModule);
        thread = new Thread(this::run, "FrameCapture - " + source.getName());
        thread.setDaemon(true);
        thread.start();
    }

    private void run() {
        ComputeManager.getInstance().applyToCurrentThread(ThreadRole.VISION);
        while (true) {
            long request;
            synchronized (this) {
                if (closed) return;
                request = wanted;
            }
            Frame frame;
            try {
                frame = source.get();
            } catch (Exception e) {
                logger.error("Exception taking a frame", e);
                try {
                    Thread.sleep(100);
                } catch (InterruptedException stop) {
                    return;
                }
                continue;
            }
            try {
                everyFrame.accept(frame);
            } catch (Exception e) {
                logger.error("Exception in the frame listener", e);
            }
            synchronized (this) {
                if (closed || request != wanted) {
                    frame.release();
                    continue;
                }
                if (newest != null) newest.release();
                newest = frame;
                notifyAll();
            }
        }
    }

    /** Waits for a frame that was not returned before. The caller releases it. */
    synchronized Frame take() throws InterruptedException {
        while (newest == null) wait();
        var frame = newest;
        newest = null;
        return frame;
    }

    /** What the source was asked for has changed: {@link #take} returns no frame begun before now. */
    synchronized void discard() {
        wanted++;
        if (newest != null) newest.release();
        newest = null;
    }

    /** Returns when the source is no longer in use. */
    @Override
    public void close() {
        synchronized (this) {
            closed = true;
        }
        boolean interrupted = false;
        while (true) {
            try {
                thread.join();
                break;
            } catch (InterruptedException e) {
                // The source must be free before anyone releases it
                interrupted = true;
            }
        }
        discard();
        if (interrupted) Thread.currentThread().interrupt();
    }
}
