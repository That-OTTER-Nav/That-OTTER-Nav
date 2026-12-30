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

import static org.junit.jupiter.api.Assertions.*;

import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.RepeatedTest;
import org.junit.jupiter.api.Test;
import org.photonvision.common.LoadJNI;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameProvider;
import org.photonvision.vision.frame.FrameThresholdType;
import org.photonvision.vision.opencv.CVMat;
import org.photonvision.vision.opencv.ImageRotationMode;
import org.photonvision.vision.pipe.impl.HSVPipe;

public class FrameCaptureTest {
    @BeforeAll
    static void load() {
        LoadJNI.loadLibraries();
    }

    /** A camera with a frame every 5 ms. */
    private static class Camera extends FrameProvider {
        final AtomicInteger begun = new AtomicInteger();
        final AtomicInteger taken = new AtomicInteger();
        volatile boolean failing = false;

        @Override
        public Frame get() {
            begun.incrementAndGet();
            try {
                Thread.sleep(5);
            } catch (InterruptedException e) {
                throw new IllegalStateException(e);
            }
            if (failing) {
                failing = false;
                throw new IllegalStateException("unplugged");
            }
            int n = taken.incrementAndGet();
            return new Frame(n, new CVMat(), new CVMat(), FrameThresholdType.NONE, n, null);
        }

        @Override
        public String getName() {
            return "test";
        }

        @Override
        public void release() {}

        @Override
        public boolean isConnected() {
            return true;
        }

        @Override
        public boolean checkCameraConnected() {
            return true;
        }

        @Override
        public void requestFrameThresholdType(FrameThresholdType type) {}

        @Override
        public void requestFrameRotation(ImageRotationMode rotationMode) {}

        @Override
        public void requestFrameCopies(boolean copyInput, boolean copyOutput) {}

        @Override
        public void requestBlockForFrames(boolean blockForFrames) {}

        @Override
        public void requestHsvSettings(HSVPipe.HSVParams params) {}
    }

    @Test
    void aSlowPipelineDoesNotHoldUpTheCamera() throws InterruptedException {
        var camera = new Camera();
        var seen = new AtomicInteger();
        try (var capture = new FrameCapture(camera, f -> seen.incrementAndGet())) {
            long last = 0;
            for (int i = 0; i < 5; i++) {
                Thread.sleep(80);
                int newest = seen.get();
                var frame = capture.take();
                assertTrue(frame.sequenceID >= newest, "the newest one");
                assertTrue(frame.sequenceID > last + 3, "with others dropped in between");
                last = frame.sequenceID;
                frame.release();
            }
            assertTrue(seen.get() >= last, "the listener saw them all");
        }
        // The camera may be released now
        int taken = camera.taken.get();
        Thread.sleep(30);
        assertEquals(taken, camera.taken.get());
        assertEquals(taken, seen.get());
    }

    @RepeatedTest(20)
    void discardsWhatWasBegunBefore() throws InterruptedException {
        var camera = new Camera();
        try (var capture = new FrameCapture(camera, f -> {})) {
            capture.take().release();
            Thread.sleep(30);
            int begun = camera.begun.get();
            capture.discard();
            assertTrue(capture.take().sequenceID > begun);
        }
    }

    @Test
    void anErrorIsNotTheEnd() throws InterruptedException {
        var camera = new Camera();
        try (var capture =
                new FrameCapture(
                        camera,
                        f -> {
                            throw new IllegalStateException("the listener's");
                        })) {
            camera.failing = true;
            for (int i = 0; i < 3; i++) capture.take().release();
            assertFalse(camera.failing);
        }
    }
}
