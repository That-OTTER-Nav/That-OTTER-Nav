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

package org.photonvision.vision.pipeline.golden;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.opencv.core.Rect2d;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.configuration.ConfigManager;
import org.photonvision.common.configuration.FakeModelRegistry;
import org.photonvision.common.configuration.FakeModelRegistry.FakeModel;
import org.photonvision.common.util.TestUtils;
import org.photonvision.common.util.numbers.DoubleCouple;
import org.photonvision.vision.camera.QuirkyCamera;
import org.photonvision.vision.frame.provider.FileFrameProvider;
import org.photonvision.vision.pipe.impl.NeuralNetworkPipeResult;
import org.photonvision.vision.pipeline.ObjectDetectionPipeline;
import org.photonvision.vision.pipeline.result.CVPipelineResult;
import org.photonvision.vision.target.TrackedTarget;

/**
 * Object-detection post-processing on x86 with a scripted detector (no NPU): threshold
 * pass-through, area and aspect-ratio filtering, largest-first sorting, the target cap, class IDs
 * and confidences, and yaw/pitch from box centers.
 */
public class ObjectDetectionMockTest {
    private static final int W = 640, H = 480;
    private static final double FOV = TestUtils.WPI2020Image.FOV;
    private FakeModel model;

    @BeforeEach
    public void setup() {
        LoadJNI.loadLibraries();
        ConfigManager.getInstance().load();
        model = new FakeModel(List.of("note", "robot", "algae"));
        FakeModelRegistry.install(model);
    }

    @AfterEach
    public void teardown() {
        FakeModelRegistry.uninstall();
    }

    private static NeuralNetworkPipeResult box(
            double cx, double cy, double w, double h, int cls, double conf) {
        return new NeuralNetworkPipeResult(new Rect2d(cx - w / 2, cy - h / 2, w, h), cls, conf);
    }

    private CVPipelineResult run(ObjectDetectionPipeline pipeline) {
        // Any 640x480 image: the fake detector ignores pixels. No calibration: yaw/pitch use the FOV.
        var provider =
                new FileFrameProvider(
                        TestUtils.getApriltagImagePath(TestUtils.ApriltagTestImages.kTag1_640_480, false), FOV);
        provider.requestFrameThresholdType(pipeline.getThresholdType());
        return pipeline.run(provider.get(), QuirkyCamera.DefaultCamera);
    }

    /** A centered large box, a medium box right of and above center, and a tiny box. */
    private List<NeuralNetworkPipeResult> scene() {
        return List.of(
                box(400, 200, 80, 60, 1, 0.81), // medium: 1.5625% of the image
                box(320, 240, 160, 120, 0, 0.95), // large, dead center: 6.25%
                box(100, 400, 8, 6, 2, 0.70)); // tiny: 0.015625%
    }

    @Test
    public void thresholdsArePassedToTheDetector() {
        var p = new ObjectDetectionPipeline();
        p.getSettings().confidence = 0.62;
        p.getSettings().nms = 0.33;
        model.detections = scene();
        run(p).release();
        assertTrue(model.detectCalls > 0, "detector was not called");
        assertEquals(0.33, model.lastNmsThresh, 1e-12, "NMS threshold");
        assertEquals(0.62, model.lastBoxThresh, 1e-12, "confidence (box) threshold");
    }

    @Test
    public void filtersSortsAndComputesTargets() {
        var p = new ObjectDetectionPipeline();
        p.getSettings().contourArea = new DoubleCouple(0.1, 100.0); // drops the tiny box
        model.detections = scene();
        var r = run(p);
        try {
            assertEquals(List.of("note", "robot", "algae"), r.objectDetectionClassNames);
            assertEquals(2, r.targets.size(), "tiny box filtered by area");
            TrackedTarget big = r.targets.get(0), medium = r.targets.get(1);

            // Largest first, with class and confidence carried through.
            assertEquals(0, big.getClassID());
            assertEquals(0.95, big.getConfidence(), 1e-9);
            assertEquals(1, medium.getClassID());
            assertEquals(0.81, medium.getConfidence(), 1e-9);
            assertEquals(6.25, big.getArea(), 1e-6);
            assertEquals(1.5625, medium.getArea(), 1e-6);

            // Yaw/pitch from the box center through the FOV-derived focal length.
            // Without calibration the optical center is the pixel-center convention (W/2 - 0.5),
            // so a box centered at (320, 240) is half a pixel right of and below it.
            var props = r.inputAndOutputFrame.frameStaticProperties;
            assertEquals(W / 2.0 - 0.5, props.centerX, 1e-12);
            assertEquals(H / 2.0 - 0.5, props.centerY, 1e-12);
            double f = props.horizontalFocalLength;
            double fy = props.verticalFocalLength;
            double bigYaw = Math.atan((320 - props.centerX) / f);
            assertEquals(Math.toDegrees(bigYaw), big.getYaw(), 1e-6, "centered box yaw");
            assertEquals(
                    Math.toDegrees(Math.atan((props.centerY - 240) / (fy / Math.cos(bigYaw)))),
                    big.getPitch(),
                    1e-6,
                    "centered box pitch");
            assertTrue(Math.abs(big.getYaw()) < 0.1 && Math.abs(big.getPitch()) < 0.1, "near zero");
            double yaw = Math.atan((400 - props.centerX) / f);
            assertEquals(Math.toDegrees(yaw), medium.getYaw(), 1e-6, "right of center is positive yaw");
            double pitch = Math.atan((props.centerY - 200) / (fy / Math.cos(yaw)));
            assertEquals(
                    Math.toDegrees(pitch), medium.getPitch(), 1e-6, "above center is positive pitch");

            GoldenFiles.assertMatches(
                    GoldenFiles.goldenDir("objectdetection").resolve("scene.json"),
                    GoldenSnapshot.of(r),
                    GoldenFiles.Tolerances.DEFAULT);
        } finally {
            r.release();
        }
    }

    @Test
    public void targetCapKeepsTheLargest() {
        var p = new ObjectDetectionPipeline();
        p.getSettings().outputMaximumTargets = 1;
        model.detections = scene();
        var r = run(p);
        assertEquals(1, r.targets.size());
        assertEquals(0, r.targets.get(0).getClassID(), "largest box kept");
        r.release();
    }

    @Test
    public void aspectRatioFilter() {
        var p = new ObjectDetectionPipeline();
        p.getSettings().contourRatio = new DoubleCouple(0.0, 5.0);
        model.detections =
                List.of(box(320, 240, 100, 100, 0, 0.9), box(320, 100, 300, 20, 1, 0.9)); // ratio 1 and 15
        var r = run(p);
        assertEquals(1, r.targets.size(), "15:1 box filtered");
        assertEquals(0, r.targets.get(0).getClassID());
        r.release();
    }

    @Test
    public void noDetectionsGivesNoTargets() {
        var p = new ObjectDetectionPipeline();
        model.detections = List.of();
        var r = run(p);
        assertEquals(0, r.targets.size());
        assertTrue(!r.hasTargets());
        r.release();
    }
}
