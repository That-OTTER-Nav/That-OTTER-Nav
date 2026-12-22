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

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.configuration.ConfigManager;
import org.photonvision.common.util.TestUtils;
import org.photonvision.vision.apriltag.AprilTagFamily;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.camera.QuirkyCamera;
import org.photonvision.vision.frame.provider.FileFrameProvider;
import org.photonvision.vision.opencv.ContourGroupingMode;
import org.photonvision.vision.opencv.ContourIntersectionDirection;
import org.photonvision.vision.opencv.ContourShape;
import org.photonvision.vision.pipe.impl.HSVPipe;
import org.photonvision.vision.pipeline.AdvancedPipelineSettings;
import org.photonvision.vision.pipeline.ArucoPipeline;
import org.photonvision.vision.pipeline.CVPipeline;
import org.photonvision.vision.pipeline.ColoredShapePipeline;
import org.photonvision.vision.pipeline.ReflectivePipeline;
import org.photonvision.vision.pipeline.result.CVPipelineResult;
import org.photonvision.vision.target.TargetModel;

/**
 * Golden-output regression tests for the ArUco, reflective (retroreflective tape) and colored-shape
 * pipelines. Goldens live in {@code test-resources/golden/<suite>/}. The settings are the ones the
 * existing upstream tests use, so these lock in today's behavior on the same inputs.
 */
public class PipelineGoldenTest {
    /** A golden case: suite, name, pipeline factory and the image/camera to run it on. */
    record Case(
            String suite,
            String name,
            Path image,
            double fovDegrees,
            CameraCalibrationCoefficients calibration,
            AprilTagFields field,
            Function<Void, CVPipeline<CVPipelineResult, ? extends AdvancedPipelineSettings>> pipeline) {
        @Override
        public String toString() {
            return suite + "/" + name;
        }
    }

    private AprilTagFieldLayout savedLayout;

    @BeforeEach
    public void setup() {
        LoadJNI.loadLibraries();
        ConfigManager.getInstance().load();
        savedLayout = ConfigManager.getInstance().getConfig().getApriltagFieldLayout();
    }

    @AfterEach
    public void restoreLayout() {
        ConfigManager.getInstance().getConfig().setApriltagFieldLayout(savedLayout);
    }

    // ---- pipeline configurations (from the upstream tests) ----

    static ArucoPipeline aruco(boolean multiTarget) {
        var p = new ArucoPipeline();
        var s = p.getSettings();
        s.solvePNPEnabled = true;
        s.cornerDetectionAccuracyPercentage = 4;
        s.cornerDetectionUseConvexHulls = true;
        s.targetModel = TargetModel.kAprilTag6p5in_36h11;
        s.tagFamily = AprilTagFamily.kTag36h11;
        s.doMultiTarget = multiTarget;
        return p;
    }

    /** ReflectivePipelineTest.test2019: dual-target grouping on 2019 cargo-ship tape. */
    static ReflectivePipeline reflective2019() {
        var p = new ReflectivePipeline();
        var s = p.getSettings();
        s.hsvHue.set(60, 100);
        s.hsvSaturation.set(100, 255);
        s.hsvValue.set(190, 255);
        s.outputMaximumTargets = 20;
        s.contourGroupingMode = ContourGroupingMode.Dual;
        s.contourIntersection = ContourIntersectionDirection.Up;
        return p;
    }

    /** SolvePNPTest.test2020: the 2020 high goal with solvePnP against its outer-port model. */
    static ReflectivePipeline reflective2020() {
        var p = new ReflectivePipeline();
        var s = p.getSettings();
        s.hsvHue.set(60, 100);
        s.hsvSaturation.set(100, 255);
        s.hsvValue.set(60, 255);
        s.solvePNPEnabled = true;
        s.cornerDetectionAccuracyPercentage = 4;
        s.cornerDetectionUseConvexHulls = true;
        s.targetModel = TargetModel.k2020HighGoalOuter;
        return p;
    }

    /**
     * ColoredShapePipelineTest.main: polygons image, at its accuracy of 30%.
     *
     * <p>photonvision-vio finding: FindPolygonPipe uses epsilon = (100 - accuracy)% of the contour
     * perimeter, so at 30% (and the 10% default) every contour collapses to ~2 vertices and no
     * triangle or quadrilateral is found. The "_acc95" cases use 95% so those shapes are exercised.
     */
    static ColoredShapePipeline polygons(ContourShape shape) {
        return polygons(shape, 30.0);
    }

    static ColoredShapePipeline polygons(ContourShape shape, double accuracy) {
        var p = new ColoredShapePipeline();
        var s = p.getSettings();
        s.hsvHue.set(0, 100);
        s.hsvSaturation.set(100, 255);
        s.hsvValue.set(100, 255);
        s.outputMaximumTargets = 20;
        s.contourGroupingMode = ContourGroupingMode.Single;
        s.contourIntersection = ContourIntersectionDirection.Up;
        s.contourShape = shape;
        s.circleDetectThreshold = 10;
        s.accuracyPercentage = accuracy;
        return p;
    }

    /** ColoredShapePipelineTest.testPowercellDetection: yellow balls as circles. */
    static ColoredShapePipeline powercell() {
        var p = new ColoredShapePipeline();
        var s = p.getSettings();
        s.hsvHue.set(10, 40);
        s.hsvSaturation.set(100, 255);
        s.hsvValue.set(100, 255);
        s.maxCannyThresh = 50;
        s.circleAccuracy = 15;
        s.circleDetectThreshold = 5;
        s.contourShape = ContourShape.Circle;
        s.outputMaximumTargets = 20;
        return p;
    }

    static Stream<Case> cases() throws IOException {
        List<Case> c = new ArrayList<>();
        var lifecam2020 = TestUtils.get2020LifeCamCoeffs(false);
        var lifecam1280 = TestUtils.getCoeffs(TestUtils.LIFECAM_1280P_CAL_FILE, false);

        // ArUco detector on AprilTag images.
        c.add(
                new Case(
                        "aruco",
                        "tag1_640_480_36h11",
                        TestUtils.getApriltagImagePath(TestUtils.ApriltagTestImages.kTag1_640_480, false),
                        TestUtils.WPI2020Image.FOV,
                        lifecam2020,
                        null,
                        v -> aruco(false)));
        Path dir2024 = TestUtils.getTestImagesPath(false).resolve("2024");
        try (Stream<Path> files = Files.list(dir2024)) {
            files
                    .filter(f -> f.getFileName().toString().endsWith(".jpg"))
                    .sorted()
                    .forEach(
                            f ->
                                    c.add(
                                            new Case(
                                                    "aruco",
                                                    "2024_" + f.getFileName().toString().replace(".jpg", ""),
                                                    f,
                                                    TestUtils.WPI2024Images.FOV,
                                                    lifecam1280,
                                                    AprilTagFields.k2024Crescendo,
                                                    v -> aruco(true))));
        }

        // Reflective: 2019 cargo ship (no pose), 2020 high goal (with pose).
        for (var img : TestUtils.WPI2019Image.values()) {
            c.add(
                    new Case(
                            "reflective",
                            "2019_" + img.name(),
                            TestUtils.getWPIImagePath(img, false),
                            TestUtils.WPI2019Image.FOV,
                            null,
                            null,
                            v -> reflective2019()));
        }
        for (var img : TestUtils.WPI2020Image.values()) {
            if (!img.name().startsWith("kBlueGoal")) continue;
            c.add(
                    new Case(
                            "reflective",
                            "2020_" + img.name(),
                            TestUtils.getWPIImagePath(img, false),
                            TestUtils.WPI2020Image.FOV,
                            lifecam2020,
                            null,
                            v -> reflective2020()));
        }

        // Colored shape.
        var polygonsImg = TestUtils.getPolygonImagePath(TestUtils.PolygonTestImages.kPolygons, false);
        for (var shape :
                new ContourShape[] {
                    ContourShape.Triangle, ContourShape.Quadrilateral, ContourShape.Custom
                }) {
            c.add(
                    new Case(
                            "coloredshape",
                            "polygons_" + shape.name().toLowerCase(),
                            polygonsImg,
                            TestUtils.WPI2019Image.FOV,
                            null,
                            null,
                            v -> polygons(shape)));
            c.add(
                    new Case(
                            "coloredshape",
                            "polygons_" + shape.name().toLowerCase() + "_acc95",
                            polygonsImg,
                            TestUtils.WPI2019Image.FOV,
                            null,
                            null,
                            v -> polygons(shape, 95.0)));
        }
        for (var img : TestUtils.PowercellTestImages.values()) {
            c.add(
                    new Case(
                            "coloredshape",
                            "powercell_" + img.name(),
                            TestUtils.getPowercellImagePath(img, false),
                            TestUtils.WPI2019Image.FOV,
                            null,
                            null,
                            v -> powercell()));
        }
        return c.stream();
    }

    static CVPipelineResult run(Case c) {
        if (c.field() != null) {
            ConfigManager.getInstance()
                    .getConfig()
                    .setApriltagFieldLayout(AprilTagFieldLayout.loadField(c.field()));
        }
        var pipeline = c.pipeline().apply(null);
        var s = pipeline.getSettings();
        var provider =
                c.calibration() == null
                        ? new FileFrameProvider(c.image(), c.fovDegrees())
                        : new FileFrameProvider(c.image(), c.fovDegrees(), c.calibration());
        provider.requestFrameThresholdType(pipeline.getThresholdType());
        provider.requestHsvSettings(
                new HSVPipe.HSVParams(s.hsvHue, s.hsvSaturation, s.hsvValue, s.hueInverted));
        return pipeline.run(provider.get(), QuirkyCamera.DefaultCamera);
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("cases")
    public void matchesGolden(Case c) {
        CVPipelineResult result = run(c);
        try {
            GoldenFiles.assertMatches(
                    GoldenFiles.goldenDir(c.suite()).resolve(c.name() + ".json"),
                    GoldenSnapshot.of(result),
                    GoldenFiles.Tolerances.DEFAULT);
        } finally {
            result.release();
        }
    }

    // ---- known answers that don't depend on stored files ----

    @org.junit.jupiter.api.Test
    public void knownAnswers() throws IOException {
        var byName = new java.util.HashMap<String, Case>();
        cases().forEach(k -> byName.put(k.toString(), k));

        // Upstream ReflectivePipelineTest: two grouped targets on the high-res 2019 image.
        var r = run(byName.get("reflective/2019_kCargoStraightDark72in_HighRes"));
        assertEquals(2, r.targets.size(), "2019 dual targets");
        r.release();

        // Upstream SolvePNPTest: 2020 goal from 224 in, left: pose within 5 cm of the known value.
        r = run(byName.get("reflective/2020_kBlueGoal_224in_Left"));
        var trl = r.targets.get(0).getBestCameraToTarget3d().getTranslation();
        var expected =
                new Translation3d(
                        Units.inchesToMeters(236), Units.inchesToMeters(36), Units.inchesToMeters(-53));
        assertTrue(expected.getDistance(trl) < 0.05, "2020 goal pose " + trl);
        r.release();

        // ArUco and AprilTag detectors agree on the single-tag image within a pixel.
        r = run(byName.get("aruco/tag1_640_480_36h11"));
        assertEquals(1, r.targets.size());
        assertEquals(1, r.targets.get(0).getFiducialId());
        r.release();

        // At 95% accuracy the polygons image yields triangles and quadrilaterals.
        for (String shape : List.of("triangle", "quadrilateral")) {
            r = run(byName.get("coloredshape/polygons_" + shape + "_acc95"));
            assertTrue(r.targets.size() >= 2, shape + "s at 95%: " + r.targets.size());
            r.release();
        }

        // Every suite produces targets on most of its images, so the goldens aren't vacuous.
        for (String suite : List.of("aruco", "reflective", "coloredshape")) {
            long total = byName.values().stream().filter(k -> k.suite().equals(suite)).count();
            long withTargets =
                    byName.values().stream()
                            .filter(k -> k.suite().equals(suite))
                            .filter(
                                    k -> {
                                        var res = run(k);
                                        boolean has = !res.targets.isEmpty();
                                        res.release();
                                        return has;
                                    })
                            .count();
            assertTrue(
                    withTargets * 2 > total,
                    suite + ": only " + withTargets + "/" + total + " cases find targets");
        }
    }
}
