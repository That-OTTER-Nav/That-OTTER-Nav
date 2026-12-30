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

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.configuration.ConfigManager;
import org.photonvision.common.util.TestUtils;
import org.photonvision.vision.apriltag.AprilTagDetectorType;
import org.photonvision.vision.apriltag.AprilTagFamily;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.camera.QuirkyCamera;
import org.photonvision.vision.frame.provider.FileFrameProvider;
import org.photonvision.vision.pipeline.AprilTagPipeline;
import org.photonvision.vision.pipeline.result.CVPipelineResult;
import org.photonvision.vision.target.TargetModel;

/**
 * Golden-output regression tests for the AprilTag pipeline: corners, per-tag pose (best and
 * alternate), ambiguity, and the multi-tag field-to-camera pose.
 *
 * <p>Goldens live in {@code test-resources/golden/apriltag/}. Regenerate with {@code ./gradlew
 * photon-core:test -PupdateGolden} and review the diff.
 */
public class AprilTagGoldenTest {
    private static final String SUITE = "apriltag";

    /** One golden case: an image plus the camera and pipeline configuration to run it with. */
    record Case(
            String name,
            Path image,
            double fovDegrees,
            CameraCalibrationCoefficients calibration,
            AprilTagFamily family,
            TargetModel targetModel,
            AprilTagFields field) {
        @Override
        public String toString() {
            return name;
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
        // The multi-tag pipe reads the field layout from global config.
        ConfigManager.getInstance().getConfig().setApriltagFieldLayout(savedLayout);
    }

    static Stream<Case> cases() throws IOException {
        List<Case> cases = new ArrayList<>();

        // Single tags: the same inputs as the existing AprilTagTest, now checked tightly.
        cases.add(
                new Case(
                        "tag1_640_480_36h11",
                        TestUtils.getApriltagImagePath(TestUtils.ApriltagTestImages.kTag1_640_480, false),
                        TestUtils.WPI2020Image.FOV,
                        TestUtils.get2020LifeCamCoeffs(false),
                        AprilTagFamily.kTag36h11,
                        TargetModel.kAprilTag6p5in_36h11,
                        null));
        cases.add(
                new Case(
                        "tag_corner_1280_16h5",
                        TestUtils.getApriltagImagePath(TestUtils.ApriltagTestImages.kTag_corner_1280, false),
                        TestUtils.WPI2020Image.FOV,
                        TestUtils.getCoeffs(TestUtils.LIMELIGHT_480P_CAL_FILE, false),
                        AprilTagFamily.kTag16h5,
                        TargetModel.kAprilTag6p5in_36h11, // pipeline default, as in AprilTagTest
                        null));

        // 2024 field photos (LifeCam, 1280x720): many show several tags, so these exercise multi-tag
        // PnP against the 2024 Crescendo field layout.
        Path dir2024 = TestUtils.getTestImagesPath(false).resolve("2024");
        try (Stream<Path> files = Files.list(dir2024)) {
            files
                    .filter(f -> f.getFileName().toString().endsWith(".jpg"))
                    .sorted()
                    .forEach(
                            f ->
                                    cases.add(
                                            new Case(
                                                    "2024_" + f.getFileName().toString().replace(".jpg", ""),
                                                    f,
                                                    TestUtils.WPI2024Images.FOV,
                                                    TestUtils.getCoeffs(TestUtils.LIFECAM_1280P_CAL_FILE, false),
                                                    AprilTagFamily.kTag36h11,
                                                    TargetModel.kAprilTag6p5in_36h11,
                                                    AprilTagFields.k2024Crescendo)));
        }
        return cases.stream();
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("cases")
    public void matchesGolden(Case c) {
        if (c.field() != null) {
            ConfigManager.getInstance()
                    .getConfig()
                    .setApriltagFieldLayout(AprilTagFieldLayout.loadField(c.field()));
        }

        var pipeline = new AprilTagPipeline();
        var settings = pipeline.getSettings();
        settings.solvePNPEnabled = true;
        settings.tagFamily = c.family();
        // The goldens are upstream PhotonVision's, so its detector
        settings.detector = AprilTagDetectorType.kAprilTagLibrary;
        settings.targetModel = c.targetModel();
        settings.doMultiTarget = c.field() != null;

        var frameProvider = new FileFrameProvider(c.image(), c.fovDegrees(), c.calibration());
        frameProvider.requestFrameThresholdType(pipeline.getThresholdType());

        CVPipelineResult result = pipeline.run(frameProvider.get(), QuirkyCamera.DefaultCamera);
        try {
            GoldenFiles.assertMatches(
                    GoldenFiles.goldenDir(SUITE).resolve(c.name() + ".json"),
                    GoldenSnapshot.of(result),
                    GoldenFiles.Tolerances.DEFAULT);
        } finally {
            result.release();
        }
    }

    /** Guards against the multi-tag path silently going untested if the images or layout change. */
    @Test
    public void multiTagIsExercised() throws IOException {
        if (GoldenFiles.updateMode()) return;
        long withMultiTag;
        try (Stream<Path> files = Files.list(GoldenFiles.goldenDir(SUITE))) {
            withMultiTag =
                    files
                            .filter(f -> f.getFileName().toString().startsWith("2024_"))
                            .filter(f -> !GoldenFiles.isArchVariant(f))
                            .filter(
                                    f -> {
                                        try {
                                            return !Files.readString(f).contains("\"multiTag\" : null");
                                        } catch (IOException e) {
                                            throw new RuntimeException(e);
                                        }
                                    })
                            .count();
        }
        assertTrue(
                withMultiTag >= 3,
                "expected at least 3 golden cases with a multi-tag result, got " + withMultiTag);
    }
}
