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

package org.photonvision.estimation;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.photonvision.estimation.EstimationTestUtil.DIST;
import static org.photonvision.estimation.EstimationTestUtil.K;
import static org.photonvision.estimation.EstimationTestUtil.NO_DIST;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N8;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.opencv.core.Point;

/**
 * Known-answer tests for the single-tag (IPPE square) and multi-point (SQPnP) solvers: project a
 * tag from a known camera pose, solve, and compare with the truth.
 */
public class SolvePnpTest {
    private static final TargetModel TAG = TargetModel.kAprilTag36h11;
    // A tag at the origin facing +X (towards cameras placed at negative X looking +X).
    private static final Pose3d TAG_POSE = new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.PI));

    @BeforeAll
    public static void load() {
        EstimationTestUtil.loadNatives();
    }

    /** Camera poses (field frame) that all see the tag; name, camera pose. */
    static Stream<Arguments> cameraPoses() {
        return Stream.of(
                // 1 cm off-axis: exactly on-axis is degenerate (see exactlyFrontalCenteredTag...).
                Arguments.of("frontal_2m", new Pose3d(-2, 0.01, 0.01, new Rotation3d())),
                Arguments.of("close_0.6m", new Pose3d(-0.6, 0.05, 0.03, new Rotation3d())),
                Arguments.of("far_6m", new Pose3d(-6, 0.4, -0.2, new Rotation3d())),
                Arguments.of(
                        "oblique_45deg_3m",
                        new Pose3d(-2.1, 2.1, 0, new Rotation3d(0, 0, Math.toRadians(-45)))),
                Arguments.of(
                        "below_pitched_up",
                        new Pose3d(-2.5, -0.3, -0.8, new Rotation3d(0, Math.toRadians(-17), 0.05))),
                Arguments.of(
                        "rolled_and_offset",
                        new Pose3d(-3, -0.8, 0.3, new Rotation3d(Math.toRadians(25), 0.05, 0.25))));
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("cameraPoses")
    public void squareRecoversPoseFromCleanCorners(String name, Pose3d cam) {
        for (Matrix<N8, N1> dist : List.of(NO_DIST, DIST)) {
            Point[] pts = EstimationTestUtil.projectTag(cam, TAG_POSE, TAG, dist);
            var result = OpenCVHelp.solvePNP_SQUARE(K, dist, TAG.vertices, pts);
            assertTrue(result.isPresent(), name + ": no solution");
            var r = result.get();
            String label = name + (dist == NO_DIST ? "" : " (distorted)");
            // With distortion, solvePnP's internal undistortion leaves a small residual (see
            // OpenCVHelpTest.undistortInvertsDistortion); near-frontal rotation is most sensitive to it.
            double rotTolDeg = dist == NO_DIST ? 0.02 : 0.1;
            double reprojTolPx = dist == NO_DIST ? 0.01 : 0.05;
            EstimationTestUtil.assertTransformNear(
                    new Transform3d(cam, TAG_POSE),
                    r.best,
                    2e-4 * cam.getTranslation().getNorm(),
                    rotTolDeg,
                    label);
            assertTrue(
                    r.bestReprojErr < reprojTolPx, label + ": best reprojection error " + r.bestReprojErr);
            assertTrue(r.altReprojErr >= r.bestReprojErr, label + ": alt better than best");
            assertTrue(r.ambiguity >= 0 && r.ambiguity <= 1, label + ": ambiguity " + r.ambiguity);
        }
    }

    @Test
    public void squareAlternateSolutionIsTheMirrorAmbiguity() {
        // At an oblique view, IPPE returns two distinct poses; the alternate fits worse.
        var cam = new Pose3d(-2.1, 2.1, 0, new Rotation3d(0, 0, Math.toRadians(-45)));
        var pts = EstimationTestUtil.projectTag(cam, TAG_POSE, TAG, NO_DIST);
        var r = OpenCVHelp.solvePNP_SQUARE(K, NO_DIST, TAG.vertices, pts).orElseThrow();
        double altDiff = EstimationTestUtil.rotationErrorDeg(r.best.getRotation(), r.alt.getRotation());
        assertTrue(
                altDiff > 10, "alternate should be a distinct pose, differs by only " + altDiff + " deg");
        assertTrue(r.altReprojErr > 10 * r.bestReprojErr + 1e-3, "alternate should fit clearly worse");
        assertTrue(r.ambiguity < 0.05, "clean oblique view should be unambiguous: " + r.ambiguity);
    }

    /** Median translation error (m) and median ambiguity over noisy trials. */
    private static double[] noisyTrials(Pose3d cam, double sigmaPx, int trials, long seed) {
        var rng = new Random(seed);
        var truth = new Transform3d(cam, TAG_POSE);
        Point[] clean = EstimationTestUtil.projectTag(cam, TAG_POSE, TAG, NO_DIST);
        List<Double> errs = new ArrayList<>(), ambs = new ArrayList<>();
        for (int i = 0; i < trials; i++) {
            var r =
                    OpenCVHelp.solvePNP_SQUARE(
                            K, NO_DIST, TAG.vertices, EstimationTestUtil.addNoise(clean, sigmaPx, rng));
            if (r.isEmpty()) continue;
            errs.add(truth.getTranslation().getDistance(r.get().best.getTranslation()));
            ambs.add(r.get().ambiguity);
        }
        assertTrue(
                errs.size() >= trials * 0.95, "too many failed solves: " + errs.size() + "/" + trials);
        return new double[] {EstimationTestUtil.median(errs), EstimationTestUtil.median(ambs)};
    }

    @Test
    public void squareNoiseBehavesSensibly() {
        var near = new Pose3d(-1.5, 0.3, 0.1, new Rotation3d(0, 0, Math.toRadians(-10)));
        var far = new Pose3d(-5, 0.3, 0.1, new Rotation3d(0, 0, Math.toRadians(-3)));
        double[] nearStats = noisyTrials(near, 0.5, 300, 1);
        double[] farStats = noisyTrials(far, 0.5, 300, 2);

        // With 0.5 px corner noise, single-tag error stays small up close...
        assertTrue(nearStats[0] < 0.01, "near median error " + nearStats[0] + " m");
        // ...and grows with distance (roughly with distance squared for depth).
        assertTrue(farStats[0] > 3 * nearStats[0], "far " + farStats[0] + " vs near " + nearStats[0]);
        assertTrue(farStats[0] < 0.25, "far median error " + farStats[0] + " m");
        // A small, nearly fronto-parallel tag far away is the classic ambiguous case.
        assertTrue(
                farStats[1] > nearStats[1], "far ambiguity " + farStats[1] + " vs near " + nearStats[1]);
    }

    /**
     * Documents current behavior (photonvision-vio Phase 1 finding): with perfectly clean corners of
     * a tag exactly fronto-parallel and centered on the optical axis, IPPE returns a wrong pose
     * (flipped 180 deg, ~35 px reprojection error) for both solutions. It does report ambiguity 1, so
     * callers that reject ambiguous single-tag results are protected. A 1 cm offset avoids it.
     */
    @Test
    public void exactlyFrontalCenteredTagIsDegenerateButFlagged() {
        var cam = new Pose3d(-2, 0, 0, new Rotation3d());
        var pts = EstimationTestUtil.projectTag(cam, TAG_POSE, TAG, NO_DIST);
        var r = OpenCVHelp.solvePNP_SQUARE(K, NO_DIST, TAG.vertices, pts);
        if (r.isEmpty()) return; // also acceptable: no answer instead of a wrong one
        assertTrue(
                r.get().ambiguity > 0.99 || r.get().bestReprojErr < 0.01,
                "a wrong degenerate solution must at least be flagged as ambiguous: " + r.get());
    }

    @Test
    public void squareDegenerateInputDoesNotThrow() {
        Point[] same = {
            new Point(300, 300), new Point(300, 300), new Point(300, 300), new Point(300, 300)
        };
        assertDoesNotThrow(() -> OpenCVHelp.solvePNP_SQUARE(K, NO_DIST, TAG.vertices, same));
    }

    @Test
    public void sqpnpRecoversCameraFromTwoTags() {
        var tag2 = new Pose3d(0.2, 1.2, 0.5, new Rotation3d(0, 0, Math.PI - 0.3));
        var cam = new Pose3d(-3, 0.4, 0.2, new Rotation3d(0, Math.toRadians(-4), Math.toRadians(8)));
        for (Matrix<N8, N1> dist : List.of(NO_DIST, DIST)) {
            List<Translation3d> objectPts = new ArrayList<>(TAG.getFieldVertices(TAG_POSE));
            objectPts.addAll(TAG.getFieldVertices(tag2));
            var pts =
                    new ArrayList<Point>(List.of(EstimationTestUtil.projectTag(cam, TAG_POSE, TAG, dist)));
            pts.addAll(List.of(EstimationTestUtil.projectTag(cam, tag2, TAG, dist)));

            var r =
                    OpenCVHelp.solvePNP_SQPNP(K, dist, objectPts, pts.toArray(new Point[0])).orElseThrow();
            // SQPnP returns the camera-to-origin transform.
            EstimationTestUtil.assertTransformNear(
                    new Transform3d(cam, new Pose3d()),
                    r.best,
                    5e-4,
                    0.02,
                    "sqpnp" + (dist == DIST ? " distorted" : ""));
            assertTrue(r.bestReprojErr < 0.01, "reprojection error " + r.bestReprojErr);
        }
    }
}
