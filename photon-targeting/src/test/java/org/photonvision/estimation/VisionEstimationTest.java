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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.photonvision.estimation.EstimationTestUtil.DIST;
import static org.photonvision.estimation.EstimationTestUtil.K;
import static org.photonvision.estimation.EstimationTestUtil.NO_DIST;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N8;
import edu.wpi.first.util.RuntimeLoader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.opencv.core.Point;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;

/** Known-answer tests for field-relative camera pose estimation against the 2024 field layout. */
public class VisionEstimationTest {
    private static final TargetModel TAG = TargetModel.kAprilTag36h11;
    private static AprilTagFieldLayout layout;

    // Looking at the red speaker (tags 3 and 4, x = 16.58 m, z = 1.45 m) from ~3 m, camera 0.75 m up.
    private static final Pose3d CAM =
            new Pose3d(13.5, 5.3, 0.75, new Rotation3d(0.02, Math.toRadians(-11), Math.toRadians(4)));

    @BeforeAll
    public static void load() throws IOException {
        EstimationTestUtil.loadNatives();
        RuntimeLoader.loadLibrary("photontargetingJNI"); // constrained solvePnP
        HAL.initialize(1000, 0);
        layout = AprilTagFieldLayout.loadField(AprilTagFields.k2024Crescendo);
    }

    @AfterAll
    public static void teardown() {
        HAL.shutdown();
    }

    private static PhotonTrackedTarget seen(int id, Pose3d cam, Matrix<N8, N1> dist) {
        var tagPose = layout.getTagPose(id).orElseThrow();
        return EstimationTestUtil.target(id, EstimationTestUtil.projectTag(cam, tagPose, TAG, dist));
    }

    // ---- getVisibleLayoutTags ----

    @Test
    public void visibleLayoutTagsKeepsOnlyKnownIdsInOrder() {
        var pts = new Point[] {new Point(0, 0), new Point(1, 0), new Point(1, 1), new Point(0, 1)};
        var targets =
                List.of(
                        EstimationTestUtil.target(4, pts),
                        EstimationTestUtil.target(99, pts), // not on the 2024 field
                        EstimationTestUtil.target(3, pts),
                        EstimationTestUtil.target(-1, pts)); // not a fiducial
        var visible = VisionEstimation.getVisibleLayoutTags(targets, layout);
        assertEquals(2, visible.size());
        assertEquals(4, visible.get(0).ID);
        assertEquals(3, visible.get(1).ID);
        assertEquals(layout.getTagPose(4).orElseThrow(), visible.get(0).pose);
    }

    // ---- estimateCamPosePNP: invalid inputs ----

    @Test
    public void camPoseEmptyForMissingOrUnusableInput() {
        var good = List.of(seen(4, CAM, NO_DIST));
        assertTrue(VisionEstimation.estimateCamPosePNP(K, NO_DIST, good, null, TAG).isEmpty());
        assertTrue(VisionEstimation.estimateCamPosePNP(K, NO_DIST, null, layout, TAG).isEmpty());
        assertTrue(VisionEstimation.estimateCamPosePNP(K, NO_DIST, List.of(), layout, TAG).isEmpty());
        assertTrue(
                VisionEstimation.estimateCamPosePNP(
                                K, NO_DIST, good, new AprilTagFieldLayout(List.of(), 16.5, 8.2), TAG)
                        .isEmpty(),
                "empty layout");

        var pts = good.get(0).getDetectedCorners();
        var unknown = EstimationTestUtil.target(99, OpenCVHelp.cornersToPoints(pts));
        assertTrue(
                VisionEstimation.estimateCamPosePNP(K, NO_DIST, List.of(unknown), layout, TAG).isEmpty(),
                "only tags not in the layout");

        List<TargetCorner> three = new ArrayList<>(pts.subList(0, 3));
        var partial =
                new PhotonTrackedTarget(
                        0, 0, 0, 0, 4, -1, -1, new Transform3d(), new Transform3d(), 0, pts, three);
        assertTrue(
                VisionEstimation.estimateCamPosePNP(K, NO_DIST, List.of(partial), layout, TAG).isEmpty(),
                "corner count not a multiple of 4");
    }

    // ---- estimateCamPosePNP: known answers ----

    @Test
    public void singleTagRecoversFieldPose() {
        for (Matrix<N8, N1> dist : List.of(NO_DIST, DIST)) {
            var r =
                    VisionEstimation.estimateCamPosePNP(K, dist, List.of(seen(4, CAM, dist)), layout, TAG)
                            .orElseThrow();
            // The result is the field-to-camera transform.
            EstimationTestUtil.assertTransformNear(
                    new Transform3d(new Pose3d(), CAM), r.best, 2e-3, 0.05, "single tag");
            assertTrue(r.ambiguity >= 0 && r.ambiguity < 0.2, "ambiguity " + r.ambiguity);
            assertTrue(r.bestReprojErr < 0.01, "reprojection error " + r.bestReprojErr);
        }
    }

    @Test
    public void multiTagRecoversFieldPose() {
        for (Matrix<N8, N1> dist : List.of(NO_DIST, DIST)) {
            var targets = List.of(seen(3, CAM, dist), seen(4, CAM, dist));
            var r = VisionEstimation.estimateCamPosePNP(K, dist, targets, layout, TAG).orElseThrow();
            EstimationTestUtil.assertTransformNear(
                    new Transform3d(new Pose3d(), CAM), r.best, 5e-4, 0.02, "multi-tag");
            assertTrue(r.bestReprojErr < 0.01, "reprojection error " + r.bestReprojErr);
            assertEquals(0, r.ambiguity, "multi-tag results have no ambiguity");
        }
    }

    @Test
    public void multiTagIgnoresUnknownTags() {
        var extra =
                EstimationTestUtil.target(
                        77, OpenCVHelp.cornersToPoints(seen(3, CAM, NO_DIST).getDetectedCorners()));
        var targets = List.of(seen(3, CAM, NO_DIST), extra, seen(4, CAM, NO_DIST));
        var r = VisionEstimation.estimateCamPosePNP(K, NO_DIST, targets, layout, TAG).orElseThrow();
        EstimationTestUtil.assertTransformNear(
                new Transform3d(new Pose3d(), CAM), r.best, 5e-4, 0.02, "multi-tag with an unknown tag");
    }

    /**
     * Tags 3 and 4 are coplanar, 0.57 m apart, and ~31 px wide from 3 m. With 0.3 px corner noise
     * (measured): single tag ~0.28 m, multi-tag ~0.09 m median camera-position error. Most of it is
     * rotation error times distance (multi-tag ~1.7 deg x 3.1 m), not depth error (~1.6 cm).
     */
    @Test
    public void multiTagBeatsSingleTagUnderNoise() {
        var rng = new Random(7);
        var truth = CAM.getTranslation();
        List<Double> single = new ArrayList<>(), multi = new ArrayList<>();
        var t3 = layout.getTagPose(3).orElseThrow();
        var t4 = layout.getTagPose(4).orElseThrow();
        Point[] c3 = EstimationTestUtil.projectTag(CAM, t3, TAG, NO_DIST);
        Point[] c4 = EstimationTestUtil.projectTag(CAM, t4, TAG, NO_DIST);
        for (int i = 0; i < 300; i++) {
            var n3 = EstimationTestUtil.target(3, EstimationTestUtil.addNoise(c3, 0.3, rng));
            var n4 = EstimationTestUtil.target(4, EstimationTestUtil.addNoise(c4, 0.3, rng));
            VisionEstimation.estimateCamPosePNP(K, NO_DIST, List.of(n4), layout, TAG)
                    .ifPresent(r -> single.add(r.best.getTranslation().getDistance(truth)));
            VisionEstimation.estimateCamPosePNP(K, NO_DIST, List.of(n3, n4), layout, TAG)
                    .ifPresent(r -> multi.add(r.best.getTranslation().getDistance(truth)));
        }
        double s = EstimationTestUtil.median(single), m = EstimationTestUtil.median(multi);
        System.out.printf("multi-tag vs single-tag median error at 0.3 px: %.4f m vs %.4f m%n", m, s);
        assertTrue(
                2 * m < s,
                "multi-tag median error " + m + " m should be well under single-tag " + s + " m");
        assertTrue(m < 0.15, "multi-tag median error " + m + " m at ~3 m with 0.3 px noise");
        assertTrue(s < 0.45, "single-tag median error " + s + " m at ~3 m with 0.3 px noise");
    }

    // ---- Constrained solvePnP (native) ----

    @Test
    public void constrainedSolvepnpRecoversRobotPose() {
        var robot = new Pose3d(new Pose2d(13.2, 5.0, Rotation2d.fromDegrees(6)));
        var robotToCam =
                new Transform3d(
                        new Translation3d(0.3, -0.1, 0.5), new Rotation3d(0, Math.toRadians(-14), 0));
        var cam = robot.transformBy(robotToCam);
        var targets = List.of(seen(3, cam, NO_DIST), seen(4, cam, NO_DIST));
        // Start from a guess that is off by 30 cm and 6 degrees.
        var seed = new Pose3d(new Pose2d(13.5, 4.8, Rotation2d.fromDegrees(0)));

        for (boolean headingFree : new boolean[] {true, false}) {
            var r =
                    VisionEstimation.estimateRobotPoseConstrainedSolvepnp(
                                    K,
                                    NO_DIST,
                                    targets,
                                    robotToCam,
                                    seed,
                                    layout,
                                    TAG,
                                    headingFree,
                                    robot.getRotation().toRotation2d(),
                                    1.0)
                            .orElseThrow();
            var est = new Pose3d().transformBy(r.best).toPose2d();
            String label = "constrained, headingFree=" + headingFree;
            // The optimizer stops at a convergence threshold, not the exact minimum.
            assertEquals(13.2, est.getX(), 5e-3, label + " x");
            assertEquals(5.0, est.getY(), 5e-3, label + " y");
            assertEquals(6, est.getRotation().getDegrees(), 0.2, label + " heading");
        }
    }
}
