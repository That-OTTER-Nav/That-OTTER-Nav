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

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.photonvision.estimation.EstimationTestUtil.DIST;
import static org.photonvision.estimation.EstimationTestUtil.K;
import static org.photonvision.estimation.EstimationTestUtil.NO_DIST;

import edu.wpi.first.math.MatBuilder;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.photonvision.targeting.TargetCorner;

/** Known-answer tests for the WPILib/OpenCV conversions and projection helpers in OpenCVHelp. */
public class OpenCVHelpTest {
    @BeforeAll
    public static void load() {
        EstimationTestUtil.loadNatives();
    }

    // ---- Coordinate-system conversions (NWU <-> OpenCV EDN) ----

    private static void assertTvec(Translation3d nwu, double ex, double ey, double ez) {
        var tvec = OpenCVHelp.translationToTvec(nwu);
        var p = tvec.toArray()[0];
        tvec.release();
        assertEquals(ex, p.x, 1e-6, "EDN x of " + nwu);
        assertEquals(ey, p.y, 1e-6, "EDN y of " + nwu);
        assertEquals(ez, p.z, 1e-6, "EDN z of " + nwu);
    }

    @Test
    public void translationAxesMapNwuToEdn() {
        // NWU forward (+X) is OpenCV +Z, NWU left (+Y) is OpenCV -X, NWU up (+Z) is OpenCV -Y.
        assertTvec(new Translation3d(1, 0, 0), 0, 0, 1);
        assertTvec(new Translation3d(0, 1, 0), -1, 0, 0);
        assertTvec(new Translation3d(0, 0, 1), 0, -1, 0);
    }

    @Test
    public void translationRoundTrips() {
        for (var t :
                List.of(
                        new Translation3d(0.75, -0.4, 0.1),
                        new Translation3d(-3.2, 7.9, 1.45),
                        new Translation3d(16.5, 8.2, -0.3),
                        new Translation3d())) {
            var tvec = OpenCVHelp.translationToTvec(t);
            var back = OpenCVHelp.tvecToTranslation(tvec);
            tvec.release();
            // tvecs are read back as 32-bit floats.
            assertEquals(0, t.getDistance(back), 1e-5 * Math.max(1, t.getNorm()), "round trip of " + t);
        }
    }

    static Stream<Rotation3d> rotations() {
        return Stream.of(
                new Rotation3d(),
                new Rotation3d(0.1, -0.2, 0.3),
                new Rotation3d(0, 0, Math.PI / 2),
                new Rotation3d(Math.PI / 2, 0, 0),
                new Rotation3d(-1.2, 0.7, 2.9),
                // Near 180 degrees, where axis-angle conversions are least well conditioned.
                new Rotation3d(new edu.wpi.first.math.geometry.Quaternion(0.001, 0.6, -0.8, 0.0)));
    }

    @ParameterizedTest
    @MethodSource("rotations")
    public void rotationRoundTrips(Rotation3d r) {
        var rvec = OpenCVHelp.rotationToRvec(r);
        var back = OpenCVHelp.rvecToRotation(rvec);
        rvec.release();
        assertTrue(
                EstimationTestUtil.rotationErrorDeg(r, back) < 1e-4,
                "round trip error " + EstimationTestUtil.rotationErrorDeg(r, back) + " deg for " + r);
    }

    @Test
    public void rotationAxesMapNwuToEdn() {
        // A yaw (about NWU +Z, up) is a rotation about OpenCV -Y.
        var rvec = OpenCVHelp.rotationToRvec(new Rotation3d(0, 0, 0.3));
        var p = rvec.toArray()[0];
        rvec.release();
        assertEquals(0, p.x, 1e-6);
        assertEquals(-0.3, p.y, 1e-6);
        assertEquals(0, p.z, 1e-6);
        // A roll (about NWU +X, forward) is a rotation about OpenCV +Z.
        rvec = OpenCVHelp.rotationToRvec(new Rotation3d(0.2, 0, 0));
        p = rvec.toArray()[0];
        rvec.release();
        assertEquals(0, p.x, 1e-6);
        assertEquals(0, p.y, 1e-6);
        assertEquals(0.2, p.z, 1e-6);
    }

    @Test
    public void matrixMatRoundTripPreservesLayout() {
        var m = MatBuilder.fill(Nat.N2(), Nat.N3(), 1, 2, 3, 4, 5, 6);
        var mat = OpenCVHelp.matrixToMat(m.getStorage());
        assertEquals(2, mat.rows());
        assertEquals(3, mat.cols());
        assertEquals(6, mat.get(1, 2)[0]);
        assertEquals(2, mat.get(0, 1)[0]);
        var back = OpenCVHelp.matToMatrix(mat);
        mat.release();
        assertArrayEquals(m.getData(), back.getData(), 0);
    }

    // ---- Small helpers ----

    @Test
    public void reorderCircularMatchesDocumentedExamples() {
        var l = List.of(1, 2, 3);
        assertEquals(List.of(1, 2, 3), OpenCVHelp.reorderCircular(l, false, 0));
        assertEquals(List.of(2, 3, 1), OpenCVHelp.reorderCircular(l, false, 1));
        assertEquals(List.of(1, 3, 2), OpenCVHelp.reorderCircular(l, true, 0));
        assertEquals(List.of(3, 2, 1), OpenCVHelp.reorderCircular(l, true, 1));
        // Shifts wrap around in both directions.
        assertEquals(List.of(3, 1, 2), OpenCVHelp.reorderCircular(l, false, -1));
        assertEquals(List.of(2, 3, 1), OpenCVHelp.reorderCircular(l, false, 4));
        assertEquals(List.of(), OpenCVHelp.reorderCircular(List.of(), true, 2));
    }

    @Test
    public void avgPointAndEmptyInputs() {
        var avg =
                OpenCVHelp.avgPoint(
                        new Point[] {new Point(0, 0), new Point(10, 0), new Point(10, 4), new Point(0, 4)});
        assertEquals(5, avg.x, 1e-6);
        assertEquals(2, avg.y, 1e-6);
        assertNull(OpenCVHelp.avgPoint(null));
        assertNull(OpenCVHelp.avgPoint(new Point[0]));
    }

    @Test
    public void cornerPointConversionsRoundTrip() {
        Point[] pts = {new Point(1.5, 2.25), new Point(-3, 4), new Point(100.125, 0)};
        List<TargetCorner> corners = OpenCVHelp.pointsToCorners(pts);
        assertEquals(3, corners.size());
        assertEquals(100.125, corners.get(2).x);
        assertArrayEquals(pts, OpenCVHelp.cornersToPoints(corners));
        assertArrayEquals(pts, OpenCVHelp.cornersToPoints(corners.toArray(new TargetCorner[0])));

        var mat = new MatOfPoint2f(pts);
        var fromMat = OpenCVHelp.pointsToCorners(mat);
        mat.release();
        for (int i = 0; i < pts.length; i++) {
            assertEquals(pts[i].x, fromMat.get(i).x, 1e-4); // MatOfPoint2f stores floats
            assertEquals(pts[i].y, fromMat.get(i).y, 1e-4);
        }
    }

    @Test
    public void boundingShapesAndConvexHull() {
        Point[] square = {
            new Point(10, 10), new Point(20, 10), new Point(20, 20), new Point(10, 20), new Point(15, 15)
        };
        var rect = OpenCVHelp.getBoundingRect(square);
        assertEquals(10, rect.x);
        assertEquals(10, rect.y);
        assertEquals(11, rect.width); // OpenCV bounding rects are inclusive of the far edge
        assertEquals(11, rect.height);

        var minRect = OpenCVHelp.getMinAreaRect(square);
        assertEquals(15, minRect.center.x, 1e-4);
        assertEquals(15, minRect.center.y, 1e-4);
        assertEquals(100, minRect.size.area(), 1e-3);

        var hull = OpenCVHelp.getConvexHull(square);
        assertEquals(4, hull.length, "the interior point is not on the hull");
        for (var p : hull) assertTrue(!(p.x == 15 && p.y == 15));
    }

    // ---- Projection and distortion ----

    @Test
    public void projectionOfKnownPoints() {
        // Camera at the origin looking down +X (NWU), no distortion.
        var cam = new Pose3d();
        double fx = K.get(0, 0), fy = K.get(1, 1), cx = K.get(0, 2), cy = K.get(1, 2);
        var pts =
                EstimationTestUtil.project(
                        cam,
                        List.of(
                                new Translation3d(2, 0, 0), // on the optical axis
                                new Translation3d(2, 0.5, 0), // left of the camera
                                new Translation3d(2, 0, 0.4)), // above the camera
                        NO_DIST);
        assertEquals(cx, pts[0].x, 1e-3);
        assertEquals(cy, pts[0].y, 1e-3);
        assertEquals(cx - fx * 0.5 / 2, pts[1].x, 1e-3); // left in the world is left in the image
        assertEquals(cy, pts[1].y, 1e-3);
        assertEquals(cx, pts[2].x, 1e-3);
        assertEquals(cy - fy * 0.4 / 2, pts[2].y, 1e-3); // up in the world is up in the image
    }

    private static List<Translation3d> gridInView() {
        var pts = new ArrayList<Translation3d>();
        for (double y = -1.5; y <= 1.5; y += 0.5) {
            for (double z = -0.9; z <= 0.9; z += 0.3) pts.add(new Translation3d(2.0, y, z));
        }
        return pts;
    }

    @Test
    public void distortPointsMatchesOpenCvProjection() {
        var cam = new Pose3d();
        var ideal = EstimationTestUtil.project(cam, gridInView(), NO_DIST);
        var expected = EstimationTestUtil.project(cam, gridInView(), DIST);

        // distortPoints expects a 1xN row of coefficients (OPENCV5 or OPENCV8).
        for (int cols : new int[] {5, 8}) {
            var row = new double[cols];
            for (int i = 0; i < cols; i++) row[i] = DIST.get(i, 0);
            var distMat = new org.opencv.core.Mat(1, cols, org.opencv.core.CvType.CV_64F);
            distMat.put(0, 0, row);
            var camMat = OpenCVHelp.matrixToMat(K.getStorage());
            var actual = OpenCVHelp.distortPoints(List.of(ideal), camMat, distMat);
            distMat.release();
            camMat.release();
            for (int i = 0; i < ideal.length; i++) {
                assertEquals(expected[i].x, actual.get(i).x, 1e-3, cols + " coeffs, point " + i + " x");
                assertEquals(expected[i].y, actual.get(i).y, 1e-3, cols + " coeffs, point " + i + " y");
            }
        }
    }

    @Test
    public void undistortInvertsDistortion() {
        var cam = new Pose3d();
        var ideal = EstimationTestUtil.project(cam, gridInView(), NO_DIST);
        var distorted = EstimationTestUtil.project(cam, gridInView(), DIST);
        // Sanity: this lens model moves edge points by many pixels.
        double maxShift = 0;
        for (int i = 0; i < ideal.length; i++) {
            maxShift =
                    Math.max(maxShift, Math.hypot(ideal[i].x - distorted[i].x, ideal[i].y - distorted[i].y));
        }
        assertTrue(maxShift > 20, "test distortion too weak to be meaningful: " + maxShift + " px");

        // OpenCV's iterative undistortion is near-exact in the center but leaves a residual at the
        // strongly distorted edge (measured ~0.17 px at the grid corners with this lens).
        var undistorted = OpenCVHelp.undistortPoints(K, DIST, distorted);
        double cx = K.get(0, 2), cy = K.get(1, 2);
        for (int i = 0; i < ideal.length; i++) {
            double err = Math.hypot(ideal[i].x - undistorted[i].x, ideal[i].y - undistorted[i].y);
            boolean central = Math.abs(ideal[i].x - cx) < 300 && Math.abs(ideal[i].y - cy) < 200;
            double tol = central ? 0.02 : 0.25;
            assertTrue(
                    err < tol,
                    String.format("point %d at %s: residual %.4f px (tol %.2f)", i, ideal[i], err, tol));
        }
    }
}
