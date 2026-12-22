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

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import edu.wpi.first.math.MatBuilder;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.numbers.N8;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.opencv.core.Point;
import org.photonvision.jni.LibraryLoader;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;

/** Synthetic cameras, projections and pose assertions for known-answer estimation tests. */
final class EstimationTestUtil {
    private EstimationTestUtil() {}

    static final int WIDTH = 1280;
    static final int HEIGHT = 800;

    /** 1280x800, ~93 deg horizontal FOV, principal point slightly off-center. */
    static final Matrix<N3, N3> K =
            MatBuilder.fill(Nat.N3(), Nat.N3(), 600, 0, 645, 0, 602, 395, 0, 0, 1);

    static final Matrix<N8, N1> NO_DIST = new Matrix<>(Nat.N8(), Nat.N1());

    /** Moderate OPENCV5-style lens distortion (k1, k2, p1, p2, k3), typical of a wide FRC lens. */
    static final Matrix<N8, N1> DIST =
            MatBuilder.fill(Nat.N8(), Nat.N1(), -0.28, 0.09, 0.0008, -0.0006, -0.012, 0, 0, 0);

    static void loadNatives() {
        if (!LibraryLoader.loadWpiLibraries()) fail("Could not load WPILib/OpenCV natives");
    }

    /** Projects field-relative points into the image of a camera at {@code cameraPose}. */
    static Point[] project(Pose3d cameraPose, List<Translation3d> fieldPoints, Matrix<N8, N1> dist) {
        return OpenCVHelp.projectPoints(
                K, dist, RotTrlTransform3d.makeRelativeTo(cameraPose), fieldPoints);
    }

    /** Projects a tag's corners, failing the test if any corner is behind the camera or off-image. */
    static Point[] projectTag(
            Pose3d cameraPose, Pose3d tagPose, TargetModel model, Matrix<N8, N1> dist) {
        for (var v : model.getFieldVertices(tagPose)) {
            var inCam = new Transform3d(cameraPose, new Pose3d(v, new Rotation3d()));
            assertTrue(inCam.getX() > 0.05, "tag corner is behind the camera: " + inCam);
        }
        Point[] pts = project(cameraPose, model.getFieldVertices(tagPose), dist);
        for (var p : pts) {
            assertTrue(
                    p.x >= 0 && p.x < WIDTH && p.y >= 0 && p.y < HEIGHT,
                    "tag corner off-image at " + p + " (fix the test geometry)");
        }
        return pts;
    }

    static Point[] addNoise(Point[] pts, double sigmaPx, Random rng) {
        Point[] out = new Point[pts.length];
        for (int i = 0; i < pts.length; i++) {
            out[i] =
                    new Point(
                            pts[i].x + rng.nextGaussian() * sigmaPx, pts[i].y + rng.nextGaussian() * sigmaPx);
        }
        return out;
    }

    /** A fiducial target as PhotonVision would report it, with these detected corners. */
    static PhotonTrackedTarget target(int id, Point[] corners) {
        List<TargetCorner> c = OpenCVHelp.pointsToCorners(corners);
        return new PhotonTrackedTarget(
                0, 0, 0, 0, id, -1, -1, new Transform3d(), new Transform3d(), 0, c, new ArrayList<>(c));
    }

    /** Smallest angle (0-180 deg) of the rotation taking {@code expected} to {@code actual}. */
    static double rotationErrorDeg(Rotation3d expected, Rotation3d actual) {
        // Rotation3d.getAngle() is in [0, 2pi): 359.99 deg means 0.01 deg.
        double a = Math.toDegrees(actual.minus(expected).getAngle()) % 360;
        return Math.min(a, 360 - a);
    }

    static void assertTransformNear(
            Transform3d expected, Transform3d actual, double trlTolM, double rotTolDeg, String what) {
        double trlErr = expected.getTranslation().getDistance(actual.getTranslation());
        double rotErr = rotationErrorDeg(expected.getRotation(), actual.getRotation());
        assertTrue(
                trlErr <= trlTolM && rotErr <= rotTolDeg,
                String.format(
                        "%s: translation error %.6f m (tol %.6f), rotation error %.5f deg (tol %.5f)%n"
                                + "  expected %s%n  actual   %s",
                        what, trlErr, trlTolM, rotErr, rotTolDeg, expected, actual));
    }

    static void assertPoseNear(
            Pose3d expected, Pose3d actual, double trlTolM, double rotTolDeg, String what) {
        assertTransformNear(
                new Transform3d(new Pose3d(), expected),
                new Transform3d(new Pose3d(), actual),
                trlTolM,
                rotTolDeg,
                what);
    }

    static double median(List<Double> values) {
        var sorted = new ArrayList<>(values);
        sorted.sort(Double::compare);
        int n = sorted.size();
        return n % 2 == 1 ? sorted.get(n / 2) : (sorted.get(n / 2 - 1) + sorted.get(n / 2)) / 2;
    }
}
