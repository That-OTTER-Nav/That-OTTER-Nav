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

package org.photonvision.vision.pipe.impl;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.apriltag.AprilTagDetection;
import edu.wpi.first.apriltag.AprilTagDetector;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.opencv.objdetect.Objdetect;
import org.photonvision.common.LoadJNI;
import org.photonvision.vision.apriltag.AprilTagDetectorType;
import org.photonvision.vision.apriltag.AprilTagFamily;
import org.photonvision.vision.opencv.CVMat;

public class AprilTagDetectionPipeTest {
    @BeforeAll
    public static void init() {
        LoadJNI.loadLibraries();
    }

    /**
     * Renders an axis-aligned 36h11 tag whose black square covers whole pixels, so its outer corners
     * lie exactly on pixel boundaries: in OpenCV's convention (pixel centers at integers) the square
     * spanning columns x0..x0+n-1 has its edges at x0 - 0.5 and x0 + n - 0.5. The detector's corners
     * must land there with no half-pixel bias.
     */
    @ParameterizedTest
    @CsvSource({"kAprilTagLibrary, 1", "kAprilTagLibrary, 2", "kNapa, 1"})
    public void cornersUseOpenCvPixelConvention(AprilTagDetectorType detector, int decimate) {
        int cell = 12;
        int n = 8 * cell; // black square of 36h11: 8 cells
        int x0 = 101;
        int y0 = 87;

        var dict = Objdetect.getPredefinedDictionary(Objdetect.DICT_APRILTAG_36h11);
        var marker = new Mat();
        Objdetect.generateImageMarker(dict, 3, n, marker, 1);
        var img = new Mat(320, 360, CvType.CV_8UC1, new org.opencv.core.Scalar(255));
        marker.copyTo(img.submat(new Rect(x0, y0, n, n)));
        // A 1 px optical blur, as a real lens gives. On perfectly sharp synthetic steps the edge
        // refinement lands ~0.1 px short of the edge; that is the detector, not the convention.
        Imgproc.GaussianBlur(img, img, new Size(0, 0), 1.0);

        var config = new AprilTagDetector.Config();
        config.quadDecimate = decimate;
        config.refineEdges = true;
        config.quadSigma = 0;
        var quad = new AprilTagDetector.QuadThresholdParameters();
        quad.minClusterPixels = 5;

        var pipe = new AprilTagDetectionPipe();
        pipe.setParams(
                new AprilTagDetectionPipe.AprilTagDetectionPipeParams(
                        AprilTagFamily.kTag36h11, config, quad, detector, 0));
        assertEquals(detector == AprilTagDetectorType.kNapa, pipe.usesNapa());
        var dets = pipe.run(new CVMat(img)).output;
        pipe.release();
        assertEquals(1, dets.size());
        var det = dets.get(0);

        double lo = -0.5;
        double[][] expected = {
            {x0 + lo, y0 + lo}, {x0 + n + lo, y0 + lo}, {x0 + n + lo, y0 + n + lo}, {x0 + lo, y0 + n + lo}
        };
        double sumDx = 0;
        double sumDy = 0;
        for (int i = 0; i < 4; i++) {
            double best = Double.MAX_VALUE;
            double dx = 0;
            double dy = 0;
            for (var e : expected) {
                double ex = det.getCornerX(i) - e[0];
                double ey = det.getCornerY(i) - e[1];
                if (Math.hypot(ex, ey) < best) {
                    best = Math.hypot(ex, ey);
                    dx = ex;
                    dy = ey;
                }
            }
            assertTrue(best < 0.25, "corner " + i + " is " + best + " px from the true corner");
            sumDx += dx;
            sumDy += dy;
        }
        // Before the fix the mean was about +0.5 px in both axes. Measured after: 0.00 px at
        // decimate 1, -0.06 px at decimate 2.
        assertEquals(0, sumDx / 4, 0.08, "mean x bias");
        assertEquals(0, sumDy / 4, 0.08, "mean y bias");
        assertEquals(x0 + n / 2.0 - 0.5, det.getCenterX(), 0.15);
        assertEquals(y0 + n / 2.0 - 0.5, det.getCenterY(), 0.15);
    }

    /** Both detectors on a turned, tilted tag: the same id, corners in the same order, homography. */
    @ParameterizedTest
    @EnumSource(AprilTagFamily.class)
    public void napaAgreesWithTheAprilTagLibrary(AprilTagFamily family) {
        boolean h11 = family == AprilTagFamily.kTag36h11;
        var dict =
                Objdetect.getPredefinedDictionary(
                        h11 ? Objdetect.DICT_APRILTAG_36h11 : Objdetect.DICT_APRILTAG_16h5);
        var marker = new Mat();
        int n = (h11 ? 8 : 6) * 20;
        Objdetect.generateImageMarker(dict, 7, n, marker, 1);
        var warp =
                Imgproc.getPerspectiveTransform(
                        new MatOfPoint2f(new Point(0, 0), new Point(n, 0), new Point(n, n), new Point(0, n)),
                        new MatOfPoint2f(
                                new Point(150, 90), new Point(262, 118), new Point(248, 221), new Point(128, 214)));
        var img = new Mat();
        Imgproc.warpPerspective(
                marker,
                img,
                warp,
                new Size(400, 320),
                Imgproc.INTER_LINEAR,
                org.opencv.core.Core.BORDER_CONSTANT,
                new org.opencv.core.Scalar(255));
        Imgproc.GaussianBlur(img, img, new Size(0, 0), 0.8);

        var config = new AprilTagDetector.Config();
        config.refineEdges = true;
        config.quadSigma = 0;
        config.quadDecimate = 1;
        var quad = new AprilTagDetector.QuadThresholdParameters();
        quad.minClusterPixels = 5;
        var found = new java.util.ArrayList<AprilTagDetection>();
        for (var detector : AprilTagDetectorType.values()) {
            var pipe = new AprilTagDetectionPipe();
            pipe.setParams(
                    new AprilTagDetectionPipe.AprilTagDetectionPipeParams(family, config, quad, detector, 0));
            assertEquals(detector == AprilTagDetectorType.kNapa, pipe.usesNapa());
            var dets = pipe.run(new CVMat(img)).output;
            pipe.release();
            assertEquals(1, dets.size(), detector.name());
            found.add(dets.get(0));
        }
        var napa = found.get(0);
        var library = found.get(1);
        assertEquals(7, napa.getId());
        assertEquals(library.getId(), napa.getId());
        assertEquals(library.getFamily(), napa.getFamily());
        assertEquals(0, napa.getHamming());
        assertEquals(library.getDecisionMargin(), napa.getDecisionMargin(), 40);
        double[][] ideal = {{-1, 1}, {1, 1}, {1, -1}, {-1, -1}, {0, 0}, {0.5, -0.3}};
        for (int i = 0; i < ideal.length; i++) {
            double[] p = apply(napa.getHomography(), ideal[i][0], ideal[i][1]);
            assertArrayEquals(apply(library.getHomography(), ideal[i][0], ideal[i][1]), p, 0.7);
            if (i < 4) {
                assertEquals(library.getCornerX(i), napa.getCornerX(i), 0.4);
                assertEquals(library.getCornerY(i), napa.getCornerY(i), 0.4);
                assertArrayEquals(new double[] {napa.getCornerX(i), napa.getCornerY(i)}, p, 1e-9);
            }
        }
        assertArrayEquals(
                new double[] {napa.getCenterX(), napa.getCenterY()},
                apply(napa.getHomography(), 0, 0),
                1e-9);
    }

    @Test
    public void conversionShiftsCornersCenterAndHomographyConsistently() {
        // H maps ideal tag coordinates (+-1) to pixels; build one with perspective.
        double[] h = {40, 3, 200, -2, 38, 150, 0.001, 0.002, 1};
        double[] corners = new double[8];
        double[][] ideal = {{-1, 1}, {1, 1}, {1, -1}, {-1, -1}};
        for (int i = 0; i < 4; i++) {
            double[] p = apply(h, ideal[i][0], ideal[i][1]);
            corners[2 * i] = p[0];
            corners[2 * i + 1] = p[1];
        }
        var det = new AprilTagDetection("tag36h11", 5, 0, 50f, h.clone(), h[2], h[5], corners.clone());
        var out = AprilTagDetectionPipe.toOpenCvPixelConvention(det);

        for (int i = 0; i < 4; i++) {
            assertEquals(corners[2 * i] - 0.5, out.getCornerX(i), 1e-12);
            assertEquals(corners[2 * i + 1] - 0.5, out.getCornerY(i), 1e-12);
            double[] p = apply(out.getHomography(), ideal[i][0], ideal[i][1]);
            assertEquals(out.getCornerX(i), p[0], 1e-9);
            assertEquals(out.getCornerY(i), p[1], 1e-9);
        }
        double[] c = apply(out.getHomography(), 0, 0);
        assertArrayEquals(new double[] {out.getCenterX(), out.getCenterY()}, c, 1e-9);
        assertEquals(h[2] - 0.5, out.getCenterX(), 1e-12);
        // The input detection is not modified.
        assertArrayEquals(corners, det.getCorners(), 0);
        assertEquals(5, out.getId());
        assertEquals("tag36h11", out.getFamily());
    }

    private static double[] apply(double[] h, double x, double y) {
        double w = h[6] * x + h[7] * y + h[8];
        return new double[] {(h[0] * x + h[1] * y + h[2]) / w, (h[3] * x + h[4] * y + h[5]) / w};
    }
}
