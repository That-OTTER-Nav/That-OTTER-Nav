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

package org.photonvision.vision.vio;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.opencv.objdetect.CharucoBoard;
import org.opencv.objdetect.Objdetect;
import org.photonvision.common.LoadJNI;
import org.photonvision.vision.pipeline.UICalibrationData;

/** Calibrates two simulated cameras from rendered pictures of a ChArUco board. */
public class StereoCalibratorTest {
    static final Size SIZE = new Size(800, 600);
    static final StereoCalibrator.Lens LEFT =
            new StereoCalibrator.Lens(620, 622, 398, 305, new double[5]);
    static final StereoCalibrator.Lens RIGHT =
            new StereoCalibrator.Lens(615, 616, 410, 296, new double[5]);
    private static final double SQUARE = 0.0254;
    private static final int PIXELS_PER_SQUARE = 100;

    // Where a point of the left camera's frame is in the right one's: 12 cm apart, slightly turned
    private static final double[] TURN = {0.01, -0.03, 0.015};
    private static final double[] SHIFT = {-0.12, 0.002, 0.003};

    private static Mat board;

    @BeforeAll
    static void load() {
        LoadJNI.loadLibraries();
        board = new Mat();
        new CharucoBoard(
                        new Size(8, 8),
                        (float) SQUARE,
                        (float) (0.75 * SQUARE),
                        Objdetect.getPredefinedDictionary(Objdetect.DICT_4X4_1000))
                .generateImage(new Size(8 * PIXELS_PER_SQUARE, 8 * PIXELS_PER_SQUARE), board, 0, 1);
    }

    static UICalibrationData settings() {
        return new UICalibrationData(
                0,
                0,
                0,
                false,
                1,
                0.75,
                8,
                8,
                UICalibrationData.BoardType.CHARUCOBOARD,
                false,
                UICalibrationData.TagFamily.Dict_4X4_1000);
    }

    private static Mat rotation(double[] axisAngle) {
        var v = new Mat(3, 1, CvType.CV_64F);
        v.put(0, 0, axisAngle);
        var r = new Mat();
        Calib3d.Rodrigues(v, r);
        return r;
    }

    /** The board as a camera sees it, from its pose in the camera's frame. */
    private static Mat picture(Mat r, double[] t, StereoCalibrator.Lens lens) {
        double s = SQUARE / PIXELS_PER_SQUARE;
        // Board pixels (centred) to the camera: K [s r1, s r2, t - centre]
        var m = new Mat(3, 3, CvType.CV_64F);
        double c = 4 * SQUARE;
        for (int i = 0; i < 3; i++) {
            double r1 = r.get(i, 0)[0], r2 = r.get(i, 1)[0];
            m.put(i, 0, s * r1, s * r2, t[i] - c * r1 - c * r2);
        }
        var h = new Mat();
        Core.gemm(lens.matrix(), m, 1, new Mat(), 0, h);
        var out = new Mat();
        Imgproc.warpPerspective(
                board, out, h, SIZE, Imgproc.INTER_AREA, Core.BORDER_CONSTANT, new Scalar(255));
        Imgproc.GaussianBlur(out, out, new Size(3, 3), 0.7);
        return out;
    }

    /**
     * The board's center at a place and turn (axis times angle) in the left camera's optical frame.
     */
    static Mat[] pair(double[] turn, double[] at) {
        Mat r = rotation(turn);
        Mat between = rotation(TURN);
        var r2 = new Mat();
        Core.gemm(between, r, 1, new Mat(), 0, r2);
        var t2 = SHIFT.clone();
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) t2[i] += between.get(i, j)[0] * at[j];
        var out = new Mat[] {picture(r, at, LEFT), picture(r2, t2, RIGHT)};
        for (var m : List.of(r, between, r2)) m.release();
        return out;
    }

    /** Ten pairs of pictures, with the board held differently in each. */
    static List<Mat[]> pictures() {
        var out = new ArrayList<Mat[]>();
        var random = new Random(4);
        for (int i = 0; i < 10; i++) {
            double[] turn = {
                0.9 * (random.nextDouble() - 0.5),
                0.9 * (random.nextDouble() - 0.5),
                0.5 * (random.nextDouble() - 0.5)
            };
            double[] at = {
                0.06 + 0.12 * (random.nextDouble() - 0.5),
                0.12 * (random.nextDouble() - 0.5),
                0.4 + 0.2 * random.nextDouble()
            };
            out.add(pair(turn, at));
        }
        return out;
    }

    private static void show(StereoCalibrator calibrator, boolean swapped) {
        for (var p : pictures()) {
            if (swapped) p = new Mat[] {p[1], p[0]};
            // Held still: seen twice in the same place
            assertFalse(calibrator.look(p[0], p[1]).usable());
            var view = calibrator.look(p[0], p[1]);
            assertTrue(view.usable(), view.toString());
            calibrator.keep();
        }
    }

    @Test
    void findsWhereTheRightCameraIs() {
        try (var calibrator = new StereoCalibrator(StereoCalibrator.boardFrom(settings()))) {
            assertThrows(IllegalStateException.class, () -> calibrator.solve(LEFT, RIGHT, SIZE));
            show(calibrator, false);
            var got = calibrator.solve(LEFT, RIGHT, SIZE);
            // The inverse of what the pictures were made with
            Mat r = rotation(TURN).t();
            for (int i = 0; i < 3; i++) {
                double t = 0;
                for (int j = 0; j < 3; j++) {
                    assertEquals(r.get(i, j)[0], got.leftFromRight[4 * i + j], 2e-3);
                    t -= r.get(i, j)[0] * SHIFT[j];
                }
                assertEquals(t, got.leftFromRight[4 * i + 3], 1e-3);
            }
            assertEquals(0.12, got.baselineMeters, 5e-4);
            assertTrue(got.rmsPixels < 0.3, "rms " + got.rmsPixels);
            assertTrue(got.rowErrorPixels < 0.3, "rows " + got.rowErrorPixels);
            assertTrue(got.snapshots >= 8);
        }
    }

    /** The corners the two cameras would see, without pictures; blurred: moved in between. */
    private static StereoCalibrator.Snapshot corners(Random random, boolean blurred) {
        double[] turn = {
            1.1 * (random.nextDouble() - 0.5),
            1.1 * (random.nextDouble() - 0.5),
            0.6 * (random.nextDouble() - 0.5)
        };
        double z = 0.4 + 0.35 * random.nextDouble();
        double[] at = {
            0.06 + 0.8 * z * (random.nextDouble() - 0.5), 0.6 * z * (random.nextDouble() - 0.5), z
        };
        Mat r = rotation(turn), between = rotation(TURN);
        double dx = blurred ? 1.5 + random.nextDouble() : 0;
        var board = new ArrayList<Point3>();
        var l = new ArrayList<Point>();
        var rr = new ArrayList<Point>();
        for (int i = 0; i < 49; i++) {
            double x = (i % 7) * SQUARE, y = (i / 7) * SQUARE;
            var a = new double[3];
            var b = SHIFT.clone();
            for (int j = 0; j < 3; j++) {
                a[j] = at[j] + r.get(j, 0)[0] * (x - 3 * SQUARE) + r.get(j, 1)[0] * (y - 3 * SQUARE);
            }
            for (int j = 0; j < 3; j++) for (int k = 0; k < 3; k++) b[j] += between.get(j, k)[0] * a[k];
            var p = pixel(a, LEFT, random, 0);
            var q = pixel(b, RIGHT, random, dx);
            if (p == null || q == null) continue;
            board.add(new Point3(x, y, 0));
            l.add(p);
            rr.add(q);
        }
        r.release();
        between.release();
        return new StereoCalibrator.Snapshot(
                board.toArray(new Point3[0]), l.toArray(new Point[0]), rr.toArray(new Point[0]));
    }

    private static Point pixel(double[] p, StereoCalibrator.Lens k, Random random, double off) {
        double u = k.fx() * p[0] / p[2] + k.cx() + off + 0.1 * random.nextGaussian();
        double v = k.fy() * p[1] / p[2] + k.cy() + off + 0.1 * random.nextGaussian();
        return u < 0 || v < 0 || u >= SIZE.width || v >= SIZE.height ? null : new Point(u, v);
    }

    /** The lenses' own calibrations are off a little, and some snapshots are no good. */
    @Test
    void refinesTheLensesAndLeavesOutBadSnapshots() {
        var random = new Random(7);
        try (var calibrator = new StereoCalibrator(StereoCalibrator.boardFrom(settings()))) {
            for (int i = 0; calibrator.snapshots() < 24; i++) {
                var s = corners(random, i % 8 == 3);
                if (s.board().length >= 20) calibrator.add(s);
            }
            var left = LEFT.with(new double[] {622, 624, 401, 303});
            var right = RIGHT.with(new double[] {613.5, 614.5, 407, 298});
            var got = calibrator.solve(left, right, SIZE);
            assertEquals(24, got.taken);
            assertTrue(got.snapshots <= 21 && got.snapshots >= 17, "used " + got.snapshots);
            // The cameras' own, to notice a new calibration
            assertArrayEquals(left.intrinsics(), got.leftIntrinsics);
            assertArrayEquals(right.intrinsics(), got.rightIntrinsics);
            // What was wrong with them is gone
            assertArrayEquals(LEFT.intrinsics(), got.leftRefined, 0.7);
            assertArrayEquals(RIGHT.intrinsics(), got.rightRefined, 0.7);
            assertEquals(0.12, got.baselineMeters, 2e-4);
            assertTrue(got.rmsPixels < 0.2, "rms " + got.rmsPixels);

            var settings = new VioSettings();
            settings.stereo = got;
            var sent = VioConfigJson.cameras(settings, left, right);
            assertEquals(got.leftRefined[2], sent.get("left").get("intrinsics").get(2).asDouble());
            got.leftRefined = null; // As calibrated before there was such a thing
            sent = VioConfigJson.cameras(settings, left, right);
            assertEquals(401, sent.get("left").get("intrinsics").get(2).asDouble());
        }
    }

    /** Lenses that cannot be refined into something believable stay as they are. */
    @Test
    void keepsTheLensesWhenRefiningGoesAstray() {
        var random = new Random(8);
        try (var calibrator = new StereoCalibrator(StereoCalibrator.boardFrom(settings()))) {
            while (calibrator.snapshots() < 12) {
                var s = corners(random, false);
                if (s.board().length >= 20) calibrator.add(s);
            }
            // Far from the truth: a calibration of another lens
            var wrong = LEFT.with(new double[] {700, 700, 398, 305});
            var got = calibrator.solve(wrong, RIGHT, SIZE);
            assertNull(got.leftRefined);
            assertTrue(got.rmsPixels > 1, "rms " + got.rmsPixels);
        }
    }

    @Test
    void showsWhereTheBoardHasBeen() {
        try (var calibrator = new StereoCalibrator(StereoCalibrator.boardFrom(settings()))) {
            assertEquals(0, count(calibrator.coverage(false, SIZE)));
            calibrator.add(
                    new StereoCalibrator.Snapshot(
                            new Point3[2],
                            new Point[] {new Point(5, 5), new Point(6, 5)},
                            new Point[] {new Point(799, 599), new Point(5, 5)}));
            var left = calibrator.coverage(false, SIZE);
            var right = calibrator.coverage(true, SIZE);
            assertEquals(40, left.length);
            assertTrue(left[0]);
            assertEquals(1, count(left));
            assertTrue(right[0] && right[39]);
            assertEquals(2, count(right));
        }
    }

    private static int count(boolean[] cells) {
        int n = 0;
        for (var c : cells) if (c) n++;
        return n;
    }

    @Test
    void saysWhenTheCamerasAreSwapped() {
        try (var calibrator = new StereoCalibrator(StereoCalibrator.boardFrom(settings()))) {
            show(calibrator, true);
            var e = assertThrows(IllegalStateException.class, () -> calibrator.solve(RIGHT, LEFT, SIZE));
            assertTrue(e.getMessage().contains("swapped"), e.getMessage());
        }
    }

    @Test
    void seesNoBoardInAnEmptyPicture() {
        try (var calibrator = new StereoCalibrator(StereoCalibrator.boardFrom(settings()))) {
            var empty = new Mat(SIZE, CvType.CV_8UC1, new Scalar(128));
            var view = calibrator.look(empty, empty);
            assertEquals(0, view.common());
            assertFalse(view.usable());
            assertThrows(IllegalStateException.class, calibrator::keep);
        }
    }

    @Test
    void refusesAnImpossibleBoard() {
        var bad = settings();
        bad.markerSizeIn = 2;
        assertThrows(IllegalArgumentException.class, () -> StereoCalibrator.boardFrom(bad));
    }
}
