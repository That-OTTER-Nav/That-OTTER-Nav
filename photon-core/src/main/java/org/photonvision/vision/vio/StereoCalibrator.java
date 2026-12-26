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

import edu.wpi.first.math.Pair;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.core.Size;
import org.opencv.core.TermCriteria;
import org.opencv.imgproc.Imgproc;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.frame.FrameDivisor;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe.FindCornersPipeParams;
import org.photonvision.vision.pipeline.UICalibrationData;

/**
 * Finds how the right camera sits next to the left one, from pictures of a calibration board that
 * both see at once. Each camera's own calibration (Cameras page) is taken as it is.
 */
public class StereoCalibrator implements AutoCloseable {
    /** Corners both cameras have to see. */
    static final int MIN_COMMON_CORNERS = 8;

    /** Enough for a solution, and enough to trust it. */
    public static final int MIN_SNAPSHOTS = 8;

    /** The board moved less than this (px) since the last pair: held still. */
    private static final double STEADY_PIXELS = 1.5;

    /** What the two cameras see now. */
    public record View(int left, int right, int common, boolean steady) {
        public boolean usable() {
            return common >= MIN_COMMON_CORNERS && steady;
        }
    }

    /** One camera's calibration, as OpenCV takes it. */
    public record Lens(double fx, double fy, double cx, double cy, double[] distortion) {
        public static Lens of(CameraCalibrationCoefficients c) {
            var k = c.cameraIntrinsics.data;
            return new Lens(k[0], k[4], k[2], k[5], c.distCoeffs.data);
        }

        Mat matrix() {
            var m = Mat.eye(3, 3, CvType.CV_64F);
            m.put(0, 0, fx, 0, cx, 0, fy, cy, 0, 0, 1);
            return m;
        }

        Mat distortionMat() {
            var m = new Mat(1, distortion.length, CvType.CV_64F);
            m.put(0, 0, distortion);
            return m;
        }

        double[] intrinsics() {
            return new double[] {fx, fy, cx, cy};
        }
    }

    private record Snapshot(Point3[] board, Point[] left, Point[] right) {}

    private final FindCornersPipeParams params;
    private final FindBoardCornersPipe leftPipe = new FindBoardCornersPipe();
    private final FindBoardCornersPipe rightPipe = new FindBoardCornersPipe();
    private final List<Snapshot> snapshots = new ArrayList<>();
    private Point[] lastLeft, lastRight;
    private Snapshot current;

    public StereoCalibrator(FindCornersPipeParams params) {
        this.params = params;
        leftPipe.setParams(params);
        rightPipe.setParams(params);
    }

    /** Looks for the board in a pair of grayscale images. */
    public View look(Mat left, Mat right) {
        var l = find(leftPipe, left);
        var r = find(rightPipe, right);
        var board = new ArrayList<Point3>();
        var ls = new ArrayList<Point>();
        var rs = new ArrayList<Point>();
        int perRow = params.boardWidth() - 1;
        for (int i = 0; i < l.length; i++) {
            if (l[i] == null || r[i] == null) continue;
            // From the corner's number: the pipe measures from the first corner each camera sees
            board.add(new Point3((i % perRow) * params.gridSize(), (i / perRow) * params.gridSize(), 0));
            ls.add(l[i]);
            rs.add(r[i]);
        }
        boolean steady = steady(lastLeft, l) && steady(lastRight, r);
        lastLeft = l;
        lastRight = r;
        current =
                new Snapshot(
                        board.toArray(new Point3[0]), ls.toArray(new Point[0]), rs.toArray(new Point[0]));
        return new View(count(l), count(r), ls.size(), steady);
    }

    /** Keeps the pair {@link #look} saw last. */
    public void keep() {
        if (current == null || current.board.length < MIN_COMMON_CORNERS) {
            throw new IllegalStateException("Both cameras have to see the board.");
        }
        snapshots.add(current);
        current = null;
    }

    public int snapshots() {
        return snapshots.size();
    }

    public void removeLast() {
        if (!snapshots.isEmpty()) snapshots.remove(snapshots.size() - 1);
    }

    private Point[] find(FindBoardCornersPipe pipe, Mat gray) {
        var out = new Point[(params.boardWidth() - 1) * (params.boardHeight() - 1)];
        var in = new Mat();
        var drawn = new Mat();
        // The pipe takes color and draws on its output
        Imgproc.cvtColor(gray, in, Imgproc.COLOR_GRAY2BGR);
        in.copyTo(drawn);
        var result = pipe.run(Pair.of(in, drawn)).output;
        if (result != null) {
            var points = result.imagePoints.toArray();
            var levels = result.levels.toArray();
            for (int i = 0; i < out.length && i < points.length; i++) {
                if (levels[i] >= 0) out[i] = points[i];
            }
            result.release();
        }
        in.release();
        drawn.release();
        return out;
    }

    private static int count(Point[] points) {
        return (int) Arrays.stream(points).filter(p -> p != null).count();
    }

    private static boolean steady(Point[] before, Point[] now) {
        if (before == null) return false;
        double sum = 0;
        int n = 0;
        for (int i = 0; i < now.length; i++) {
            if (before[i] == null || now[i] == null) continue;
            sum += Math.hypot(before[i].x - now[i].x, before[i].y - now[i].y);
            n++;
        }
        return n >= MIN_COMMON_CORNERS && sum / n < STEADY_PIXELS;
    }

    /**
     * Solves from the snapshots kept.
     *
     * @throws IllegalStateException with a message for the user, if there is no usable solution
     */
    public VioSettings.StereoCalibration solve(Lens left, Lens right, Size size) {
        if (snapshots.size() < MIN_SNAPSHOTS) {
            throw new IllegalStateException(
                    "Take at least " + MIN_SNAPSHOTS + " snapshots first (" + snapshots.size() + " so far).");
        }
        var used = new ArrayList<>(snapshots);
        var solution = solve(used, left, right, size);
        // A snapshot blurred or taken in motion stands out: leave it out and solve again
        double[] sorted = solution.perSnapshot.clone();
        Arrays.sort(sorted);
        double limit = Math.max(3 * sorted[sorted.length / 2], 0.3);
        var kept = new ArrayList<Snapshot>();
        for (int i = 0; i < used.size(); i++) {
            if (solution.perSnapshot[i] <= limit) kept.add(used.get(i));
        }
        if (kept.size() < used.size() && kept.size() >= MIN_SNAPSHOTS / 2) {
            used = kept;
            solution = solve(used, left, right, size);
        }

        // Right to left camera: the inverse of OpenCV's left to right
        double[] r = solution.R, t = solution.T;
        var m = new double[16];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                m[4 * i + j] = r[3 * j + i];
                m[4 * i + 3] -= r[3 * j + i] * t[j];
            }
        }
        m[15] = 1;
        double x = m[3], y = m[7], z = m[11];
        double baseline = Math.sqrt(x * x + y * y + z * z);
        if (Math.abs(x) < 0.8 * baseline) {
            throw new IllegalStateException(
                    "The cameras have to sit side by side, looking the same way.");
        }
        if (x < 0) {
            throw new IllegalStateException(
                    "Left and right are swapped: exchange the two cameras in the setup and try again.");
        }

        var out = new VioSettings.StereoCalibration();
        out.width = (int) size.width;
        out.height = (int) size.height;
        out.leftIntrinsics = left.intrinsics();
        out.rightIntrinsics = right.intrinsics();
        out.leftFromRight = m;
        out.baselineMeters = baseline;
        out.rmsPixels = solution.rms;
        out.rowErrorPixels = rowError(used, left, right, size, solution);
        out.snapshots = used.size();
        return out;
    }

    private record Solution(double[] R, double[] T, double rms, double[] perSnapshot) {}

    private static Solution solve(List<Snapshot> snapshots, Lens left, Lens right, Size size) {
        var board = new ArrayList<Mat>();
        var ls = new ArrayList<Mat>();
        var rs = new ArrayList<Mat>();
        for (var s : snapshots) {
            board.add(new MatOfPoint3f(s.board));
            ls.add(new MatOfPoint2f(s.left));
            rs.add(new MatOfPoint2f(s.right));
        }
        Mat K1 = left.matrix(), D1 = left.distortionMat();
        Mat K2 = right.matrix(), D2 = right.distortionMat();
        Mat R = new Mat(), T = new Mat(), E = new Mat(), F = new Mat(), perView = new Mat();
        int flags = Calib3d.CALIB_FIX_INTRINSIC;
        if (Math.max(left.distortion.length, right.distortion.length) >= 8) {
            flags |= Calib3d.CALIB_RATIONAL_MODEL;
        }
        double rms =
                Calib3d.stereoCalibrateExtended(
                        board,
                        ls,
                        rs,
                        K1,
                        D1,
                        K2,
                        D2,
                        size,
                        R,
                        T,
                        E,
                        F,
                        new ArrayList<>(),
                        new ArrayList<>(),
                        perView,
                        flags,
                        new TermCriteria(TermCriteria.COUNT + TermCriteria.EPS, 100, 1e-7));
        var r = new double[9];
        var t = new double[3];
        R.get(0, 0, r);
        T.get(0, 0, t);
        var each = new double[snapshots.size()];
        for (int i = 0; i < each.length; i++) {
            each[i] = Math.max(perView.get(i, 0)[0], perView.get(i, 1)[0]);
        }
        for (var m : List.of(K1, D1, K2, D2, R, T, E, F, perView)) m.release();
        board.forEach(Mat::release);
        ls.forEach(Mat::release);
        rs.forEach(Mat::release);
        return new Solution(r, t, rms, each);
    }

    private static double rowError(
            List<Snapshot> snapshots, Lens left, Lens right, Size size, Solution s) {
        Mat K1 = left.matrix(), D1 = left.distortionMat();
        Mat K2 = right.matrix(), D2 = right.distortionMat();
        var R = new Mat(3, 3, CvType.CV_64F);
        var T = new Mat(3, 1, CvType.CV_64F);
        R.put(0, 0, s.R);
        T.put(0, 0, s.T);
        Mat R1 = new Mat(), R2 = new Mat(), P1 = new Mat(), P2 = new Mat(), Q = new Mat();
        Calib3d.stereoRectify(
                K1, D1, K2, D2, size, R, T, R1, R2, P1, P2, Q, Calib3d.CALIB_ZERO_DISPARITY, 0);
        double sum = 0;
        int n = 0;
        for (var snapshot : snapshots) {
            var l = new MatOfPoint2f();
            var r = new MatOfPoint2f();
            var lIn = new MatOfPoint2f(snapshot.left);
            var rIn = new MatOfPoint2f(snapshot.right);
            Calib3d.undistortPoints(lIn, l, K1, D1, R1, P1);
            Calib3d.undistortPoints(rIn, r, K2, D2, R2, P2);
            Point[] a = l.toArray(), b = r.toArray();
            for (int i = 0; i < a.length; i++) {
                sum += (a[i].y - b[i].y) * (a[i].y - b[i].y);
                n++;
            }
            for (var m : List.of(l, r, lIn, rIn)) m.release();
        }
        for (var m : List.of(K1, D1, K2, D2, R, T, R1, R2, P1, P2, Q)) m.release();
        return Math.sqrt(sum / n);
    }

    /** Board settings as the web UI sends them (sizes in inches). */
    public static FindCornersPipeParams boardFrom(UICalibrationData d) {
        if (d.patternWidth < 3 || d.patternHeight < 3 || !(d.squareSizeIn > 0)) {
            throw new IllegalArgumentException("Check the board's size.");
        }
        if (d.boardType == UICalibrationData.BoardType.CHARUCOBOARD
                && !(d.markerSizeIn > 0 && d.markerSizeIn < d.squareSizeIn)) {
            throw new IllegalArgumentException("A marker has to be smaller than a square.");
        }
        return new FindCornersPipeParams(
                d.patternHeight,
                d.patternWidth,
                d.boardType,
                d.tagFamily,
                d.squareSizeIn * 0.0254,
                d.markerSizeIn * 0.0254,
                FrameDivisor.NONE,
                d.useOldPattern);
    }

    @Override
    public void close() {
        snapshots.clear();
        current = null;
    }
}
