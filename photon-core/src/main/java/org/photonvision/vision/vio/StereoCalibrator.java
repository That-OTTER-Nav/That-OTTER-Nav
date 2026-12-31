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
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.frame.FrameDivisor;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe.FindCornersPipeParams;
import org.photonvision.vision.pipeline.UICalibrationData;

/**
 * Finds how the right camera sits next to the left one, from pictures of a calibration board that
 * both see at once. Each camera's own calibration (Cameras page) is the start: its distortion is
 * kept, its focal lengths and image center are refined on the pairs, for VIO alone.
 */
public class StereoCalibrator implements AutoCloseable {
    /** Corners both cameras have to see. */
    static final int MIN_COMMON_CORNERS = 8;

    /** Enough for a solution, and enough to trust it. */
    public static final int MIN_SNAPSHOTS = 8;

    /** Past this many, more help little. */
    public static final int GOOD_SNAPSHOTS = 20;

    /** An image is divided into this many cells, to see where the board has been. */
    static final int COVERAGE_COLUMNS = 8;

    static final int COVERAGE_ROWS = 5;

    /** The share of the cells to reach: it matters more than the number of snapshots. */
    public static final double GOOD_COVERAGE = 0.85;

    /** How often snapshots that stand out are left out and the rest solved again. */
    private static final int MAX_ROUNDS = 6;

    /** Refined by more than this (share of the focal length or the image's width): not believable. */
    private static final double MAX_REFINEMENT = 0.05;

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

        /** The same distortion with other fx, fy, cx, cy; null: as it is. */
        Lens with(double[] k) {
            return k == null ? this : new Lens(k[0], k[1], k[2], k[3], distortion);
        }
    }

    record Snapshot(Point3[] board, Point[] left, Point[] right) {}

    private final FindCornersPipeParams params;
    private final BoardFinder leftFinder, rightFinder;
    private final List<Snapshot> snapshots = new ArrayList<>();
    private Point[] lastLeft, lastRight;
    private Snapshot current;

    public StereoCalibrator(FindCornersPipeParams params) {
        this.params = params;
        leftFinder = new BoardFinder(params);
        rightFinder = new BoardFinder(params);
    }

    /** Looks for the board in a pair of grayscale images. */
    public View look(Mat left, Mat right) {
        var l = leftFinder.find(left);
        var r = rightFinder.find(right);
        boolean steady = steady(lastLeft, l) && steady(lastRight, r);
        lastLeft = l;
        lastRight = r;
        current = common(params, l, r);
        return new View(count(l), count(r), current.board.length, steady);
    }

    /** The corners that both cameras see. */
    static Snapshot common(FindCornersPipeParams params, Point[] l, Point[] r) {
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
        return new Snapshot(
                board.toArray(new Point3[0]), ls.toArray(new Point[0]), rs.toArray(new Point[0]));
    }

    /** Keeps the pair {@link #look} saw last. */
    public void keep() {
        if (current == null || current.board.length < MIN_COMMON_CORNERS) {
            throw new IllegalStateException("Both cameras have to see the board.");
        }
        add(current);
        current = null;
    }

    void add(Snapshot snapshot) {
        snapshots.add(snapshot);
    }

    public int snapshots() {
        return snapshots.size();
    }

    /**
     * Which cells of an image the board's corners have been in, row by row.
     *
     * @param right the right camera's image, else the left one's
     */
    public boolean[] coverage(boolean right, Size size) {
        var out = new boolean[COVERAGE_COLUMNS * COVERAGE_ROWS];
        for (var s : snapshots) {
            for (var p : right ? s.right : s.left) {
                int column = (int) (p.x * COVERAGE_COLUMNS / size.width);
                int row = (int) (p.y * COVERAGE_ROWS / size.height);
                if (column < 0 || column >= COVERAGE_COLUMNS || row < 0 || row >= COVERAGE_ROWS) continue;
                out[row * COVERAGE_COLUMNS + column] = true;
            }
        }
        return out;
    }

    public void removeLast() {
        if (!snapshots.isEmpty()) snapshots.remove(snapshots.size() - 1);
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
        var out = solve(left, right, size, true);
        return out != null ? out : solve(left, right, size, false);
    }

    /**
     * @param refine the focal lengths and image centers as well
     * @return null if refining them led nowhere
     */
    private VioSettings.StereoCalibration solve(Lens left, Lens right, Size size, boolean refine) {
        List<Snapshot> used = new ArrayList<>(snapshots);
        var solution = solve(used, left, right, size, refine);
        // A snapshot blurred or taken in motion stands out: leave it out and solve again. The worst
        // hide the next worst, so this repeats
        for (int round = 0; round < MAX_ROUNDS; round++) {
            double limit = limit(solution.perSnapshot);
            var kept = new ArrayList<Snapshot>();
            for (int i = 0; i < used.size(); i++) {
                if (solution.perSnapshot[i] <= limit) kept.add(used.get(i));
            }
            if (kept.size() == used.size()
                    || kept.size() < Math.max(MIN_SNAPSHOTS - 2, snapshots.size() / 2)) {
                break;
            }
            used = kept;
            solution = solve(used, left, right, size, refine);
        }
        if (refine
                && !(believable(left, solution.left, size) && believable(right, solution.right, size))) {
            return null;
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
        var out = describe(m, used, solution.left, solution.right, size, solution.rms);
        // What the Cameras page says, to notice when that changes
        out.leftIntrinsics = left.intrinsics();
        out.rightIntrinsics = right.intrinsics();
        if (refine) {
            out.leftRefined = solution.left.intrinsics();
            out.rightRefined = solution.right.intrinsics();
        }
        out.taken = snapshots.size();
        return out;
    }

    /** Errors beyond this stand out from the others (median and median deviation). */
    private static double limit(double[] errors) {
        double middle = median(errors);
        double spread = median(Arrays.stream(errors).map(e -> Math.abs(e - middle)).toArray());
        return Math.max(middle + 3 * 1.4826 * spread, 1.5 * middle);
    }

    private static double median(double[] values) {
        var sorted = values.clone();
        Arrays.sort(sorted);
        int n = sorted.length;
        return (sorted[(n - 1) / 2] + sorted[n / 2]) / 2;
    }

    private static boolean believable(Lens before, Lens after, Size size) {
        return Math.abs(after.fx / before.fx - 1) < MAX_REFINEMENT
                && Math.abs(after.fy / before.fy - 1) < MAX_REFINEMENT
                && Math.abs(after.cx - before.cx) < MAX_REFINEMENT * size.width
                && Math.abs(after.cy - before.cy) < MAX_REFINEMENT * size.width;
    }

    /**
     * What the settings keep of a solution.
     *
     * @param m right to left optical frame, 4x4, row by row
     * @throws IllegalStateException with a message for the user, if the cameras cannot sit like that
     */
    static VioSettings.StereoCalibration describe(
            double[] m, List<Snapshot> used, Lens left, Lens right, Size size, double rms) {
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
        out.rmsPixels = rms;
        out.rowErrorPixels = rowError(used, left, right, size, m);
        out.snapshots = used.size();
        return out;
    }

    private record Solution(
            double[] R, double[] T, Lens left, Lens right, double rms, double[] perSnapshot) {}

    private static Solution solve(
            List<Snapshot> snapshots, Lens left, Lens right, Size size, boolean refine) {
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
        // A few pairs do not show the distortion well: refined too, it gets worse, most of all where
        // the board has not been
        int flags =
                refine
                        ? Calib3d.CALIB_USE_INTRINSIC_GUESS
                                | Calib3d.CALIB_FIX_K1
                                | Calib3d.CALIB_FIX_K2
                                | Calib3d.CALIB_FIX_K3
                                | Calib3d.CALIB_FIX_K4
                                | Calib3d.CALIB_FIX_K5
                                | Calib3d.CALIB_FIX_K6
                                | Calib3d.CALIB_FIX_TANGENT_DIST
                        : Calib3d.CALIB_FIX_INTRINSIC;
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
        var newLeft = refine ? left.with(intrinsics(K1)) : left;
        var newRight = refine ? right.with(intrinsics(K2)) : right;
        for (var m : List.of(K1, D1, K2, D2, R, T, E, F, perView)) m.release();
        board.forEach(Mat::release);
        ls.forEach(Mat::release);
        rs.forEach(Mat::release);
        return new Solution(r, t, newLeft, newRight, rms, each);
    }

    private static double[] intrinsics(Mat k) {
        return new double[] {k.get(0, 0)[0], k.get(1, 1)[0], k.get(0, 2)[0], k.get(1, 2)[0]};
    }

    private static double rowError(
            List<Snapshot> snapshots, Lens left, Lens right, Size size, double[] leftFromRight) {
        Mat K1 = left.matrix(), D1 = left.distortionMat();
        Mat K2 = right.matrix(), D2 = right.distortionMat();
        var R = new Mat(3, 3, CvType.CV_64F);
        var T = new Mat(3, 1, CvType.CV_64F);
        // OpenCV's is left to right: the inverse
        for (int i = 0; i < 3; i++) {
            double t = 0;
            for (int j = 0; j < 3; j++) {
                R.put(i, j, leftFromRight[4 * j + i]);
                t -= leftFromRight[4 * j + i] * leftFromRight[4 * j + 3];
            }
            T.put(i, 0, t);
        }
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
