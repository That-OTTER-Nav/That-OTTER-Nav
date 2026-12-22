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
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.util.Units;
import java.io.File;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.core.Size;
import org.opencv.core.TermCriteria;
import org.opencv.imgcodecs.Imgcodecs;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.configuration.ConfigManager;
import org.photonvision.common.util.TestUtils;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.camera.QuirkyCamera;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameDivisor;
import org.photonvision.vision.frame.FrameStaticProperties;
import org.photonvision.vision.frame.FrameThresholdType;
import org.photonvision.vision.opencv.CVMat;
import org.photonvision.vision.pipeline.Calibrate3dPipeline;
import org.photonvision.vision.pipeline.UICalibrationData.BoardType;
import org.photonvision.vision.pipeline.UICalibrationData.TagFamily;

/**
 * Reference results for camera calibration (OpenCV and mrcal) on the checked-in board image sets.
 *
 * <p>Two kinds of checks:
 *
 * <ul>
 *   <li>Golden: intrinsics, projection behavior and RMS must match {@code
 *       test-resources/golden/calibration/*.json}. Distortion coefficients are compared through
 *       what they do (where rays project to across the image), not one by one, because individual
 *       high-order terms are poorly conditioned.
 *   <li>Sanity (independent of the stored files): square pixels, principal point near center, a
 *       plausible RMS, mrcal (more parameters, outlier rejection) fitting at least as well as
 *       OpenCV, and the same camera mode giving consistent focal lengths across datasets.
 * </ul>
 */
public class CalibrationGoldenTest {
    private static final String SUITE = "calibration";

    enum Dataset {
        SQUARES_LIFECAM_480(
                "lifecam/2024-01-02_lifecam_480", 640, 480, 11, BoardType.CHESSBOARD, false),
        SQUARES_LIFECAM_1280(
                "lifecam/2024-01-02_lifecam_1280", 1280, 720, 11, BoardType.CHESSBOARD, false),
        CHARUCO_LIFECAM_480(
                "lifecam/2024-05-07_lifecam_480", 640, 480, 8, BoardType.CHARUCOBOARD, false),
        CHARUCO_LIFECAM_1280(
                "lifecam/2024-05-07_lifecam_1280", 1280, 720, 8, BoardType.CHARUCOBOARD, false),
        CHARUCO_OLDPATTERN_LIFECAM_480(
                "lifecam/2024-06-19_lifecam_480_Old_Pattern", 640, 480, 8, BoardType.CHARUCOBOARD, true),
        CHARUCO_OLDPATTERN_LIFECAM_1280(
                "lifecam/2024-06-19_lifecam_1280_Old_Pattern", 1280, 720, 8, BoardType.CHARUCOBOARD, true);

        final String path;
        final int width, height, boardSize;
        final BoardType boardType;
        final boolean oldPattern;

        Dataset(String path, int w, int h, int board, BoardType type, boolean oldPattern) {
            this.path = path;
            this.width = w;
            this.height = h;
            this.boardSize = board;
            this.boardType = type;
            this.oldPattern = oldPattern;
        }
    }

    /** Stored reference result. {@code dist} is kept for humans; it is compared via projection. */
    public record Reference(
            String dataset,
            String solver,
            int width,
            int height,
            int observations,
            double fx,
            double fy,
            double cx,
            double cy,
            double[] dist,
            double rms) {}

    record Key(Dataset dataset, boolean mrcal) {
        String solver() {
            return mrcal ? "mrcal" : "opencv";
        }

        String fileName() {
            return dataset.name().toLowerCase() + "_" + solver() + ".json";
        }

        @Override
        public String toString() {
            return dataset + " " + solver();
        }
    }

    private static final Map<Key, Reference> RESULTS = new LinkedHashMap<>();

    @BeforeAll
    public static void calibrateAll() throws java.io.IOException {
        LoadJNI.loadLibraries();
        LoadJNI.forceLoad(LoadJNI.JNITypes.MRCAL);
        for (Dataset d : Dataset.values()) {
            for (boolean mrcal : new boolean[] {true, false}) {
                RESULTS.put(new Key(d, mrcal), calibrate(d, mrcal));
            }
        }
    }

    static Stream<Key> keys() {
        List<Key> keys = new ArrayList<>();
        for (Dataset d : Dataset.values()) {
            keys.add(new Key(d, true));
            keys.add(new Key(d, false));
        }
        return keys.stream();
    }

    private static Reference calibrate(Dataset d, boolean mrcal) {
        Path base =
                d.boardType == BoardType.CHESSBOARD
                        ? TestUtils.getSquaresBoardImagesPath()
                        : TestUtils.getCharucoBoardImagesPath();
        File[] files = base.resolve(d.path).toFile().listFiles(File::isFile);
        assertNotNull(files, "missing dataset " + d.path);
        Arrays.sort(files); // deterministic order

        Size res = new Size(d.width, d.height);
        var pipe = new Calibrate3dPipeline(10);
        var s = pipe.getSettings();
        s.boardType = d.boardType;
        s.markerSize = Units.inchesToMeters(0.75);
        s.tagFamily = TagFamily.Dict_4X4_1000;
        s.resolution = res;
        s.boardHeight = d.boardSize;
        s.boardWidth = d.boardSize;
        s.gridSize = Units.inchesToMeters(1);
        s.streamingFrameDivisor = FrameDivisor.NONE;
        s.useMrCal = mrcal;
        s.useOldPattern = d.oldPattern;

        for (File f : files) {
            pipe.takeSnapshot();
            var frame =
                    new Frame(
                            0,
                            new CVMat(Imgcodecs.imread(f.getAbsolutePath())),
                            new CVMat(),
                            FrameThresholdType.NONE,
                            new FrameStaticProperties(d.width, d.height, 67, null));
            pipe.run(frame, QuirkyCamera.DefaultCamera).release();
            frame.release();
        }
        CameraCalibrationCoefficients cal =
                pipe.tryCalibration(
                        ConfigManager.getInstance().getCalibrationImageSavePathWithRes(res, "Golden_Test"));
        pipe.finishCalibration();
        assertNotNull(cal, d + " " + (mrcal ? "mrcal" : "opencv") + ": calibration failed");

        double sq = 0;
        long n = 0;
        for (var obs : cal.getObservations()) {
            for (var e : obs.reprojectionErrors) sq += e.x * e.x + e.y * e.y;
            n += obs.reprojectionErrors.size();
        }
        double[] k = cal.cameraIntrinsics.data;
        double[] dist = Arrays.stream(cal.distCoeffs.data).map(GoldenSnapshot::round9).toArray();
        return new Reference(
                d.name(),
                mrcal ? "mrcal" : "opencv",
                d.width,
                d.height,
                cal.getObservations().size(),
                GoldenSnapshot.round(k[0]),
                GoldenSnapshot.round(k[4]),
                GoldenSnapshot.round(k[2]),
                GoldenSnapshot.round(k[5]),
                dist,
                GoldenSnapshot.round(Math.sqrt(sq / n)));
    }

    // ---- golden comparison ----

    /**
     * Max pixel distance between where the two models project the same rays, over 80% of the image.
     */
    static double maxProjectionDiffPx(Reference e, Reference a) {
        // Rays from a pixel grid through the expected model, then projected through both models.
        // Both projections share the same (slightly imperfect) undistortion, so its residual cancels.
        List<Point> grid = new ArrayList<>();
        for (int i = 0; i <= 8; i++) {
            for (int j = 0; j <= 6; j++) {
                grid.add(new Point(e.width * (0.1 + 0.8 * i / 8.0), e.height * (0.1 + 0.8 * j / 6.0)));
            }
        }
        Mat kE = intrinsics(e), kA = intrinsics(a);
        var dE = new MatOfDouble(e.dist);
        var dA = new MatOfDouble(a.dist);
        var src = new MatOfPoint2f(grid.toArray(new Point[0]));
        var norm = new MatOfPoint2f();
        Calib3d.undistortPointsIter(
                src,
                norm,
                kE,
                dE,
                new Mat(),
                new Mat(),
                new TermCriteria(TermCriteria.COUNT | TermCriteria.EPS, 200, 1e-12));
        List<Point3> rays = new ArrayList<>();
        for (Point p : norm.toArray()) rays.add(new Point3(p.x, p.y, 1));
        var obj = new MatOfPoint3f(rays.toArray(new Point3[0]));
        var pE = new MatOfPoint2f();
        var pA = new MatOfPoint2f();
        var zero = new MatOfDouble(0, 0, 0);
        Calib3d.projectPoints(obj, zero, zero, kE, dE, pE);
        Calib3d.projectPoints(obj, zero, zero, kA, dA, pA);
        Point[] xe = pE.toArray(), xa = pA.toArray();
        double max = 0;
        for (int i = 0; i < xe.length; i++)
            max = Math.max(max, Math.hypot(xe[i].x - xa[i].x, xe[i].y - xa[i].y));
        for (Mat m : new Mat[] {kE, kA, dE, dA, src, norm, obj, pE, pA, zero}) m.release();
        return max;
    }

    private static Mat intrinsics(Reference r) {
        var m = new Mat(3, 3, org.opencv.core.CvType.CV_64F);
        m.put(0, 0, r.fx, 0, r.cx, 0, r.fy, r.cy, 0, 0, 1);
        return m;
    }

    static List<String> compare(Reference e, Reference a) {
        List<String> d = new ArrayList<>();
        if (e.observations() != a.observations()) {
            d.add("observations: expected " + e.observations() + ", got " + a.observations());
        }
        double px = 0.5; // pixels
        GoldenFiles.compareNumber(d, "fx", e.fx(), a.fx(), px);
        GoldenFiles.compareNumber(d, "fy", e.fy(), a.fy(), px);
        GoldenFiles.compareNumber(d, "cx", e.cx(), a.cx(), px);
        GoldenFiles.compareNumber(d, "cy", e.cy(), a.cy(), px);
        GoldenFiles.compareNumber(d, "rms", e.rms(), a.rms(), 0.01);
        if (e.dist().length != a.dist().length) {
            d.add("dist: expected " + e.dist().length + " coefficients, got " + a.dist().length);
        } else {
            double diff = maxProjectionDiffPx(e, a);
            if (diff > px)
                d.add(String.format("projection: rays land up to %.3f px apart (tol %.1f)", diff, px));
        }
        return d;
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("keys")
    public void matchesGolden(Key key) {
        GoldenFiles.assertMatches(
                GoldenFiles.goldenDir(SUITE).resolve(key.fileName()),
                RESULTS.get(key),
                Reference.class,
                CalibrationGoldenTest::compare);
    }

    @Test
    public void projectionComparisonDetectsChanges() {
        // Guard for the comparator itself: identical models match, a 1% focal change or a small k1
        // change does not.
        var r = RESULTS.get(new Key(Dataset.SQUARES_LIFECAM_480, false));
        assertEquals(0, maxProjectionDiffPx(r, r), 1e-6);
        var scaled =
                new Reference(
                        r.dataset(),
                        r.solver(),
                        r.width(),
                        r.height(),
                        r.observations(),
                        r.fx() * 1.01,
                        r.fy() * 1.01,
                        r.cx(),
                        r.cy(),
                        r.dist(),
                        r.rms());
        assertTrue(maxProjectionDiffPx(r, scaled) > 1, "1% focal change");
        double[] dist = r.dist().clone();
        dist[0] += 0.01;
        var warped =
                new Reference(
                        r.dataset(),
                        r.solver(),
                        r.width(),
                        r.height(),
                        r.observations(),
                        r.fx(),
                        r.fy(),
                        r.cx(),
                        r.cy(),
                        dist,
                        r.rms());
        assertTrue(maxProjectionDiffPx(r, warped) > 0.5, "k1 + 0.01");
    }

    // ---- sanity checks that do not depend on stored files ----

    @ParameterizedTest(name = "{0}")
    @MethodSource("keys")
    public void resultIsPhysicallyPlausible(Key key) {
        var r = RESULTS.get(key);
        assertEquals(1, r.fx() / r.fy(), 0.01, "square pixels (fx/fy)");
        // Within 12% of center: this LifeCam's optical center sits consistently ~7-10% above the
        // image center at 1280x720 (cy 325-351 vs 360) in every dataset and with both solvers.
        assertEquals(r.width() / 2.0, r.cx(), 0.12 * r.width() / 2.0, "cx near center");
        assertEquals(r.height() / 2.0, r.cy(), 0.12 * r.height() / 2.0, "cy near center");
        assertTrue(r.rms() > 0.05 && r.rms() < 2.5, "RMS " + r.rms() + " px");
        assertTrue(r.observations() >= 10, "observations " + r.observations());
        // The LifeCam HD-3000's 68.5 deg FOV is diagonal; horizontal comes out ~49-59 deg here.
        double hfov = Math.toDegrees(2 * Math.atan(r.width() / (2 * r.fx())));
        assertTrue(hfov > 45 && hfov < 75, "horizontal FOV " + hfov + " deg");
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("keys")
    public void mrcalFitsAtLeastAsWellAsOpencvAndAgrees(Key key) {
        if (!key.mrcal()) return;
        var m = RESULTS.get(key);
        var o = RESULTS.get(new Key(key.dataset(), false));
        assertTrue(m.rms() <= o.rms(), "mrcal RMS " + m.rms() + " vs OpenCV " + o.rms());
        assertEquals(1, m.fx() / o.fx(), 0.04, "mrcal vs OpenCV fx");
    }

    @Test
    public void sameCameraModeIsConsistentAcrossDatasets() {
        // Three datasets from the same LifeCam on different days: mrcal focal lengths agree within 4%.
        for (int width : new int[] {640, 1280}) {
            double min = Double.MAX_VALUE, max = 0;
            for (var e : RESULTS.entrySet()) {
                if (!e.getKey().mrcal() || e.getValue().width() != width) continue;
                min = Math.min(min, e.getValue().fx());
                max = Math.max(max, e.getValue().fx());
            }
            assertTrue(max / min < 1.04, width + " px wide: fx spread " + min + " .. " + max);
        }
    }
}
