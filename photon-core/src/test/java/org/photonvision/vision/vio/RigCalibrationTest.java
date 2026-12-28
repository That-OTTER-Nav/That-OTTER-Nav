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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.io.IOException;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.LoadJNI.JNITypes;

/** Calibrates from rendered pictures of a board in front of which the rig is carried by hand. */
public class RigCalibrationTest {
    private static final Transform3d IMU_TO_CAMERA =
            new Transform3d(new Translation3d(0.08, 0.04, 0.05), new Rotation3d(0.02, -0.1, 0.05));

    /** The board's center, its face turned to the rig, which looks along x. */
    private static final Translation3d BOARD = new Translation3d(0.62, -0.03, 1.03);

    private static final double OFFSET = 0.008; // image time - stamp

    private long nextImu = 1_000_000_000L;

    @BeforeAll
    static void load() throws IOException {
        StereoCalibratorTest.load();
        LoadJNI.forceLoad(JNITypes.VIO);
    }

    private static VioSettings settings(VioSettings.Mode mode) {
        var s = new VioSettings();
        s.leftCamera = "L";
        s.rightCamera = "R";
        s.mode = mode;
        // Off by a few degrees and centimeters
        s.imuToCamera =
                new VioSettings.Mount(
                        IMU_TO_CAMERA.plus(
                                new Transform3d(0.03, -0.03, 0.02, new Rotation3d(0.1, -0.08, 0.1))));
        return s;
    }

    private static RigCalibration calibration(VioSettings s) throws IOException {
        return new RigCalibration(
                s,
                StereoCalibrator.boardFrom(StereoCalibratorTest.settings()),
                StereoCalibratorTest.LEFT,
                StereoCalibratorTest.RIGHT,
                StereoCalibratorTest.SIZE);
    }

    /** The IMU in the world. */
    private static Pose3d path(double t) {
        return new Pose3d(
                0.08 * Math.sin(1.7 * t),
                0.10 * Math.sin(1.3 * t + 1),
                1 + 0.08 * Math.sin(2.1 * t),
                new Rotation3d(
                        0.3 * Math.sin(1.9 * t), 0.2 * Math.sin(1.4 * t + 0.6), 0.2 * Math.sin(1.1 * t)));
    }

    private void feedImu(RigCalibration to, long until) {
        double h = 1e-3;
        for (; nextImu <= until; nextImu += 5_000_000) {
            double t = nextImu * 1e-9;
            Pose3d a = path(t - h), b = path(t), c = path(t + h);
            var w = c.getRotation().minus(a.getRotation()).getQuaternion().toRotationVector().div(2 * h);
            var f =
                    c.getTranslation()
                            .plus(a.getTranslation())
                            .minus(b.getTranslation().times(2))
                            .div(h * h)
                            .plus(new Translation3d(0, 0, 9.80665))
                            .rotateBy(b.getRotation().unaryMinus());
            to.addImu(
                    new long[] {nextImu},
                    new double[] {w.get(0), w.get(1), w.get(2), f.getX(), f.getY(), f.getZ()});
        }
    }

    private static void show(RigCalibration to, long stamp) throws IOException {
        var camera = path(stamp * 1e-9 + OFFSET).transformBy(IMU_TO_CAMERA);
        var seen = new Pose3d(BOARD, new Rotation3d()).relativeTo(camera);
        // To optical axes: x right, y down, z forward
        var turn = seen.getRotation().getQuaternion().toRotationVector();
        var pair =
                StereoCalibratorTest.pair(
                        new double[] {-turn.get(1), -turn.get(2), turn.get(0)},
                        new double[] {-seen.getY(), -seen.getZ(), seen.getX()});
        to.add(stamp, pair[0], pair[1]);
        for (var m : pair) m.release();
    }

    private void record(RigCalibration to, double seconds, boolean withImu)
            throws IOException, InterruptedException {
        for (long t = 1_200_000_000L; t < 1_200_000_000L + seconds * 1e9; t += 66_666_667) {
            if (withImu) feedImu(to, t + 150_000_000);
            show(to, t);
            assertEquals(RigCalibration.State.RECORDING, to.state());
        }
        assertEquals(true, to.status().get("leftUsable"));
        assertEquals(true, to.status().get("rightUsable"));
        to.finish();
        for (int i = 0; i < 1200 && to.state() == RigCalibration.State.SOLVING; i++) Thread.sleep(50);
        assertEquals(RigCalibration.State.DONE, to.state(), to.status().toString());
    }

    @Test
    void findsTheCamerasTheImuAndTheTimeOffset() throws Exception {
        var s = settings(VioSettings.Mode.CAMERAS_AND_IMU);
        var rig = calibration(s);
        assertThrows(IllegalStateException.class, () -> rig.apply(s));
        record(rig, 14, true);
        assertEquals("", rig.status().get("message"));
        rig.apply(s);

        assertEquals("L", s.stereo.leftCamera);
        assertEquals(800, s.stereo.width);
        assertEquals(0.12, s.stereo.baselineMeters, 5e-4);
        assertTrue(s.stereo.rmsPixels < 0.4, "rms " + s.stereo.rmsPixels);
        assertTrue(s.stereo.rowErrorPixels < 0.4, "rows " + s.stereo.rowErrorPixels);
        var off = s.imuToCamera.toTransform().plus(IMU_TO_CAMERA.inverse());
        assertEquals(0, off.getTranslation().getNorm(), 0.015);
        assertEquals(0, off.getRotation().getAngle(), 0.006);
        assertEquals(1e3 * OFFSET, s.imuCalibration.timeOffsetMs, 0.7);
        for (double sigma : s.imuCalibration.positionSigmaMeters) {
            assertTrue(sigma > 0 && sigma < RigCalibration.MAX_POSITION_SIGMA, "sigma " + sigma);
        }
    }

    @Test
    void findsTheCamerasWithoutAnImu() throws Exception {
        // None comes, though the settings use one
        var s = settings(VioSettings.Mode.CAMERAS_AND_IMU);
        var before = s.imuToCamera;
        var rig = calibration(s);
        record(rig, 5, false);
        assertTrue(rig.status().get("message").toString().contains("No IMU readings"));
        rig.apply(s);
        assertEquals(0.12, s.stereo.baselineMeters, 1e-3);
        assertEquals(before, s.imuToCamera);
        assertNull(s.imuCalibration);

        // None is used
        s.mode = VioSettings.Mode.CAMERAS_ONLY;
        var cameras = calibration(s);
        record(cameras, 5, false);
        assertEquals("", cameras.status().get("message"));
        assertEquals(false, cameras.status().get("usesImu"));
    }

    @Test
    void saysWhenNothingWasSeen() throws Exception {
        var rig = calibration(settings(VioSettings.Mode.CAMERAS_AND_IMU));
        rig.finish();
        for (int i = 0; i < 200 && rig.state() == RigCalibration.State.SOLVING; i++) Thread.sleep(50);
        assertEquals(RigCalibration.State.FAILED, rig.state());
        assertFalse(rig.status().get("message").toString().isEmpty());
        assertThrows(IllegalStateException.class, () -> rig.apply(new VioSettings()));

        var canceled = calibration(settings(VioSettings.Mode.CAMERAS_AND_IMU));
        canceled.close();
        canceled.addImu(new long[] {1}, new double[6]);
        show(canceled, 1_200_000_000L);
        assertEquals(RigCalibration.State.FAILED, canceled.state());
    }
}
