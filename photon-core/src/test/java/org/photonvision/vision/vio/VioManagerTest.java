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
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;
import java.util.function.Predicate;
import java.util.zip.ZipInputStream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.CleanupMode;
import org.junit.jupiter.api.io.TempDir;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgcodecs.Imgcodecs;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.configuration.ConfigManager;
import org.photonvision.common.util.math.MathUtils;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.calibration.CameraLensModel;
import org.photonvision.vision.calibration.JsonMatOfDouble;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameStaticProperties;
import org.photonvision.vision.frame.FrameThresholdType;
import org.photonvision.vision.opencv.CVMat;
import org.photonvision.vision.pipeline.UICalibrationData;
import org.photonvision.vision.stereo.EurocStereoReplay;
import org.photonvision.vision.stereo.TimingPerturbation;

/**
 * From the cameras' frames to a saved calibration and a running estimator, as the web UI does it.
 */
public class VioManagerTest {
    private static final VioManager manager = VioManager.getInstance();
    private long sequence = 0;

    @BeforeAll
    static void load(@TempDir(cleanup = CleanupMode.NEVER) Path logs) {
        LoadJNI.loadLibraries();
        StereoCalibratorTest.load();
        ConfigManager.getInstance().load();
        manager.setLogFolder(logs);
        manager.start();
    }

    @BeforeEach
    void chooseCameras() {
        ConfigManager.getInstance().getConfig().setVioSettings(new VioSettings());
        manager.updateSettings(settings(false));
    }

    @AfterEach
    void off() {
        manager.cancelCalibration();
        ConfigManager.getInstance().getConfig().setVioSettings(new VioSettings());
        manager.updateSettings(new VioSettings());
    }

    private static VioSettings settings(boolean enabled) {
        var s = new VioSettings();
        s.leftCamera = "L";
        s.rightCamera = "R";
        s.useTags = false;
        s.enabled = enabled;
        return s;
    }

    static CameraCalibrationCoefficients calibration(StereoCalibrator.Lens lens) {
        return new CameraCalibrationCoefficients(
                StereoCalibratorTest.SIZE,
                new JsonMatOfDouble(
                        3, 3, new double[] {lens.fx(), 0, lens.cx(), 0, lens.fy(), lens.cy(), 0, 0, 1}),
                new JsonMatOfDouble(1, 5, lens.distortion()),
                new double[0],
                List.of(),
                new Size(),
                1,
                CameraLensModel.LENSMODEL_OPENCV);
    }

    private void send(String camera, Mat gray, StereoCalibrator.Lens lens, long stamp) {
        var frame =
                new Frame(
                        sequence,
                        new CVMat(gray.clone()),
                        new CVMat(),
                        FrameThresholdType.NONE,
                        stamp,
                        new FrameStaticProperties(
                                gray.cols(), gray.rows(), 70, lens == null ? null : calibration(lens)));
        manager.onFrame(camera, frame);
        frame.release();
    }

    /** Shows the pair until the status is as wanted. */
    private Map<String, Object> showUntil(
            Mat[] pair, boolean calibrated, Predicate<Map<String, Object>> wanted)
            throws InterruptedException {
        for (int i = 0; i < 300; i++) {
            long now = MathUtils.wpiNanoTime();
            sequence++;
            send("L", pair[0], calibrated ? StereoCalibratorTest.LEFT : null, now);
            send("R", pair[1], calibrated ? StereoCalibratorTest.RIGHT : null, now + 400_000);
            Thread.sleep(30);
            var status = manager.status();
            if (wanted.test(status)) return status;
        }
        throw new AssertionError("never happened; at the end: " + manager.status());
    }

    @SuppressWarnings("unchecked")
    private static int snapshots(Map<String, Object> status) {
        return (int) ((Map<String, Object>) status.get("stereo")).get("snapshots");
    }

    private static Map<?, ?> frame(Map<String, Object> status) {
        return status.get("frame") instanceof Map<?, ?> f ? f : Map.of("fieldPoseId", 0);
    }

    private static boolean warns(Map<String, Object> status, String text) {
        return ((List<?>) status.get("warnings")).stream().anyMatch(w -> w.toString().contains(text));
    }

    @Test
    void calibratesThenRuns() throws InterruptedException {
        var pictures = StereoCalibratorTest.pictures();
        manager.updateSettings(settings(true));
        assertEquals("RUNNING", manager.status().get("activity"));
        showUntil(pictures.get(0), true, s -> warns(s, "no stereo calibration"));

        manager.startStereoCalibration(StereoCalibratorTest.settings());
        assertEquals("STEREO_CALIBRATION", manager.status().get("activity"));
        assertThrows(IllegalStateException.class, manager::finishStereoCalibration);
        for (int i = 0; i < pictures.size(); i++) {
            int wanted = i + 1;
            manager.takeStereoSnapshot();
            showUntil(pictures.get(i), true, s -> snapshots(s) == wanted);
        }
        manager.finishStereoCalibration();
        var stereo = ConfigManager.getInstance().getConfig().getVioSettings().stereo;
        assertEquals(0.12, stereo.baselineMeters, 5e-4);
        assertEquals("L", stereo.leftCamera);

        // Back to running, now with a result
        var status = showUntil(pictures.get(0), true, s -> s.containsKey("frame"));
        assertEquals("RUNNING", status.get("activity"));
        var frame = (Map<?, ?>) status.get("frame");
        assertEquals("running", frame.get("status"));
        assertNotNull(frame.get("pose"));
        assertEquals(false, frame.get("onField"));

        // Robot code says where the robot is
        manager.onFieldPose(
                new FieldPose(99, MathUtils.wpiNanoTime(), new double[] {3, 2, 0, 0, 0, 0, 1}, 0.05, 0.02));
        status = showUntil(pictures.get(0), true, s -> frame(s).get("fieldPoseId").equals(99));
        assertEquals(true, frame(status).get("onField"));
        var pose = (List<?>) frame(status).get("pose");
        assertEquals(3, (double) pose.get(0), 0.02);
        assertEquals(2, (double) pose.get(1), 0.02);
        assertEquals(1, Math.abs((double) pose.get(6)), 0.01);

        // Saving the form keeps the calibration, whatever the browser sends for it
        manager.updateSettings(settings(true));
        assertNotNull(ConfigManager.getInstance().getConfig().getVioSettings().stereo);
    }

    @Test
    void calibratesTheRig() throws InterruptedException {
        var pictures = StereoCalibratorTest.pictures();
        var chessboard = StereoCalibratorTest.settings();
        chessboard.boardType = UICalibrationData.BoardType.CHESSBOARD;
        assertThrows(IllegalArgumentException.class, () -> manager.startRigCalibration(chessboard));

        manager.startRigCalibration(StereoCalibratorTest.settings());
        assertEquals("RIG_CALIBRATION", manager.status().get("activity"));
        assertThrows(IllegalStateException.class, manager::finishRigCalibration);
        for (int i = 0; i < pictures.size(); i++) {
            int wanted = i + 1;
            showUntil(
                    pictures.get(i),
                    true,
                    s -> rig(s).get("stereoViews") instanceof Integer n && n >= wanted);
        }
        assertThrows(IllegalStateException.class, manager::applyRigCalibration);
        manager.finishRigCalibration();
        showUntil(pictures.get(0), true, s -> "DONE".equals(rig(s).get("state")));
        assertNull(ConfigManager.getInstance().getConfig().getVioSettings().stereo);
        manager.applyRigCalibration();
        assertEquals("OFF", manager.status().get("activity"));
        var stereo = ConfigManager.getInstance().getConfig().getVioSettings().stereo;
        assertEquals(0.12, stereo.baselineMeters, 1e-3);
        assertEquals("R", stereo.rightCamera);
    }

    @Test
    void learnsWhichWayIsUp() throws InterruptedException {
        assertThrows(IllegalStateException.class, manager::startLevelCalibration); // No IMU
        var s = settings(false);
        s.mode = VioSettings.Mode.CAMERAS_AND_IMU;
        s.imuPreset = "pigeon2";
        s.robotToCamera.x = 0.2;
        manager.updateSettings(s);
        assertThrows(IllegalStateException.class, manager::startLevelCalibration); // No stereo

        var pictures = StereoCalibratorTest.pictures();
        manager.startStereoCalibration(StereoCalibratorTest.settings());
        for (int i = 0; i < pictures.size(); i++) {
            int wanted = i + 1;
            manager.takeStereoSnapshot();
            showUntil(pictures.get(i), true, x -> snapshots(x) == wanted);
        }
        manager.finishStereoCalibration();

        manager.startLevelCalibration();
        assertEquals("LEVEL_CALIBRATION", manager.status().get("activity"));
        assertThrows(IllegalStateException.class, manager::finishLevelCalibration);
        // At rest, with the IMU tipped forward by 0.1 rad
        double[] accel = {-9.81 * Math.sin(0.1), 0, 9.81 * Math.cos(0.1)};
        var last = new long[] {MathUtils.wpiNanoTime()};
        showUntil(
                pictures.get(0),
                true,
                x -> {
                    for (long now = MathUtils.wpiNanoTime(); last[0] + 5_000_000 < now; ) {
                        last[0] += 5_000_000;
                        manager.onImu(
                                new long[] {last[0]}, new double[] {0, 0, 0, accel[0], accel[1], accel[2]});
                    }
                    return x.get("level") instanceof Map<?, ?> l && l.get("ok").equals(true);
                });
        manager.finishLevelCalibration();
        assertEquals("OFF", manager.status().get("activity"));
        var level = ConfigManager.getInstance().getConfig().getVioSettings().level;
        assertTrue(level.atRest);
        assertEquals(-Math.sin(0.1), level.up[0], 0.01);
        assertEquals(Math.toDegrees(0.1), level.mountingDeg, 0.5);

        // Saving the form keeps it, another IMU does not
        manager.updateSettings(s);
        assertNotNull(ConfigManager.getInstance().getConfig().getVioSettings().level);
        var other = settings(false);
        other.mode = VioSettings.Mode.CAMERAS_AND_IMU;
        other.imuPreset = "systemcore";
        manager.updateSettings(other);
        assertNull(ConfigManager.getInstance().getConfig().getVioSettings().level);
    }

    private static Map<?, ?> rig(Map<String, Object> status) {
        return status.get("rig") instanceof Map<?, ?> r ? r : Map.of();
    }

    @Test
    void recordsWhatItRunsOn(@TempDir Path root) throws Exception {
        assertThrows(IllegalStateException.class, manager::startRecording); // Off

        // Straight to the recorder, so that nothing lands in the working folder
        var s = settings(true);
        s.mode = VioSettings.Mode.CAMERAS_AND_IMU;
        s.imuToCamera.x = 0.1;
        s.stereo = new VioSettings.StereoCalibration();
        s.stereo.width = (int) StereoCalibratorTest.SIZE.width;
        s.stereo.height = (int) StereoCalibratorTest.SIZE.height;
        s.stereo.leftFromRight = new double[] {1, 0, 0, 0.12, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        var config =
                VioConfigJson.estimator(s, StereoCalibratorTest.LEFT, StereoCalibratorTest.RIGHT, null);
        var recorder =
                new VioRecorder(
                        root,
                        new VioRecorder.Setup(
                                s, StereoCalibratorTest.LEFT, StereoCalibratorTest.RIGHT, config, true, 30, 200));
        var pair = StereoCalibratorTest.pictures().get(0);
        recorder.imu(new long[] {900, 950}, new double[] {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12.5});
        for (long t = 1000; t < 1005; t++) recorder.pair(t, pair[0], t - 1, t, pair[1], t + 1, t);
        recorder.fieldPose(
                1001, new FieldPose(77, 998, new double[] {1, 2, 0, 1, 0, 0, 0}, 0.05, 0.02));
        recorder.result(1000, VioConfigJson.read("{\"status\":\"running\",\"timestampNs\":1007}"), 12);
        recorder.stop();
        recorder.pair(2000, pair[0], 2000, 9, pair[1], 2000, 9); // Too late
        assertTrue(recorder.join(20_000));
        assertNull(recorder.problem());
        assertEquals(5, recorder.status().get("pairs"));

        var dir = root.resolve(recorder.name());
        // As any other dataset, with the images unchanged
        var replay = EurocStereoReplay.load(dir.resolve("mav0"), TimingPerturbation.NONE);
        assertEquals(5, replay.left().size());
        assertEquals(1000, replay.right().get(0).captureNanos());
        var image =
                Imgcodecs.imread(replay.right().get(4).payload().toString(), Imgcodecs.IMREAD_UNCHANGED);
        assertEquals(0, Core.norm(image, pair[1], Core.NORM_INF));
        image.release();
        var imu = Files.readAllLines(dir.resolve("mav0/imu0/data.csv"));
        assertEquals("950,7.0,8.0,9.0,10.0,11.0,12.5", imu.get(2));
        assertTrue(
                Files.readString(dir.resolve("mav0/imu0/sensor.yaml"))
                        .contains("gyroscope_noise_density: "));
        // The left camera looks along the IMU's x, 0.1 m ahead; the right one is 0.12 m to its right
        var yaml = Files.readString(dir.resolve("mav0/cam1/sensor.yaml"));
        assertTrue(
                yaml.contains(
                        "[0.0, 0.0, 1.0, 0.1, -1.0, 0.0, 0.0, -0.12, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]"),
                yaml);
        var result = VioConfigJson.read(Files.readAllLines(dir.resolve("live/results.jsonl")).get(0));
        assertEquals(1000, result.get("pairNs").asLong());
        assertEquals(config, VioConfigJson.read(Files.readString(dir.resolve("live/config.json"))));

        assertEquals(
                "1001,998,77,1.0,2.0,0.0,1.0,0.0,0.0,0.0,0.05,0.02",
                Files.readAllLines(dir.resolve("live/field_poses.csv")).get(1));

        // Listed, packed, deleted
        var listed = VioRecordings.list(root);
        assertEquals(1, listed.size());
        assertTrue(listed.get(0).complete());
        assertEquals(5, listed.get(0).pairs());
        var zip = new ByteArrayOutputStream();
        VioRecordings.zip(VioRecordings.find(root, recorder.name()), zip);
        int files = 0;
        try (var in = new ZipInputStream(new ByteArrayInputStream(zip.toByteArray()))) {
            for (var e = in.getNextEntry(); e != null; e = in.getNextEntry()) {
                assertTrue(e.getName().startsWith(recorder.name() + "/"), e.getName());
                files++;
            }
        }
        assertEquals(21, files); // 10 images, 3 sensors with a table each, 4 live, the description
        for (String name : new String[] {"..", "vio_1/../..", "vio_9", null}) {
            assertThrows(IllegalArgumentException.class, () -> VioRecordings.find(root, name));
        }
        VioRecordings.delete(dir);
        assertFalse(Files.exists(dir));
    }

    @Test
    void saysWhatIsMissing() throws InterruptedException {
        var pair = StereoCalibratorTest.pictures().get(0);
        manager.updateSettings(settings(true));
        showUntil(pair, false, s -> warns(s, "left camera is not calibrated"));
        assertThrows(IllegalStateException.class, manager::startImuCalibration);
        assertThrows(IllegalStateException.class, manager::takeStereoSnapshot);

        var same = settings(true);
        same.rightCamera = "L";
        assertThrows(IllegalArgumentException.class, () -> manager.updateSettings(same));

        manager.updateSettings(new VioSettings());
        assertThrows(
                IllegalStateException.class,
                () -> manager.startStereoCalibration(StereoCalibratorTest.settings()));
    }

    @Test
    void looksForAnImuOnThisDevice() throws InterruptedException {
        // There is none here, and nothing else breaks
        var s = settings(true);
        s.mode = VioSettings.Mode.CAMERAS_AND_IMU;
        s.imuSource = VioSettings.ImuSource.THIS_DEVICE;
        manager.updateSettings(s);
        var pair = StereoCalibratorTest.pictures().get(0);
        showUntil(pair, true, status -> warns(status, "No IMU was found on this device"));
    }

    @Test
    void leavesOtherCamerasAlone() {
        assertFalse(manager.wantsFrames("L"));
        manager.updateSettings(settings(true));
        assertTrue(manager.wantsFrames("L"));
        assertTrue(manager.wantsFrames("R"));
        assertFalse(manager.wantsFrames("another"));
        manager.updateSettings(settings(false));
        assertFalse(manager.wantsFrames("R"));
        assertNull(manager.status().get("frame"));
    }
}
