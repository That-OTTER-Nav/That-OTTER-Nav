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

import java.util.List;
import java.util.Map;
import java.util.function.Predicate;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.opencv.core.Mat;
import org.opencv.core.Size;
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

/**
 * From the cameras' frames to a saved calibration and a running estimator, as the web UI does it.
 */
public class VioManagerTest {
    private static final VioManager manager = VioManager.getInstance();
    private long sequence = 0;

    @BeforeAll
    static void load() {
        LoadJNI.loadLibraries();
        StereoCalibratorTest.load();
        ConfigManager.getInstance().load();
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

    private static CameraCalibrationCoefficients calibration(StereoCalibrator.Lens lens) {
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

        // Saving the form keeps the calibration, whatever the browser sends for it
        manager.updateSettings(settings(true));
        assertNotNull(ConfigManager.getInstance().getConfig().getVioSettings().stereo);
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
