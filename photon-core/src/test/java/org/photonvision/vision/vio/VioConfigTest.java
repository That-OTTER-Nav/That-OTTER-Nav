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

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.LoadJNI.JNITypes;
import org.photonvision.common.configuration.SqlConfigProvider;
import org.photonvision.vio.LiveVio;

public class VioConfigTest {
    private static final StereoCalibrator.Lens LENS =
            new StereoCalibrator.Lens(600, 600, 320, 240, new double[5]);

    @BeforeAll
    static void load() throws IOException {
        LoadJNI.forceLoad(JNITypes.VIO);
    }

    private static VioSettings settings() {
        var s = new VioSettings();
        s.leftCamera = "a";
        s.rightCamera = "b";
        s.mode = VioSettings.Mode.CAMERAS_AND_IMU;
        s.robotToCamera.pitchDeg = -20;
        s.imuToCamera.x = 0.1;
        s.trackingWidth = 320;
        s.stereo = new VioSettings.StereoCalibration();
        s.stereo.width = 640;
        s.stereo.height = 480;
        s.stereo.leftFromRight = new double[] {1, 0, 0, 0.12, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        s.imuCalibration = new VioSettings.ImuCalibration();
        s.imuCalibration.timeOffsetMs = 12;
        s.level = new VioSettings.LevelCalibration();
        s.level.up = new double[] {0, 0.6, 0.8};
        return s;
    }

    @Test
    void theEstimatorTakesTheConfiguration() throws IOException {
        var layout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
        var json = VioConfigJson.estimator(settings(), LENS, LENS, layout);
        assertEquals("vio", json.get("mode").asText());
        assertEquals(0.012, json.get("time_offset_s").asDouble(), 1e-12);
        assertEquals(320, json.get("tracking_width").asInt());
        assertEquals(0.6, json.get("level_up").get(1).asDouble());
        var learning = VioConfigJson.level(settings(), LENS, LENS);
        assertFalse(learning.has("level_up"));
        assertFalse(learning.has("tags"));
        assertTrue(learning.get("learn_level").asBoolean());
        new LiveVio(VioConfigJson.write(learning)).close();
        try (var vio = new LiveVio(VioConfigJson.write(json))) {
            assertFalse(vio.ready(1_000_000));
            vio.addImu(new long[] {2_000_000_000L}, new double[] {0, 0, 0, 0, 0, 9.81});
            assertTrue(vio.ready(1_000_000));
        }
    }

    @Test
    void whatWasLearnedIsWhereTheNextStartBegins() throws IOException {
        var s = settings();
        s.useTags = false;
        var json = VioConfigJson.estimator(s, LENS, LENS, null);
        assertEquals(10, json.get("accel_noise_scale").asDouble());
        assertFalse(json.get("tight").asBoolean());
        s.tightFusion = true;
        json = VioConfigJson.estimator(s, LENS, LENS, null);
        assertTrue(json.get("tight").asBoolean());
        assertTrue(json.get("disparity").isEmpty());

        var frame =
                "{\"disparityPairs\":%d,\"disparityOffsetPx\":%s,\"disparityOffsetSigmaPx\":%s,"
                        + "\"disparitySlopePx\":-0.1,\"disparitySlopeSigmaPx\":0.6}";
        // Nothing yet, or an estimator that does not learn
        assertNull(VioConfigJson.learned(null, null));
        assertNull(VioConfigJson.learned(VioConfigJson.read("{}"), null));
        assertNull(VioConfigJson.learned(VioConfigJson.read(frame.formatted(0, 0.3, 0.2)), null));
        var unsure = VioConfigJson.learned(VioConfigJson.read(frame.formatted(1, 0.3, 0.5)), null);
        assertEquals(new VioSettings.LearnedError(0.3, 0.5, -0.1, 0.6), unsure);
        var sure = VioConfigJson.learned(VioConfigJson.read(frame.formatted(9, 0.4, 0.05)), unsure);
        assertEquals(new VioSettings.LearnedError(0.4, 0.2, -0.1, 0.6), sure);
        // Not worth writing to the disk
        assertNull(VioConfigJson.learned(VioConfigJson.read(frame.formatted(20, 0.41, 0.03)), sure));

        s.stereo.learned = sure;
        json = VioConfigJson.estimator(s, LENS, LENS, null);
        assertEquals(0.4, json.get("disparity").get("offset_px").asDouble());
        assertEquals(0.2, json.get("disparity").get("offset_sigma_px").asDouble());
        assertEquals(-0.1, json.get("disparity").get("slope_px").asDouble());
        assertEquals(0.6, json.get("disparity").get("slope_sigma_px").asDouble());
        new LiveVio(VioConfigJson.write(json)).close();

        s.learnStereoError = false;
        assertFalse(VioConfigJson.estimator(s, LENS, LENS, null).has("disparity"));
    }

    @Test
    void xfeatIsOffUntilAskedFor() throws IOException {
        var s = settings();
        s.useTags = false;
        assertFalse(VioConfigJson.estimator(s, LENS, LENS, null).has("xfeat_model"));
        s.xfeatPlaces = true;
        s.mapReuse = false; // No places to know again
        assertFalse(VioConfigJson.estimator(s, LENS, LENS, null).has("xfeat_model"));
        s.mapReuse = true;
        var json = VioConfigJson.estimator(s, LENS, LENS, null);
        assertTrue(json.get("xfeat_places").asBoolean());
        assertFalse(json.get("xfeat_recover").asBoolean());
        var model = Path.of(json.get("xfeat_model").asText());
        assertTrue(Files.size(model) > 1_000_000);
        // With an NPU or without: VIO starts
        s.xfeatRecover = true;
        new LiveVio(VioConfigJson.write(VioConfigJson.estimator(s, LENS, LENS, null))).close();
    }

    @Test
    void explainsWhatIsMissing() {
        var noTags = new AprilTagFieldLayout(List.of(), 16, 8);
        assertThrows(
                IllegalArgumentException.class,
                () -> VioConfigJson.estimator(settings(), LENS, LENS, noTags));
        var s = settings();
        s.useTags = false;
        s.imuPreset = "no such IMU";
        assertThrows(
                IllegalArgumentException.class, () -> VioConfigJson.estimator(s, LENS, LENS, null));
    }

    @Test
    void offersOnlyImusWithRawReadings() throws IOException {
        var names = VioConfigJson.imuPresets().stream().map(VioConfigJson.ImuPreset::name).toList();
        assertTrue(names.containsAll(List.of("pigeon2", "systemcore")), names.toString());
        assertFalse(names.contains("ideal"));
    }

    @Test
    void anglesSurviveTheTripThroughTheForm() {
        var r = new Rotation3d(0.3, -0.2, 2.5);
        var mount = new VioSettings.Mount();
        mount.setRotation(r);
        assertEquals(0, mount.toTransform().getRotation().minus(r).getAngle(), 1e-9);
    }

    @Test
    void aMovedOrOtherImuForgetsTheLevel() {
        var same = settings();
        same.imuToCamera.yawDeg += 0.3; // Calibrated again
        same.robotToCamera.pitchDeg = 5;
        same.dropStaleLevel(settings());
        assertNotNull(same.level);
        var turned = settings();
        turned.imuToCamera.rollDeg += 90;
        turned.dropStaleLevel(settings());
        assertNull(turned.level);
        var other = settings();
        other.imuPreset = "systemcore";
        other.dropStaleLevel(settings());
        assertNull(other.level);
    }

    @Test
    void settingsAreSaved(@TempDir Path folder) {
        var provider = new SqlConfigProvider(folder);
        provider.load();
        assertFalse(provider.getConfig().getVioSettings().enabled);
        assertEquals(640, provider.getConfig().getVioSettings().trackingWidth);
        var saved = settings();
        saved.stereo.learned = new VioSettings.LearnedError(-0.3, 0.2, 0.1, 0.4);
        provider.getConfig().setVioSettings(saved);
        provider.saveToDisk();

        var again = new SqlConfigProvider(folder);
        again.load();
        var got = again.getConfig().getVioSettings();
        assertEquals(VioSettings.Mode.CAMERAS_AND_IMU, got.mode);
        assertEquals(-20, got.robotToCamera.pitchDeg);
        assertEquals(320, got.trackingWidth);
        assertEquals(12, got.imuCalibration.timeOffsetMs);
        assertEquals(0.8, got.level.up[2]);
        assertEquals(0.12, got.stereo.leftFromRight[3]);
        assertEquals(saved.stereo.learned, got.stereo.learned);
    }
}
