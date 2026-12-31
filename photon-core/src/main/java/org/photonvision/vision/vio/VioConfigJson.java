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

import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ObjectNode;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Transform3d;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.opencv.core.Size;
import org.photonvision.common.hardware.compute.ComputeManager;
import org.photonvision.common.hardware.compute.ThreadRole;
import org.photonvision.vio.LiveVio;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe.FindCornersPipeParams;

/** The estimator's configuration, in the form vio-core's LiveVio.h describes. */
final class VioConfigJson {
    private static final ObjectMapper mapper = new ObjectMapper();

    /** px of the camera's own size, as tested (devTools/bench/ABLATION.md). */
    static final double MIN_LEARNED_SIGMA = 0.2;

    private VioConfigJson() {}

    /** An IMU the estimator has a noise model for. */
    public record ImuPreset(String name, String device) {}

    /** Those with the raw 3-axis gyro and accelerometer that VIO needs. */
    static List<ImuPreset> imuPresets() throws IOException {
        var out = new ArrayList<ImuPreset>();
        for (JsonNode p : presetNodes()) {
            var o = p.get("outputs");
            if (o.path("raw_gyro").asBoolean()
                    && o.path("raw_accel").asBoolean()
                    && !o.path("gyro_z_only").asBoolean()
                    && !p.get("name").asText().equals("ideal")) {
                out.add(new ImuPreset(p.get("name").asText(), p.get("device").asText()));
            }
        }
        return out;
    }

    private static JsonNode presetNodes() throws IOException {
        try (var in = LiveVio.class.getResourceAsStream("/org/photonvision/vio/imu-presets.json")) {
            if (in == null) throw new IOException("imu-presets.json is missing from the program");
            return mapper.readTree(in).get("presets");
        }
    }

    private static JsonNode preset(String name) throws IOException {
        for (JsonNode p : presetNodes()) {
            if (p.get("name").asText().equals(name)) return p;
        }
        throw new IllegalArgumentException("There is no IMU model named " + name + ".");
    }

    /** What the rig calibration needs. */
    static ObjectNode rig(
            VioSettings s,
            StereoCalibrator.Lens left,
            StereoCalibrator.Lens right,
            Size size,
            FindCornersPipeParams board)
            throws IOException {
        var out = mapper.createObjectNode();
        out.set("left", camera(left, (int) size.width, (int) size.height));
        out.set("right", camera(right, (int) size.width, (int) size.height));
        var b = out.putObject("board");
        b.put("width", board.boardWidth());
        b.put("height", board.boardHeight());
        b.put("square_m", board.gridSize());
        if (s.mode == VioSettings.Mode.CAMERAS_AND_IMU) {
            out.set("imu_preset", preset(s.imuPreset));
            out.set("imu_from_camera", matrix(s.imuToCamera.toTransform()));
        }
        return out;
    }

    /** The cameras alone, all the IMU calibration needs. */
    static ObjectNode cameras(
            VioSettings s, StereoCalibrator.Lens left, StereoCalibrator.Lens right) {
        var out = mapper.createObjectNode();
        var c = s.stereo;
        out.set("left", camera(left.with(c.leftRefined), c.width, c.height));
        out.set("right", camera(right.with(c.rightRefined), c.width, c.height));
        out.set("left_from_right", mapper.valueToTree(s.stereo.leftFromRight));
        return out;
    }

    static ObjectNode estimator(
            VioSettings s,
            StereoCalibrator.Lens left,
            StereoCalibrator.Lens right,
            AprilTagFieldLayout layout)
            throws IOException {
        return estimator(s, left, right, layout, s.useTags);
    }

    private static ObjectNode estimator(
            VioSettings s,
            StereoCalibrator.Lens left,
            StereoCalibrator.Lens right,
            AprilTagFieldLayout layout,
            boolean useTags)
            throws IOException {
        var out = cameras(s, left, right);
        boolean imu = s.mode == VioSettings.Mode.CAMERAS_AND_IMU;
        out.put("mode", imu ? "vio" : "vo");
        out.set("robot_from_camera", matrix(s.robotToCamera.toTransform()));
        out.put("map_reuse", s.mapReuse);
        if (s.learnStereoError) {
            var disparity = out.putObject("disparity");
            var learned = s.stereo.learned;
            if (learned != null) {
                disparity.put("offset_px", learned.offset());
                disparity.put("offset_sigma_px", learned.offsetSigma());
                disparity.put("slope_px", learned.slope());
                disparity.put("slope_sigma_px", learned.slopeSigma());
            }
        }
        out.put("tracking_width", s.trackingWidth);
        boolean places = s.xfeatPlaces && s.mapReuse;
        if (s.xfeatRecover || places) {
            out.put("xfeat_recover", s.xfeatRecover);
            out.put("xfeat_places", places);
            out.put("xfeat_model", LiveVio.xfeatModel().toString());
        }
        ComputeManager.getInstance()
                .resolve(ThreadRole.BACKGROUND)
                .ifPresent(cores -> out.set("background_cpus", mapper.valueToTree(cores.cpus())));
        if (imu) {
            out.set("imu_from_camera", matrix(s.imuToCamera.toTransform()));
            out.put("imu_noise_scale", s.imuNoiseScale);
            out.put("accel_noise_scale", s.accelNoiseScale);
            out.put("tight", s.tightFusion);
            out.set("imu_preset", preset(s.imuPreset));
            if (s.level != null) out.set("level_up", mapper.valueToTree(s.level.up));
            if (s.imuCalibration != null) {
                out.put("time_offset_s", s.imuCalibration.timeOffsetMs * 1e-3);
                // The driver's lag differs a little from start to start, so leave it room
                out.put("time_offset_sigma_s", 0.005);
            }
        }
        if (useTags) {
            if (layout == null || layout.getTags().isEmpty()) {
                throw new IllegalArgumentException(
                        "The field layout has no AprilTags. Load one in Settings, or turn AprilTags off.");
            }
            var tags = out.putObject("tags");
            tags.put("size_m", s.tagSizeMeters);
            tags.set("layout", mapper.valueToTree(layout));
        }
        return out;
    }

    /**
     * What a frame's result says the stereo calibration is off by, to start from next time.
     *
     * @return null if nothing was learned since the start, or nothing that differs from {@code known}
     */
    static VioSettings.LearnedError learned(JsonNode frame, VioSettings.LearnedError known) {
        if (frame == null || frame.path("disparityPairs").asInt() == 0) return null;
        // Never surer than this: a bump may move the cameras before the next start
        var now =
                new VioSettings.LearnedError(
                        frame.get("disparityOffsetPx").asDouble(),
                        Math.max(frame.get("disparityOffsetSigmaPx").asDouble(), MIN_LEARNED_SIGMA),
                        frame.get("disparitySlopePx").asDouble(),
                        Math.max(frame.get("disparitySlopeSigmaPx").asDouble(), MIN_LEARNED_SIGMA));
        if (!Double.isFinite(now.offset() + now.offsetSigma() + now.slope() + now.slopeSigma())) {
            return null;
        }
        if (known != null
                && Math.abs(now.offset() - known.offset()) < 0.02
                && Math.abs(now.offsetSigma() - known.offsetSigma()) < 0.02
                && Math.abs(now.slope() - known.slope()) < 0.02
                && Math.abs(now.slopeSigma() - known.slopeSigma()) < 0.02) {
            return null;
        }
        return now;
    }

    /** An estimator that finds {@link VioSettings#level}. It needs no field for that. */
    static ObjectNode level(VioSettings s, StereoCalibrator.Lens left, StereoCalibrator.Lens right)
            throws IOException {
        var out = estimator(s, left, right, null, false);
        out.remove("level_up");
        out.put("learn_level", true);
        return out;
    }

    static String write(ObjectNode node) throws JsonProcessingException {
        return mapper.writeValueAsString(node);
    }

    @SuppressWarnings("unchecked")
    static Map<String, Object> toMap(JsonNode node) {
        return mapper.convertValue(node, HashMap.class);
    }

    static JsonNode read(String json) throws JsonProcessingException {
        return mapper.readTree(json);
    }

    private static ObjectNode camera(StereoCalibrator.Lens lens, int width, int height) {
        var out = mapper.createObjectNode();
        out.put("width", width);
        out.put("height", height);
        out.set("intrinsics", mapper.valueToTree(lens.intrinsics()));
        out.set("distortion", mapper.valueToTree(lens.distortion()));
        return out;
    }

    private static JsonNode matrix(Transform3d t) {
        var m = t.toMatrix();
        var v = new double[16];
        for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) v[4 * r + c] = m.get(r, c);
        return mapper.valueToTree(v);
    }
}
