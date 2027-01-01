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

import com.fasterxml.jackson.databind.JsonNode;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringArrayPublisher;
import edu.wpi.first.networktables.StringPublisher;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * How VIO is doing, for logs and dashboards, in the table of the results. Robot code does not need
 * any of it to use the pose. The topics are listed in vio-jni/README.md.
 *
 * <p>What belongs to a frame has the time of its images, as the pose does, so that a log shows them
 * together. The rest is sent with the web UI's status, five times a second.
 */
class VioDiagnostics implements AutoCloseable {
    static final String TABLE = "diagnostics";

    // Named as in the estimator's result (vio-core's LiveVio.h). What a frame does not have, because
    // of the settings or because the estimator is still waiting, is not sent
    static final List<String> FRAME_INTEGERS =
            List.of(
                    "features",
                    "withDepth",
                    "inliers",
                    "tagsSeen",
                    "tagsUsed",
                    "mapViews",
                    "disparityPairs",
                    "restarts",
                    "tightResults",
                    "tightRefused");
    static final List<String> FRAME_DOUBLES =
            List.of(
                    "disparityOffsetPx",
                    "disparityOffsetSigmaPx",
                    "disparitySlopePx",
                    "disparitySlopeSigmaPx",
                    "timeOffsetMs",
                    "timeOffsetSigmaMs",
                    "computeMs");
    static final List<String> FRAME_BOOLEANS = List.of("voLost", "stationary", "tightActive");
    static final List<String> FRAME_ARRAYS = List.of("gyroBias", "accelBias");

    // Named as in VioManager.status()
    static final List<String> RATES =
            List.of("leftFps", "rightFps", "pairFps", "imuHz", "imuMissing", "imuLongestGapMs", "skewMs");

    private final Map<String, IntegerPublisher> integers = new LinkedHashMap<>();
    private final Map<String, DoublePublisher> doubles = new LinkedHashMap<>();
    private final Map<String, BooleanPublisher> booleans = new LinkedHashMap<>();
    private final Map<String, DoubleArrayPublisher> arrays = new LinkedHashMap<>();
    private final StringPublisher tagOutcome;
    private final DoublePublisher latency;
    private final IntegerPublisher droppedPairs;
    private final BooleanPublisher clockSynchronized;
    private final StringPublisher activity;
    private final StringArrayPublisher warnings;

    /**
     * @param vio the table of the results, {@link VioManager#feed}
     */
    VioDiagnostics(NetworkTable vio) {
        var table = vio.getSubTable(TABLE);
        // Every value, but gathered: nobody waits for these
        PubSubOption[] all = {PubSubOption.sendAll(true), PubSubOption.periodic(0.1)};
        for (var name : FRAME_INTEGERS) {
            integers.put(name, table.getIntegerTopic(name).publish(all));
        }
        for (var name : FRAME_DOUBLES) doubles.put(name, table.getDoubleTopic(name).publish(all));
        for (var name : FRAME_BOOLEANS) booleans.put(name, table.getBooleanTopic(name).publish(all));
        for (var name : FRAME_ARRAYS) arrays.put(name, table.getDoubleArrayTopic(name).publish(all));
        tagOutcome = table.getStringTopic("tagOutcome").publish(all);
        latency = table.getDoubleTopic("latencyMs").publish(all);
        for (var name : RATES) doubles.put(name, table.getDoubleTopic(name).publish(all));
        droppedPairs = table.getIntegerTopic("droppedPairs").publish(all);
        clockSynchronized = table.getBooleanTopic("clockSynchronized").publish(all);
        activity = table.getStringTopic("activity").publish(all);
        warnings = table.getStringArrayTopic("warnings").publish(all);
    }

    /** One frame's result, and how old its images were by then. */
    void frame(JsonNode f, double latencyMs) {
        long micros = f.get("timestampNs").asLong() / 1000;
        for (var name : FRAME_INTEGERS) {
            if (f.hasNonNull(name)) integers.get(name).set(f.get(name).asLong(), micros);
        }
        for (var name : FRAME_DOUBLES) {
            if (f.hasNonNull(name)) doubles.get(name).set(f.get(name).asDouble(), micros);
        }
        for (var name : FRAME_BOOLEANS) {
            if (f.hasNonNull(name)) booleans.get(name).set(f.get(name).asBoolean(), micros);
        }
        for (var name : FRAME_ARRAYS) {
            if (f.hasNonNull(name)) arrays.get(name).set(VioPublisher.list(f.get(name)), micros);
        }
        if (f.hasNonNull("tagOutcome")) tagOutcome.set(f.get("tagOutcome").asText(), micros);
        latency.set(latencyMs, micros);
    }

    /**
     * @param status {@link VioManager#status()}. The rates it leaves out while VIO is off are zero.
     * @param dropped stereo pairs the estimator was too busy for, since VIO started
     * @param synced whether the robot's clock is known
     */
    void status(Map<String, Object> status, long dropped, boolean synced) {
        for (var name : RATES) {
            doubles.get(name).set(status.get(name) instanceof Number n ? n.doubleValue() : 0);
        }
        droppedPairs.set(dropped);
        clockSynchronized.set(synced);
        activity.set(String.valueOf(status.get("activity")));
        warnings.set(
                status.get("warnings") instanceof List<?> w
                        ? w.stream().map(String::valueOf).toArray(String[]::new)
                        : new String[0]);
    }

    @Override
    public void close() {
        integers.values().forEach(IntegerPublisher::close);
        doubles.values().forEach(DoublePublisher::close);
        booleans.values().forEach(BooleanPublisher::close);
        arrays.values().forEach(DoubleArrayPublisher::close);
        tagOutcome.close();
        latency.close();
        droppedPairs.close();
        clockSynchronized.close();
        activity.close();
        warnings.close();
    }
}
