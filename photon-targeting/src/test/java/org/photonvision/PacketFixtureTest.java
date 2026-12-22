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

package org.photonvision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.SerializationFeature;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HexFormat;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineMetadata;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.PnpResult;
import org.photonvision.targeting.TargetCorner;

/**
 * Cross-language packet fixtures: {@code test-resources/golden/packets/*.json}.
 *
 * <p>Each fixture holds a {@link PhotonPipelineResult} twice: as the exact bytes Java encodes
 * ({@code bytes}, hex) and as readable fields ({@code result}). Java, C++ ({@code
 * PacketFixtureTest.cpp}) and Python ({@code packetFixture_test.py}) each decode the bytes and
 * compare them with the fields, then re-encode and require identical bytes. A serde change in one
 * language that the others don't share fails at least one of them.
 *
 * <p>Rotations use quaternions whose components are exactly representable and exactly unit length
 * (0, ±0.5, ±1), so normalization in any language leaves them bit-identical.
 *
 * <p>Regenerate with {@code ./gradlew photon-targeting:test -PupdateGolden} after an intended
 * format change; the manifest records the message version (schema hash).
 */
public class PacketFixtureTest {
    private static final ObjectMapper MAPPER =
            new ObjectMapper().enable(SerializationFeature.INDENT_OUTPUT);

    static boolean updateMode() {
        return Boolean.parseBoolean(System.getProperty("photonvision.updateGolden", "false"));
    }

    /** Tests run from the native install folder, so find the repository by walking up. */
    static Path fixtureDir() {
        Path p = Path.of(System.getProperty("user.dir")).toAbsolutePath();
        while (p != null && !Files.isDirectory(p.resolve("test-resources"))) p = p.getParent();
        if (p == null) throw new IllegalStateException("test-resources not found above user.dir");
        return p.resolve("test-resources").resolve("golden").resolve("packets");
    }

    // ---- fixture values ----

    private static Transform3d tf(
            double x, double y, double z, double w, double qx, double qy, double qz) {
        return new Transform3d(
                new Translation3d(x, y, z), new Rotation3d(new Quaternion(w, qx, qy, qz)));
    }

    private static List<TargetCorner> corners(double... xy) {
        List<TargetCorner> c = new ArrayList<>();
        for (int i = 0; i < xy.length; i += 2) c.add(new TargetCorner(xy[i], xy[i + 1]));
        return c;
    }

    static Map<String, PhotonPipelineResult> fixtures() {
        Map<String, PhotonPipelineResult> f = new LinkedHashMap<>();

        // Default metadata: timeSinceLastPong = Long.MAX_VALUE (beyond 2^53, tests int64 handling).
        f.put("empty_default", new PhotonPipelineResult());

        f.put(
                "empty_with_metadata",
                new PhotonPipelineResult(
                        new PhotonPipelineMetadata(1_734_000_000_123_456L, 1_734_000_000_140_001L, 42, -7),
                        List.of(),
                        Optional.empty()));

        var tag3 =
                new PhotonTrackedTarget(
                        -12.75,
                        4.03125,
                        1.4,
                        -2.5,
                        3,
                        -1,
                        -1f,
                        tf(3.1, 0.2875, 0.65, 0.5, 0.5, -0.5, 0.5),
                        tf(3.05, 0.30, 0.66, 0.5, -0.5, 0.5, -0.5),
                        0.0625,
                        corners(601.5, 380.25, 640.0, 381.0, 639.75, 342.5, 600.25, 341.0),
                        corners(601.5, 380.25, 640.0, 381.0, 639.75, 342.5, 600.25, 341.0));
        var tag4 =
                new PhotonTrackedTarget(
                        -2.0625,
                        4.5,
                        1.375,
                        1.25,
                        4,
                        -1,
                        -1f,
                        tf(3.0, -0.28, 0.66, 0, 0, 0, 1),
                        tf(3.0, -0.28, 0.66, 0, 1, 0, 0),
                        0.140625,
                        corners(660.0, 383.5, 698.5, 384.0, 698.0, 345.25, 659.5, 344.75),
                        corners(660.0, 383.5, 698.5, 384.0, 698.0, 345.25, 659.5, 344.75));
        var multitag =
                new MultiTargetPNPResult(
                        new PnpResult(
                                tf(13.5, 5.3, 0.75, 1, 0, 0, 0),
                                tf(13.4, 5.2, 0.8, 0.5, 0.5, 0.5, 0.5),
                                0.0,
                                0.375,
                                0.375),
                        List.of((short) 3, (short) 4));
        f.put(
                "apriltag_multitag",
                new PhotonPipelineResult(
                        new PhotonPipelineMetadata(1_734_000_100_000_000L, 1_734_000_100_021_500L, 9001, 1_250),
                        List.of(tag3, tag4),
                        Optional.of(multitag)));

        var note =
                new PhotonTrackedTarget(
                        8.5,
                        -15.25,
                        3.75,
                        0.0,
                        -1,
                        2,
                        0.87f,
                        new Transform3d(),
                        new Transform3d(),
                        -1,
                        corners(100.0, 300.0, 180.0, 300.0, 180.0, 350.0, 100.0, 350.0),
                        corners(100.0, 300.0, 180.0, 300.0, 180.0, 350.0, 100.0, 350.0));
        f.put(
                "object_detection",
                new PhotonPipelineResult(
                        new PhotonPipelineMetadata(5_000_000L, 5_033_333L, 150, 800),
                        List.of(note),
                        Optional.empty()));

        // Many targets with varied corner counts (a reflective contour can have more than 4).
        List<PhotonTrackedTarget> many = new ArrayList<>();
        for (int i = 0; i < 12; i++) {
            final int idx = i;
            many.add(
                    new PhotonTrackedTarget(
                            -30 + 5.5 * i,
                            20 - 3.25 * i,
                            0.125 * (i + 1),
                            i % 2 == 0 ? 1.5 : -1.5,
                            i < 6 ? i + 1 : -1,
                            -1,
                            -1f,
                            tf(1 + i, -i, 0.5 * i, i % 2 == 0 ? 1 : 0, 0, i % 2 == 0 ? 0 : 1, 0),
                            new Transform3d(),
                            0.5 / (i + 1),
                            corners(i, 2 * i, i + 10, 2 * i, i + 10, 2 * i + 10, i, 2 * i + 10),
                            corners(
                                    java.util.stream.IntStream.range(0, 2 * (3 + i % 6))
                                            .mapToDouble(k -> 7.25 * k + idx)
                                            .toArray())));
        }
        f.put(
                "many_targets",
                new PhotonPipelineResult(
                        new PhotonPipelineMetadata(Long.MIN_VALUE + 1, 0, Integer.MAX_VALUE + 1L, 0),
                        many,
                        Optional.of(
                                new MultiTargetPNPResult(
                                        new PnpResult(), List.of((short) 1, (short) 2, (short) 32767)))));
        return f;
    }

    static Stream<String> names() {
        return fixtures().keySet().stream();
    }

    // ---- JSON view of a result ----

    static Map<String, Object> json(Transform3d t) {
        var q = t.getRotation().getQuaternion();
        var m = new LinkedHashMap<String, Object>();
        m.put("x", t.getX());
        m.put("y", t.getY());
        m.put("z", t.getZ());
        m.put("qw", q.getW());
        m.put("qx", q.getX());
        m.put("qy", q.getY());
        m.put("qz", q.getZ());
        return m;
    }

    static List<List<Double>> json(List<TargetCorner> cs) {
        return cs.stream().map(c -> List.of(c.x, c.y)).toList();
    }

    static Map<String, Object> json(PnpResult r) {
        var m = new LinkedHashMap<String, Object>();
        m.put("best", json(r.best));
        m.put("alt", json(r.alt));
        m.put("bestReprojErr", r.bestReprojErr);
        m.put("altReprojErr", r.altReprojErr);
        m.put("ambiguity", r.ambiguity);
        return m;
    }

    static Map<String, Object> json(PhotonPipelineResult r) {
        var meta = new LinkedHashMap<String, Object>();
        meta.put("sequenceID", r.metadata.sequenceID);
        meta.put("captureTimestampMicros", r.metadata.captureTimestampMicros);
        meta.put("publishTimestampMicros", r.metadata.publishTimestampMicros);
        meta.put("timeSinceLastPong", r.metadata.timeSinceLastPong);
        List<Object> targets = new ArrayList<>();
        for (var t : r.targets) {
            var m = new LinkedHashMap<String, Object>();
            m.put("yaw", t.getYaw());
            m.put("pitch", t.getPitch());
            m.put("area", t.getArea());
            m.put("skew", t.getSkew());
            m.put("fiducialId", t.getFiducialId());
            m.put("objDetectId", t.getDetectedObjectClassID());
            m.put("objDetectConf", (double) t.getDetectedObjectConfidence()); // float32 widened exactly
            m.put("bestCameraToTarget", json(t.getBestCameraToTarget()));
            m.put("altCameraToTarget", json(t.getAlternateCameraToTarget()));
            m.put("poseAmbiguity", t.getPoseAmbiguity());
            m.put("minAreaRectCorners", json(t.getMinAreaRectCorners()));
            m.put("detectedCorners", json(t.getDetectedCorners()));
            targets.add(m);
        }
        var out = new LinkedHashMap<String, Object>();
        out.put("metadata", meta);
        out.put("targets", targets);
        if (r.multitagResult.isPresent()) {
            var mt = new LinkedHashMap<String, Object>();
            mt.put("estimatedPose", json(r.multitagResult.get().estimatedPose));
            mt.put(
                    "fiducialIDsUsed",
                    r.multitagResult.get().fiducialIDsUsed.stream().map(Short::intValue).toList());
            out.put("multitagResult", mt);
        } else {
            out.put("multitagResult", null);
        }
        return out;
    }

    static byte[] encode(PhotonPipelineResult r) {
        var p = new Packet(16);
        PhotonPipelineResult.photonStruct.pack(p, r);
        return p.getWrittenDataCopy();
    }

    // ---- tests ----

    @Test
    public void manifestMatchesSchema() throws IOException {
        var manifest = new LinkedHashMap<String, Object>();
        manifest.put("messageVersion", PhotonPipelineResult.photonStruct.getInterfaceUUID());
        manifest.put("schema", PhotonPipelineResult.photonStruct.getSchema());
        manifest.put("fixtures", fixtures().keySet());
        Path file = fixtureDir().resolve("manifest.json");
        if (updateMode()) {
            Files.createDirectories(file.getParent());
            Files.writeString(file, MAPPER.writeValueAsString(manifest) + "\n");
            return;
        }
        JsonNode stored = MAPPER.readTree(file.toFile());
        assertEquals(
                stored.get("messageVersion").asText(),
                PhotonPipelineResult.photonStruct.getInterfaceUUID(),
                "PhotonPipelineResult message version changed: the wire format changed. If intended, "
                        + "regenerate fixtures with -PupdateGolden and update C++/Python together.");
        assertEquals(
                MAPPER.readTree(MAPPER.writeValueAsString(fixtures().keySet())),
                stored.get("fixtures"),
                "fixture list");
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("names")
    public void javaMatchesFixture(String name) throws IOException {
        PhotonPipelineResult value = fixtures().get(name);
        byte[] bytes = encode(value);
        Path file = fixtureDir().resolve(name + ".json");
        if (updateMode()) {
            var out = new LinkedHashMap<String, Object>();
            out.put("name", name);
            out.put("bytes", HexFormat.of().formatHex(bytes));
            out.put("result", json(value));
            Files.createDirectories(file.getParent());
            Files.writeString(file, MAPPER.writeValueAsString(out) + "\n");
            return;
        }
        if (!Files.exists(file)) fail("Missing fixture " + file + "; run with -PupdateGolden");
        JsonNode stored = MAPPER.readTree(file.toFile());
        byte[] storedBytes = HexFormat.of().parseHex(stored.get("bytes").asText());

        // Encoding is stable...
        assertArrayEquals(storedBytes, bytes, name + ": Java encodes different bytes than the fixture");
        // ...decoding the fixture gives the same object...
        var decoded = PhotonPipelineResult.photonStruct.unpack(new Packet(storedBytes));
        assertEquals(value, decoded, name + ": decoded object differs");
        // ...and the readable fields describe it exactly.
        assertEquals(
                stored.get("result"),
                MAPPER.readTree(MAPPER.writeValueAsString(json(decoded))),
                name + ": fields differ");
    }

    @Test
    public void fixturesCoverTheInterestingCases() {
        var f = fixtures();
        assertTrue(
                f.values().stream().anyMatch(r -> r.multitagResult.isPresent()), "a multitag result");
        assertTrue(
                f.values().stream()
                        .flatMap(r -> r.targets.stream())
                        .anyMatch(t -> t.getDetectedObjectClassID() >= 0),
                "an object detection target");
        assertTrue(
                f.values().stream()
                        .flatMap(r -> r.targets.stream())
                        .anyMatch(t -> t.getDetectedCorners().size() > 4),
                "a target with more than 4 corners");
        assertTrue(
                f.values().stream().anyMatch(r -> r.metadata.timeSinceLastPong == Long.MAX_VALUE),
                "int64 max");
    }
}
