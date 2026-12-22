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

package org.photonvision.common.configuration;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import com.fasterxml.jackson.annotation.JsonIgnore;
import com.fasterxml.jackson.annotation.JsonSubTypes;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.util.TestUtils;
import org.photonvision.common.util.file.JacksonUtils;
import org.photonvision.vision.pipeline.CVPipelineSettings;

/**
 * Save/reload round trip for every persisted pipeline-settings type, through the same JacksonUtils
 * path SqlConfigProvider uses. Types come from {@code CVPipelineSettings}'s {@code @JsonSubTypes},
 * so a new type (such as the planned Stereo VIO pipeline) is covered as soon as it is registered.
 *
 * <ul>
 *   <li>Every field is set to a non-default value, saved and reloaded, and must come back equal.
 *   <li>Changing any single field must make {@code equals()} false, so settings changes are seen.
 *   <li>The JSON of each type's defaults matches {@code test-resources/golden/settings/}, so a
 *       renamed or removed field (which breaks loading existing configs) is deliberate.
 * </ul>
 */
public class PipelineSettingsRoundTripTest {
    private static final ObjectMapper TREE = new ObjectMapper();

    @BeforeAll
    public static void init() {
        LoadJNI.loadLibraries(); // some settings hold OpenCV types
    }

    static Stream<Class<? extends CVPipelineSettings>> types() {
        List<Class<? extends CVPipelineSettings>> out = new ArrayList<>();
        for (var t : CVPipelineSettings.class.getAnnotation(JsonSubTypes.class).value()) {
            out.add(t.value().asSubclass(CVPipelineSettings.class));
        }
        return out.stream();
    }

    static List<Field> persistedFields(Class<?> type) {
        List<Field> fields = new ArrayList<>();
        for (Class<?> c = type; c != null && c != Object.class; c = c.getSuperclass()) {
            for (Field f : c.getDeclaredFields()) {
                int m = f.getModifiers();
                if (Modifier.isStatic(m)
                        || Modifier.isTransient(m)
                        || f.isAnnotationPresent(JsonIgnore.class)) {
                    continue;
                }
                f.setAccessible(true);
                fields.add(f);
            }
        }
        return fields;
    }

    /** Fields this test can't give a different value to, by type and reason. Kept honest below. */
    static final Set<String> UNMUTATED_OK =
            Set.of(
                    // A record (final components) describing an NN model file, covered by the default round
                    // trip.
                    "ObjectDetectionPipelineSettings.model",
                    // Enum with a single constant.
                    "ReflectivePipelineSettings.cornerDetectionStrategy",
                    "AprilTagPipelineSettings.cornerDetectionStrategy",
                    "ArucoPipelineSettings.cornerDetectionStrategy",
                    "ObjectDetectionPipelineSettings.cornerDetectionStrategy",
                    "ColoredShapePipelineSettings.cornerDetectionStrategy",
                    // Null by default (set by calibration); its own serialization is tested elsewhere.
                    "ColoredShapePipelineSettings.cameraCalibration");

    /** Returns a value different from {@code v} for supported types, or null. */
    static Object different(Field f, Object v) throws Exception {
        // Use the runtime class: couple fields are generic (declared as Object/Number).
        Class<?> t = v != null ? v.getClass() : f.getType();
        if (t == int.class || t == Integer.class) return ((Integer) v) + 3;
        if (t == long.class || t == Long.class) return ((Long) v) + 3;
        if (t == double.class || t == Double.class) return ((Double) v) + 0.375;
        if (t == float.class || t == Float.class) return ((Float) v) + 0.375f;
        if (t == boolean.class || t == Boolean.class) return !((Boolean) v);
        if (t == String.class) return (v == null ? "" : v) + "_changed";
        if (t.isEnum()) {
            Object[] values = t.getEnumConstants();
            if (values.length < 2) return null;
            int i = v == null ? 0 : ((Enum<?>) v).ordinal();
            return values[(i + 1) % values.length];
        }
        if (v == null
                || t.isRecord()
                || t.isArray()
                || t.getName().startsWith("java.")
                || java.util.Collection.class.isAssignableFrom(t)) {
            return null;
        }
        // Plain objects (couples, sizes): copy and change every simple field inside.
        Object copy = TREE.readValue(TREE.writeValueAsString(v), v.getClass());
        boolean changed = false;
        for (Field inner : persistedFields(v.getClass())) {
            Object nv = different(inner, inner.get(copy));
            if (nv != null && !Modifier.isFinal(inner.getModifiers())) {
                inner.set(copy, nv);
                changed = true;
            }
        }
        return changed ? copy : null;
    }

    static CVPipelineSettings roundTrip(CVPipelineSettings s) throws Exception {
        String json = JacksonUtils.serializeToString(s);
        return JacksonUtils.deserialize(json, CVPipelineSettings.class);
    }

    static JsonNode tree(Object v) {
        return TREE.valueToTree(v);
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("types")
    public void defaultsRoundTrip(Class<? extends CVPipelineSettings> type) throws Exception {
        var s = type.getDeclaredConstructor().newInstance();
        var back = roundTrip(s);
        assertEquals(type, back.getClass());
        assertEquals(s, back, type.getSimpleName() + " defaults: equals() after reload");
        for (Field f : persistedFields(type)) {
            assertEquals(tree(f.get(s)), tree(f.get(back)), type.getSimpleName() + "." + f.getName());
        }
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("types")
    public void everyFieldSurvivesReload(Class<? extends CVPipelineSettings> type) throws Exception {
        var s = type.getDeclaredConstructor().newInstance();
        List<String> unmutated = new ArrayList<>();
        for (Field f : persistedFields(type)) {
            if (Modifier.isFinal(f.getModifiers())) {
                unmutated.add(type.getSimpleName() + "." + f.getName());
                continue;
            }
            Object nv = different(f, f.get(s));
            if (nv == null) unmutated.add(type.getSimpleName() + "." + f.getName());
            else f.set(s, nv);
        }
        var back = roundTrip(s);
        List<String> lost = new ArrayList<>();
        for (Field f : persistedFields(type)) {
            if (!tree(f.get(s)).equals(tree(f.get(back)))) {
                lost.add(f.getName() + ": saved " + tree(f.get(s)) + ", reloaded " + tree(f.get(back)));
            }
        }
        assertTrue(
                lost.isEmpty(),
                type.getSimpleName() + " lost values on reload:\n" + String.join("\n", lost));
        assertEquals(s, back, "equals() after reload");
        for (String u : unmutated) {
            assertTrue(
                    UNMUTATED_OK.contains(u), "no non-default value for " + u + "; extend different()");
        }
    }

    /**
     * Fields that {@code equals()} ignores: a change to one of them would not be seen by code that
     * compares settings. Found here, listed explicitly; see PHASE1_BASELINE.md.
     */
    static final Set<String> EQUALS_IGNORES =
            Set.of(
                    "CVPipelineSettings.cameraAutoExposure",
                    "CVPipelineSettings.cameraAutoWhiteBalance",
                    "CVPipelineSettings.blockForFrames",
                    "ReflectivePipelineSettings.contourFilterRangeX",
                    "ReflectivePipelineSettings.contourFilterRangeY",
                    "DriverModePipelineSettings.offsetPoint",
                    "DriverModePipelineSettings.crosshair",
                    "ObjectDetectionPipelineSettings.confidence",
                    "ObjectDetectionPipelineSettings.nms",
                    // ArucoPipelineSettings has no equals() of its own.
                    "ArucoPipelineSettings.tagFamily",
                    "ArucoPipelineSettings.threshWinSizes",
                    "ArucoPipelineSettings.threshStepSize",
                    "ArucoPipelineSettings.threshConstant",
                    "ArucoPipelineSettings.debugThreshold",
                    "ArucoPipelineSettings.useCornerRefinement",
                    "ArucoPipelineSettings.refineNumIterations",
                    "ArucoPipelineSettings.refineMinErrorPx",
                    "ArucoPipelineSettings.useAruco3",
                    "ArucoPipelineSettings.aruco3MinMarkerSideRatio",
                    "ArucoPipelineSettings.aruco3MinCanonicalImgSide",
                    "ArucoPipelineSettings.doMultiTarget",
                    "ArucoPipelineSettings.doSingleTargetAlways");

    @ParameterizedTest(name = "{0}")
    @MethodSource("types")
    public void equalsSeesEveryField(Class<? extends CVPipelineSettings> type) throws Exception {
        List<String> ignored = new ArrayList<>();
        for (Field f : persistedFields(type)) {
            if (Modifier.isFinal(f.getModifiers())) continue;
            var base = type.getDeclaredConstructor().newInstance();
            var changed = type.getDeclaredConstructor().newInstance();
            Object nv = different(f, f.get(changed));
            if (nv == null) continue;
            f.set(changed, nv);
            if (base.equals(changed))
                ignored.add(f.getDeclaringClass().getSimpleName() + "." + f.getName());
        }
        var unexpected = new ArrayList<>(ignored);
        unexpected.removeAll(EQUALS_IGNORES);
        assertTrue(unexpected.isEmpty(), type.getSimpleName() + ": equals() ignores " + unexpected);
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("types")
    public void defaultsJsonMatchesGolden(Class<? extends CVPipelineSettings> type) throws Exception {
        var s = type.getDeclaredConstructor().newInstance();
        JsonNode actual = TREE.readTree(JacksonUtils.serializeToString(s));
        Path file =
                TestUtils.getResourcesFolderPath(true)
                        .resolve("golden/settings/" + type.getSimpleName() + ".json");
        if (Boolean.parseBoolean(System.getProperty("photonvision.updateGolden", "false"))) {
            Files.createDirectories(file.getParent());
            Files.writeString(
                    file, TREE.writerWithDefaultPrettyPrinter().writeValueAsString(actual) + "\n");
            return;
        }
        if (!Files.exists(file)) fail("Missing " + file + "; run with -PupdateGolden");
        JsonNode expected = TREE.readTree(file.toFile());
        assertEquals(
                fieldNames(expected),
                fieldNames(actual),
                "Persisted field names changed for "
                        + type.getSimpleName()
                        + ": existing configs may not load. Add a migration or run -PupdateGolden if intended.");
        assertEquals(expected, actual, type.getSimpleName() + " default values changed");
        // The stored JSON also still loads as this type.
        assertEquals(
                type, JacksonUtils.deserialize(expected.toString(), CVPipelineSettings.class).getClass());
    }

    static Set<String> fieldNames(JsonNode n) {
        Set<String> s = new TreeSet<>();
        n.fieldNames().forEachRemaining(s::add);
        return s;
    }

    @Test
    public void allowListsAreNotStale() throws Exception {
        Set<String> allFields = new TreeSet<>();
        for (var type : types().toList()) {
            for (Field f : persistedFields(type)) allFields.add(type.getSimpleName() + "." + f.getName());
        }
        for (String u : UNMUTATED_OK)
            assertTrue(allFields.contains(u), "stale UNMUTATED_OK entry " + u);
    }
}
