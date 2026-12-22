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

import static org.junit.jupiter.api.Assertions.fail;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.SerializationFeature;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.BiFunction;
import org.photonvision.common.util.TestUtils;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.Corner;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.MultiTag;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.Pose;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.Snapshot;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.Target;

/**
 * Reads, writes and compares golden snapshots stored under {@code test-resources/golden/}.
 *
 * <p>Run {@code ./gradlew test -PupdateGolden} to (re)write golden files from the current code.
 * Review the resulting diff before committing it: a golden change is a behavior change.
 */
public final class GoldenFiles {
    private GoldenFiles() {}

    public static final String UPDATE_PROPERTY = "photonvision.updateGolden";

    /** Comparison tolerances. Angles are in degrees. */
    public record Tolerances(
            double pixels, double meters, double degrees, double area, double scalar) {
        /** Tight defaults for regression detection. */
        public static final Tolerances DEFAULT = new Tolerances(0.5, 0.001, 0.1, 0.001, 0.001);
    }

    private static final ObjectMapper MAPPER =
            new ObjectMapper()
                    .enable(SerializationFeature.INDENT_OUTPUT)
                    .enable(SerializationFeature.ORDER_MAP_ENTRIES_BY_KEYS);

    public static boolean updateMode() {
        return Boolean.parseBoolean(System.getProperty(UPDATE_PROPERTY, "false"));
    }

    public static Path goldenDir(String suite) {
        return TestUtils.getResourcesFolderPath(true).resolve("golden").resolve(suite);
    }

    /**
     * In update mode, writes {@code actual} as the golden file. Otherwise compares {@code actual}
     * against the stored golden file and fails with every mismatch listed.
     */
    public static void assertMatches(Path goldenFile, Snapshot actual, Tolerances tol) {
        assertMatches(goldenFile, actual, Snapshot.class, (e, a) -> compare(e, a, tol));
    }

    /** True on 64-bit ARM (the Orange Pi's architecture, natively or under QEMU). */
    public static boolean isArm64() {
        String arch = System.getProperty("os.arch", "").toLowerCase();
        return arch.equals("aarch64") || arch.equals("arm64");
    }

    /**
     * The arm64 variant of a golden file: {@code name.json} becomes {@code name.arm64.json}. Floating
     * point rounds differently on arm64 (fused multiply-add, different SIMD paths in OpenCV and the
     * AprilTag detector), so a few results differ from x86 by more than the tight tolerances. Those
     * cases get a variant; every other case shares one file.
     */
    public static Path arm64Variant(Path goldenFile) {
        String name = goldenFile.getFileName().toString();
        return goldenFile.resolveSibling(name.replaceFirst("\\.json$", ".arm64.json"));
    }

    /** True for arm64 variant files, so directory scans can skip them. */
    public static boolean isArchVariant(Path file) {
        return file.getFileName().toString().endsWith(".arm64.json");
    }

    /**
     * Generic form for any JSON-serializable record: in update mode writes {@code actual}; otherwise
     * reads the golden file as {@code type} and fails with every difference that {@code
     * comparator(expected, actual)} reports.
     *
     * <p>On arm64 the {@code .arm64.json} variant is used when it exists. In update mode on arm64 the
     * shared file is never rewritten: a variant is written only where the result doesn't match the
     * shared file within tolerance, and a variant that is no longer needed is deleted.
     */
    public static <T> void assertMatches(
            Path goldenFile, T actual, Class<T> type, BiFunction<T, T, List<String>> comparator) {
        Path variant = arm64Variant(goldenFile);
        try {
            if (updateMode()) {
                if (isArm64() && Files.exists(goldenFile)) {
                    T shared = MAPPER.readValue(goldenFile.toFile(), type);
                    if (comparator.apply(shared, actual).isEmpty()) {
                        if (Files.deleteIfExists(variant)) {
                            System.out.println("[golden] removed unneeded " + variant);
                        }
                        return;
                    }
                    write(variant, actual);
                    return;
                }
                write(goldenFile, actual);
                return;
            }
            Path file = isArm64() && Files.exists(variant) ? variant : goldenFile;
            if (!Files.exists(file)) {
                fail(
                        "Missing golden file "
                                + file
                                + ". Run ./gradlew test -PupdateGolden to create it, then review it.");
            }
            T expected = MAPPER.readValue(file.toFile(), type);
            List<String> diffs = comparator.apply(expected, actual);
            if (!diffs.isEmpty()) {
                fail(
                        diffs.size()
                                + " golden mismatch(es) against "
                                + file.getFileName()
                                + ":\n  "
                                + String.join("\n  ", diffs)
                                + "\nIf this change is intended, run ./gradlew test -PupdateGolden and review"
                                + " the diff (on arm64 too: devTools/testing/linux/README.md).");
            }
        } catch (IOException e) {
            throw new RuntimeException("Golden file I/O failed for " + goldenFile, e);
        }
    }

    private static void write(Path file, Object value) throws IOException {
        Files.createDirectories(file.getParent());
        Files.writeString(file, MAPPER.writeValueAsString(value) + "\n");
        System.out.println("[golden] wrote " + file);
    }

    /** Adds a difference to {@code d} when {@code |e - a| > tol} (NaN only matches NaN). */
    public static void compareNumber(List<String> d, String p, double e, double a, double tol) {
        num(d, p, e, a, tol);
    }

    /** Returns a human-readable list of differences beyond tolerance (empty if they match). */
    public static List<String> compare(Snapshot expected, Snapshot actual, Tolerances tol) {
        List<String> d = new ArrayList<>();
        if (expected.targetCount() != actual.targetCount()) {
            d.add("targetCount: expected " + expected.targetCount() + ", got " + actual.targetCount());
        }
        int n = Math.min(expected.targets().size(), actual.targets().size());
        for (int i = 0; i < n; i++) {
            compareTarget(
                    "targets[" + i + "]", expected.targets().get(i), actual.targets().get(i), tol, d);
        }
        compareMultiTag(expected.multiTag(), actual.multiTag(), tol, d);
        return d;
    }

    private static void compareTarget(String p, Target e, Target a, Tolerances tol, List<String> d) {
        if (e.fiducialId() != a.fiducialId()) {
            d.add(p + ".fiducialId: expected " + e.fiducialId() + ", got " + a.fiducialId());
            return; // the rest would be noise
        }
        p = p + "(id " + e.fiducialId() + ")";
        if (e.corners().size() != a.corners().size()) {
            d.add(p + ".corners: expected " + e.corners().size() + ", got " + a.corners().size());
        } else {
            for (int c = 0; c < e.corners().size(); c++) {
                Corner ec = e.corners().get(c), ac = a.corners().get(c);
                num(d, p + ".corners[" + c + "].x", ec.x(), ac.x(), tol.pixels());
                num(d, p + ".corners[" + c + "].y", ec.y(), ac.y(), tol.pixels());
            }
        }
        num(d, p + ".area", e.area(), a.area(), tol.area());
        num(d, p + ".yaw", e.yaw(), a.yaw(), tol.degrees());
        num(d, p + ".pitch", e.pitch(), a.pitch(), tol.degrees());
        num(d, p + ".skew", e.skew(), a.skew(), tol.degrees());
        num(d, p + ".poseAmbiguity", e.poseAmbiguity(), a.poseAmbiguity(), tol.scalar());
        pose(d, p + ".bestCameraToTarget", e.bestCameraToTarget(), a.bestCameraToTarget(), tol);
        pose(d, p + ".altCameraToTarget", e.altCameraToTarget(), a.altCameraToTarget(), tol);
    }

    private static void compareMultiTag(MultiTag e, MultiTag a, Tolerances tol, List<String> d) {
        if (e == null || a == null) {
            if (e != a)
                d.add(
                        "multiTag: expected "
                                + (e == null ? "none" : "a result")
                                + ", got "
                                + (a == null ? "none" : "a result"));
            return;
        }
        if (!Objects.equals(e.fiducialIdsUsed(), a.fiducialIdsUsed())) {
            d.add(
                    "multiTag.fiducialIdsUsed: expected "
                            + e.fiducialIdsUsed()
                            + ", got "
                            + a.fiducialIdsUsed());
        }
        pose(d, "multiTag.best", e.best(), a.best(), tol);
        num(d, "multiTag.bestReprojErr", e.bestReprojErr(), a.bestReprojErr(), tol.scalar());
        pose(d, "multiTag.alt", e.alt(), a.alt(), tol);
        num(d, "multiTag.altReprojErr", e.altReprojErr(), a.altReprojErr(), tol.scalar());
        num(d, "multiTag.ambiguity", e.ambiguity(), a.ambiguity(), tol.scalar());
    }

    private static void pose(List<String> d, String p, Pose e, Pose a, Tolerances tol) {
        if (e == null || a == null) {
            if (e != a) d.add(p + ": expected " + e + ", got " + a);
            return;
        }
        num(d, p + ".x", e.x(), a.x(), tol.meters());
        num(d, p + ".y", e.y(), a.y(), tol.meters());
        num(d, p + ".z", e.z(), a.z(), tol.meters());
        // Relative rotation r = conj(e) * a. Its angle is 2*atan2(|vec(r)|, |w(r)|), which stays
        // accurate near zero (unlike acos of the dot product).
        double rw = e.qw() * a.qw() + e.qx() * a.qx() + e.qy() * a.qy() + e.qz() * a.qz();
        double rx = e.qw() * a.qx() - e.qx() * a.qw() - e.qy() * a.qz() + e.qz() * a.qy();
        double ry = e.qw() * a.qy() + e.qx() * a.qz() - e.qy() * a.qw() - e.qz() * a.qx();
        double rz = e.qw() * a.qz() - e.qx() * a.qy() + e.qy() * a.qx() - e.qz() * a.qw();
        double angleDeg =
                Math.toDegrees(2 * Math.atan2(Math.sqrt(rx * rx + ry * ry + rz * rz), Math.abs(rw)));
        if (angleDeg > tol.degrees()) {
            d.add(
                    String.format("%s.rotation: differs by %.4f deg (tol %.4f)", p, angleDeg, tol.degrees()));
        }
    }

    private static void num(List<String> d, String p, double e, double a, double tol) {
        if (Double.isNaN(e) && Double.isNaN(a)) return;
        if (Math.abs(e - a) > tol || Double.isNaN(e) != Double.isNaN(a)) {
            d.add(
                    String.format(
                            "%s: expected %.6f, got %.6f (|diff| %.6f > tol %.6f)",
                            p, e, a, Math.abs(e - a), tol));
        }
    }
}
