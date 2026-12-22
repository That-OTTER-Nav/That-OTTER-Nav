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
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;
import org.photonvision.vision.pipeline.golden.GoldenFiles.Tolerances;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.Corner;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.MultiTag;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.Pose;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.Snapshot;
import org.photonvision.vision.pipeline.golden.GoldenSnapshot.Target;

/** Checks that the golden comparator flags regressions just beyond tolerance and nothing less. */
public class GoldenFilesTest {
    private static final Tolerances TOL = Tolerances.DEFAULT;

    private static Pose pose(double x, double y, double z, double rollDeg) {
        return Pose.of(
                new Transform3d(
                        new Translation3d(x, y, z), new Rotation3d(Math.toRadians(rollDeg), 0.2, 0.3)));
    }

    private static Snapshot snapshot(
            double cornerX, Pose tagPose, Pose fieldPose, List<Integer> ids) {
        var target =
                new Target(
                        3,
                        List.of(
                                new Corner(cornerX, 100),
                                new Corner(150, 100),
                                new Corner(150, 50),
                                new Corner(100, 50)),
                        1.25,
                        10.0,
                        -5.0,
                        0.0,
                        0.05,
                        tagPose,
                        tagPose);
        MultiTag multi =
                fieldPose == null ? null : new MultiTag(ids, fieldPose, 0.4, fieldPose, 0.6, 0.0);
        return new Snapshot(1, List.of(target), multi);
    }

    private static final Pose TAG = pose(2.0, 0.1, 0.0, 10);
    private static final Pose FIELD = pose(13.5, 7.6, 0.72, 5);
    private static final Snapshot BASE = snapshot(100, TAG, FIELD, List.of(3, 4));

    @Test
    public void identicalMatches() {
        assertTrue(GoldenFiles.compare(BASE, BASE, TOL).isEmpty());
    }

    @Test
    public void withinToleranceMatches() {
        var actual =
                snapshot(
                        100.4, pose(2.0009, 0.1, 0.0, 10.09), pose(13.5009, 7.6, 0.72, 5.09), List.of(3, 4));
        assertEquals(List.of(), GoldenFiles.compare(BASE, actual, TOL));
    }

    @Test
    public void cornerShiftIsFlagged() {
        var diffs = GoldenFiles.compare(BASE, snapshot(100.6, TAG, FIELD, List.of(3, 4)), TOL);
        assertEquals(1, diffs.size(), diffs.toString());
        assertTrue(diffs.get(0).contains("corners[0].x"));
    }

    @Test
    public void tagTranslationIsFlagged() {
        var diffs =
                GoldenFiles.compare(
                        BASE, snapshot(100, pose(2.002, 0.1, 0.0, 10), FIELD, List.of(3, 4)), TOL);
        assertTrue(diffs.stream().anyMatch(s -> s.contains("bestCameraToTarget.x")), diffs.toString());
    }

    @Test
    public void tagRotationIsFlagged() {
        var diffs =
                GoldenFiles.compare(
                        BASE, snapshot(100, pose(2.0, 0.1, 0.0, 10.2), FIELD, List.of(3, 4)), TOL);
        assertTrue(
                diffs.stream().anyMatch(s -> s.contains("bestCameraToTarget.rotation")), diffs.toString());
    }

    @Test
    public void multiTagPoseIsFlagged() {
        var diffs =
                GoldenFiles.compare(
                        BASE, snapshot(100, TAG, pose(13.5, 7.602, 0.72, 5), List.of(3, 4)), TOL);
        assertTrue(diffs.stream().anyMatch(s -> s.contains("multiTag.best.y")), diffs.toString());
    }

    @Test
    public void multiTagIdsAndPresenceAreFlagged() {
        assertTrue(
                GoldenFiles.compare(BASE, snapshot(100, TAG, FIELD, List.of(3)), TOL).stream()
                        .anyMatch(s -> s.contains("fiducialIdsUsed")));
        assertTrue(
                GoldenFiles.compare(BASE, snapshot(100, TAG, null, null), TOL).stream()
                        .anyMatch(s -> s.startsWith("multiTag:")));
    }

    @Test
    public void quaternionSignDoesNotMatter() {
        var q = new Pose(1, 2, 3, 0.5, 0.5, 0.5, 0.5);
        var negQ = new Pose(1, 2, 3, -0.5, -0.5, -0.5, -0.5);
        var a = new Snapshot(0, List.of(), new MultiTag(List.of(1, 2), q, 0, q, 0, 0));
        var b = new Snapshot(0, List.of(), new MultiTag(List.of(1, 2), negQ, 0, negQ, 0, 0));
        assertTrue(GoldenFiles.compare(a, b, TOL).isEmpty());
    }

    // photonvision-vio: arm64 golden variants

    @Test
    public void arm64VariantNaming() {
        Path shared = Path.of("golden", "apriltag", "2024_Amp_85in.json");
        Path variant = GoldenFiles.arm64Variant(shared);
        assertEquals(Path.of("golden", "apriltag", "2024_Amp_85in.arm64.json"), variant);
        assertTrue(GoldenFiles.isArchVariant(variant));
        assertFalse(GoldenFiles.isArchVariant(shared));
    }

    /** Every arm64 variant must sit beside a shared golden of the same case. */
    @Test
    public void everyArm64VariantHasASharedGolden() throws IOException {
        Path root = GoldenFiles.goldenDir("apriltag").getParent();
        try (Stream<Path> files = Files.walk(root)) {
            files
                    .filter(GoldenFiles::isArchVariant)
                    .forEach(
                            v -> {
                                String shared = v.getFileName().toString().replace(".arm64.json", ".json");
                                assertTrue(
                                        Files.exists(v.resolveSibling(shared)), v + " has no shared golden " + shared);
                            });
        }
    }
}
