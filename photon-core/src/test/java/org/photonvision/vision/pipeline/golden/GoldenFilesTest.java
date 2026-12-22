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

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;

/** photonvision-vio: arm64 golden variants. */
public class GoldenFilesTest {
    @Test
    public void variantNaming() {
        Path shared = Path.of("golden", "apriltag", "2024_Amp_85in.json");
        Path variant = GoldenFiles.arm64Variant(shared);
        assertEquals(Path.of("golden", "apriltag", "2024_Amp_85in.arm64.json"), variant);
        assertTrue(GoldenFiles.isArchVariant(variant));
        assertFalse(GoldenFiles.isArchVariant(shared));
    }

    /** Every variant must sit beside a shared golden of the same case. */
    @Test
    public void everyVariantHasASharedGolden() throws IOException {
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
