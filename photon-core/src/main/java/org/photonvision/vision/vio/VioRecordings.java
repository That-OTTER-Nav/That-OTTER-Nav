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

import com.fasterxml.jackson.databind.ObjectMapper;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.zip.Deflater;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;
import org.photonvision.common.configuration.PathManager;

/** The recordings on this device ({@link VioRecorder}). */
public final class VioRecordings {
    private static final ObjectMapper mapper = new ObjectMapper();

    private VioRecordings() {}

    /**
     * One recording.
     *
     * @param complete false if it was cut off, by the power for instance; what is there still replays
     */
    public record Recording(String name, double seconds, int pairs, long bytes, boolean complete) {}

    /** Beside the configuration, not in it: exporting the settings packs that whole folder. */
    static Path root() {
        var config = PathManager.getInstance().getRootFolder().toAbsolutePath();
        return config.resolveSibling("vio_recordings");
    }

    static List<Recording> list(Path root) throws IOException {
        var out = new ArrayList<Recording>();
        if (!Files.isDirectory(root)) return out;
        try (var dirs = Files.list(root)) {
            for (var dir : dirs.sorted(Comparator.reverseOrder()).toList()) {
                var meta = dir.resolve("photonvision.json");
                if (!Files.exists(meta)) continue;
                var r = mapper.readTree(meta.toFile()).path("recording");
                long bytes = 0;
                try (var files = Files.walk(dir)) {
                    for (var f : files.filter(Files::isRegularFile).toList()) bytes += Files.size(f);
                }
                out.add(
                        new Recording(
                                dir.getFileName().toString(),
                                r.path("seconds").asDouble(),
                                r.path("pairs").asInt(),
                                bytes,
                                r.has("seconds")));
            }
        }
        return out;
    }

    /**
     * The folder of a recording.
     *
     * @throws IllegalArgumentException with a message for the user, for anything that is not one
     */
    static Path find(Path root, String name) {
        // Names as VioRecorder gives them, so that nothing outside the folder can be reached
        if (name != null && name.matches("vio_[0-9_-]+")) {
            var dir = root.resolve(name);
            if (Files.exists(dir.resolve("photonvision.json"))) return dir;
        }
        throw new IllegalArgumentException("There is no such recording.");
    }

    /** Packs a recording. The images are compressed already, so this only puts them together. */
    static void zip(Path dir, OutputStream to) throws IOException {
        try (var zip = new ZipOutputStream(to);
                var files = Files.walk(dir)) {
            zip.setLevel(Deflater.NO_COMPRESSION);
            for (var f : files.filter(Files::isRegularFile).toList()) {
                var name = dir.getParent().relativize(f).toString().replace('\\', '/');
                zip.putNextEntry(new ZipEntry(name));
                Files.copy(f, zip);
                zip.closeEntry();
            }
        }
    }

    static void delete(Path dir) throws IOException {
        // The description last: until then it is still listed, and can be deleted again
        var meta = dir.resolve("photonvision.json");
        try (var files = Files.walk(dir)) {
            for (var f : files.sorted(Comparator.reverseOrder()).toList()) {
                if (!f.equals(dir) && !f.equals(meta)) Files.delete(f);
            }
        }
        Files.delete(meta);
        Files.delete(dir);
    }
}
