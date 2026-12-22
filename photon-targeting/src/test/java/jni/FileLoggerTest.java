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

package jni;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.fail;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.util.RuntimeLoader;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import org.photonvision.common.hardware.Platform;
import org.photonvision.jni.LibraryLoader;
import org.photonvision.jni.QueuedFileLogger;

public class FileLoggerTest {
    @BeforeAll
    public static void load() throws IOException {
        if (!LibraryLoader.loadWpiLibraries()) {
            fail();
        }
        RuntimeLoader.loadLibrary("photontargetingJNI");

        HAL.initialize(1000, 0);
    }

    @AfterAll
    public static void teardown() {
        HAL.shutdown();
    }

    /**
     * photonvision-vio: watches a temp file this test writes, instead of /var/log/kern.log. Where
     * that file doesn't exist (CI containers, journald-only systems) upstream's version hung forever
     * in stop(): wpi::FileLogger's reader thread blocks on an inotify descriptor that has no watch,
     * and its destructor joins that thread. The timeout turns any such hang into a failure.
     */
    @Test
    @Timeout(30)
    public void readsAppendedLines() throws Exception {
        assumeTrue(Platform.isLinux());

        Path file = Files.createTempFile("photon-filelogger", ".log");
        try {
            var logger = new QueuedFileLogger(file.toString());
            Thread.sleep(200); // let the reader thread seek to the end and start watching
            Files.writeString(file, "first line\nsecond line\n", StandardOpenOption.APPEND);

            List<String> lines = new ArrayList<>();
            long deadline = System.currentTimeMillis() + 5000;
            while (lines.size() < 2 && System.currentTimeMillis() < deadline) {
                for (String l : logger.getNewlines()) {
                    if (!l.isEmpty()) lines.add(l);
                }
                Thread.sleep(20);
            }
            logger.stop();
            assertEquals(List.of("first line", "second line"), lines);
            assertEquals(0, logger.getNewlines().length, "no data after stop");
        } finally {
            Files.deleteIfExists(file);
        }
    }
}
