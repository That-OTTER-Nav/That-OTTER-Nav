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

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.DataLogBackgroundWriter;
import edu.wpi.first.util.datalog.DoubleArrayLogEntry;
import edu.wpi.first.util.datalog.StringLogEntry;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Pattern;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;
import org.photonvision.PhotonVersion;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;

/**
 * Keeps VIO's results and diagnostics on this device while VIO runs, as WPILib data logs that
 * AdvantageScope opens: what the robot logs too, but also without a robot, or with a bad network.
 *
 * <p>The values on NetworkTables are logged with the names WPILib's DataLogManager gives them.
 * Added to them are the IMU readings as the estimator gets them, on this device's clock, and the
 * estimator's configuration. Unlike a recording ({@link VioRecorder}) there are no images, so it is
 * small enough to be always on. The oldest files are deleted to stay below a limit.
 */
class VioLog implements AutoCloseable {
    private static final Logger logger = new Logger(VioLog.class, LogGroup.VisionModule);

    static final long MAX_FILE_BYTES = 50_000_000L;
    static final long MAX_TOTAL_BYTES = 200_000_000L;

    /** Nothing is logged when the disk has less than this left. */
    static final long MIN_FREE_BYTES = 500_000_000L;

    private static final double FLUSH_SECONDS = 0.25;
    private static final Pattern NAME = Pattern.compile("vio_(\\d{6})_[0-9_-]+\\.wpilog");

    // Not the raw IMU topic, whose bytes nothing displays
    private static final String[] TOPICS = {
        "pose",
        "stdDevs",
        "stdDevs3d",
        "velocity",
        "onField",
        "fieldPose",
        "status",
        VioDiagnostics.TABLE + "/"
    };

    private final Path root;
    private final NetworkTable vio;
    private final long maxFileBytes, maxTotalBytes;

    private final List<Integer> entryLoggers = new ArrayList<>();
    private int connectionLogger;
    private DataLogBackgroundWriter log; // null while there is none
    private Path file;
    private DoubleArrayLogEntry gyro, accel;
    private StringLogEntry config;
    private String lastConfig = null;

    /**
     * Starts a log. Failing to is not an error for the caller: VIO runs without.
     *
     * @param vio the table of the results, {@link VioManager#feed}
     */
    VioLog(Path root, NetworkTable vio) {
        this(root, vio, MAX_FILE_BYTES, MAX_TOTAL_BYTES);
    }

    VioLog(Path root, NetworkTable vio, long maxFileBytes, long maxTotalBytes) {
        this.root = root;
        this.vio = vio;
        this.maxFileBytes = maxFileBytes;
        this.maxTotalBytes = maxTotalBytes;
        open();
    }

    /** Beside the configuration, as the recordings are. */
    static Path root() {
        return VioRecordings.root().resolveSibling("vio_logs");
    }

    private synchronized void open() {
        try {
            Files.createDirectories(root);
            var old = files(root);
            long total = 0;
            for (var f : old) total += Files.size(f);
            for (var f : old) {
                if (total + maxFileBytes <= maxTotalBytes) break;
                total -= Files.size(f);
                Files.delete(f);
            }
            if (Files.getFileStore(root).getUsableSpace() < MIN_FREE_BYTES) {
                logger.warn("The disk is almost full: VIO's diagnostics are not logged");
                return;
            }
            // Numbered, because the clock of a board without network may go back
            int number = old.isEmpty() ? 1 : number(old.get(old.size() - 1)) + 1;
            var time = DateTimeFormatter.ofPattern("yyyy-MM-dd_HH-mm-ss").format(LocalDateTime.now());
            file = root.resolve(String.format("vio_%06d_%s.wpilog", number, time));
            log =
                    new DataLogBackgroundWriter(
                            root.toString(),
                            file.getFileName().toString(),
                            FLUSH_SECONDS,
                            "That OTTER Nav " + PhotonVersion.versionString);
        } catch (IOException e) {
            logger.error("VIO's diagnostics are not logged", e);
            return;
        }
        var nt = vio.getInstance();
        for (var topic : TOPICS) follow(nt, vio.getPath() + "/" + topic);
        // How to read the poses, and how well the clocks agree
        follow(nt, "/.schema/");
        follow(nt, "/photonvision/.timesync/");
        connectionLogger = nt.startConnectionDataLog(log, "NTConnection");
        gyro = new DoubleArrayLogEntry(log, "vio/imu/gyro");
        accel = new DoubleArrayLogEntry(log, "vio/imu/accel");
        config = new StringLogEntry(log, "vio/config", "", "json");
        if (lastConfig != null) config.append(lastConfig);
        logger.info("Logging VIO's diagnostics to " + file);
    }

    private void follow(NetworkTableInstance nt, String prefix) {
        entryLoggers.add(nt.startEntryDataLog(log, prefix, "NT:" + prefix));
    }

    /** As {@link VioManager#onImu}. */
    synchronized void imu(long[] timesNanos, double[] v) {
        if (log == null) return;
        for (int i = 0; i < timesNanos.length; i++) {
            long micros = timesNanos[i] / 1000;
            int k = 6 * i;
            gyro.append(new double[] {v[k], v[k + 1], v[k + 2]}, micros);
            accel.append(new double[] {v[k + 3], v[k + 4], v[k + 5]}, micros);
        }
    }

    /** What an estimator was started with. */
    synchronized void config(String json) {
        lastConfig = json;
        if (log != null) config.append(json);
    }

    /** Goes on in a new file when this one is large. Call now and then. */
    synchronized void rotate() {
        try {
            if (log == null || !Files.exists(file) || Files.size(file) < maxFileBytes) return;
        } catch (IOException e) {
            return; // It is only checked again
        }
        close();
        open();
    }

    @Override
    public synchronized void close() {
        if (log == null) return;
        for (int handle : entryLoggers) NetworkTableInstance.stopEntryDataLog(handle);
        entryLoggers.clear();
        NetworkTableInstance.stopConnectionDataLog(connectionLogger);
        DataLog closing = log;
        log = null;
        closing.close();
    }

    // ---- The files ------------------------------------------------------------------------------

    private static int number(Path file) {
        var m = NAME.matcher(file.getFileName().toString());
        return m.matches() ? Integer.parseInt(m.group(1)) : 0;
    }

    /** The logs, oldest first. Nothing else that may be in the folder. */
    static List<Path> files(Path root) throws IOException {
        if (!Files.isDirectory(root)) return List.of();
        try (var all = Files.list(root)) {
            return all.filter(f -> NAME.matcher(f.getFileName().toString()).matches()).sorted().toList();
        }
    }

    /** Also the one being written, up to now. */
    static void zip(List<Path> files, OutputStream to) throws IOException {
        try (var zip = new ZipOutputStream(to)) {
            for (var f : files) {
                zip.putNextEntry(new ZipEntry(f.getFileName().toString()));
                Files.copy(f, zip);
                zip.closeEntry();
            }
        }
    }
}
