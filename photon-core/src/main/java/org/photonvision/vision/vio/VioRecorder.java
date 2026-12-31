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
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ObjectNode;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N4;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.nio.file.StandardOpenOption;
import java.time.Instant;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.CompletionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.RejectedExecutionException;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import org.opencv.core.Mat;
import org.opencv.core.MatOfByte;
import org.opencv.core.MatOfInt;
import org.opencv.imgcodecs.Imgcodecs;
import org.photonvision.PhotonVersion;
import org.photonvision.common.hardware.compute.ComputeManager;
import org.photonvision.common.hardware.compute.ThreadRole;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;

/**
 * Saves what the estimator is given and what it answers, in the layout our replay tools read
 * (devTools/datasets/FORMAT.md), so that a problem seen on a robot can be replayed on a desk.
 *
 * <p>Next to the raw stereo images and IMU readings, {@code live/} holds the estimator's
 * configuration and its results as they were on the robot; {@code vioReplay DIR --live} runs the
 * same code on the recording and compares.
 *
 * <p>The images are compressed and written by threads of its own, on the CPUs for background work.
 * When those or the disk cannot keep up, whole pairs are left out and counted; the estimator never
 * waits. Robots are switched off without warning, so the tables are written every second.
 */
class VioRecorder {
    private static final Logger logger = new Logger(VioRecorder.class, LogGroup.VisionModule);
    private static final ObjectMapper mapper = new ObjectMapper();

    /** Recording stops when the disk has less than this left. */
    static final long MIN_FREE_BYTES = 1_000_000_000L;

    /** Pairs waiting to be written: about a second's, 60 MB at 1280x800. */
    private static final int MAX_WAITING = 30;

    private static final int ENCODERS = 4;
    private static final long FLUSH_NANOS = 1_000_000_000L;

    /** What a recording needs to know at its start. */
    record Setup(
            VioSettings settings,
            StereoCalibrator.Lens left,
            StereoCalibrator.Lens right,
            ObjectNode estimatorConfig,
            boolean withImu,
            double cameraFps,
            double imuHz) {}

    private interface Step {
        void run() throws IOException;
    }

    /** Rows of a table that are not on the disk yet. */
    private static class Table {
        private final Path path;
        private final StringBuilder rows = new StringBuilder();

        Table(Path path, String header) throws IOException {
            this.path = path;
            Files.createDirectories(path.getParent());
            Files.writeString(path, header);
        }

        void flush() throws IOException {
            if (rows.isEmpty()) return;
            // Whole rows in one go: what is cut short by a power loss is at most the last one
            Files.writeString(path, rows, StandardOpenOption.APPEND);
            rows.setLength(0);
        }
    }

    private final Path dir;
    private final ObjectNode meta;
    private final Table left, right, pairTable, imu, fieldPoses, results;
    private final LinkedBlockingQueue<Step> steps = new LinkedBlockingQueue<>();
    private final ExecutorService encoders;
    private final Thread writer;
    private final AtomicInteger waiting = new AtomicInteger();
    private final long startNanos = System.nanoTime();
    private volatile boolean stopping = false;
    private volatile String problem = null;
    private volatile int pairs = 0, dropped = 0;
    private volatile long imuReadings = 0, bytes = 0;
    private volatile long endNanos = 0;
    private volatile long freeBytes;

    /**
     * Starts a recording in a new folder under root.
     *
     * @throws IllegalStateException with a message for the user
     */
    VioRecorder(Path root, Setup setup) throws IOException {
        Files.createDirectories(root);
        freeBytes = Files.getFileStore(root).getUsableSpace();
        if (freeBytes < MIN_FREE_BYTES) {
            throw new IllegalStateException(
                    "The disk is almost full. Delete old recordings to make room.");
        }
        dir = newFolder(root);
        var mav = dir.resolve("mav0");
        String images = "#timestamp [ns],filename\n";
        left = new Table(mav.resolve("cam0").resolve("data.csv"), images);
        right = new Table(mav.resolve("cam1").resolve("data.csv"), images);
        for (String cam : new String[] {"cam0", "cam1"}) {
            Files.createDirectories(mav.resolve(cam).resolve("data"));
        }
        var live = dir.resolve("live");
        pairTable =
                new Table(
                        live.resolve("pairs.csv"),
                        "#timestamp [ns],left captured [ns],right captured [ns],left sequence,"
                                + "right sequence\n");
        fieldPoses =
                new Table(
                        live.resolve("field_poses.csv"),
                        "#given with pair [ns],timestamp [ns],id,x [m],y [m],z [m],q_w,q_x,q_y,q_z,"
                                + "position sigma [m],yaw sigma [rad]\n");
        results = new Table(live.resolve("results.jsonl"), "");
        imu =
                setup.withImu
                        ? new Table(
                                mav.resolve("imu0").resolve("data.csv"),
                                "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                                        + "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
                        : null;
        writeCalibration(mav, setup);
        Files.writeString(live.resolve("config.json"), VioConfigJson.write(setup.estimatorConfig));
        meta = describe(setup);
        if (setup.estimatorConfig.has("tags")) {
            Files.writeString(
                    dir.resolve("field.json"), setup.estimatorConfig.get("tags").get("layout").toString());
        }
        writeMeta();

        encoders =
                Executors.newFixedThreadPool(
                        ENCODERS,
                        r -> {
                            var t =
                                    new Thread(
                                            () -> {
                                                ComputeManager.getInstance().applyToCurrentThread(ThreadRole.BACKGROUND);
                                                r.run();
                                            },
                                            "VIO recording images");
                            t.setDaemon(true);
                            return t;
                        });
        writer = new Thread(this::run, "VIO recording");
        writer.setDaemon(true);
        writer.start();
        logger.info("Recording to " + dir.toAbsolutePath());
    }

    private static Path newFolder(Path root) throws IOException {
        // The clock of a board without network may have shown this time before
        String name =
                "vio_" + DateTimeFormatter.ofPattern("yyyy-MM-dd_HH-mm-ss").format(LocalDateTime.now());
        var dir = root.resolve(name);
        for (int i = 2; Files.exists(dir); i++) dir = root.resolve(name + "_" + i);
        return Files.createDirectory(dir);
    }

    // ---- What comes in, from any thread ---------------------------------------------------------

    /** Copies the images. */
    void pair(
            long stamp,
            Mat leftGray,
            long leftNanos,
            long leftSeq,
            Mat rightGray,
            long rightNanos,
            long rightSeq) {
        if (stopping) return;
        if (waiting.get() >= MAX_WAITING) {
            synchronized (this) {
                dropped++;
            }
            return;
        }
        String file = stamp + ".png";
        CompletableFuture<Integer> l, r;
        try {
            l = save(leftGray.clone(), "cam0", file);
            r = save(rightGray.clone(), "cam1", file);
        } catch (RejectedExecutionException e) {
            return; // It ended just now
        }
        waiting.incrementAndGet();
        steps.add(
                () -> {
                    try {
                        long size = l.join() + r.join();
                        left.rows.append(stamp).append(',').append(file).append('\n');
                        right.rows.append(stamp).append(',').append(file).append('\n');
                        pairTable
                                .rows
                                .append(stamp)
                                .append(',')
                                .append(leftNanos)
                                .append(',')
                                .append(rightNanos)
                                .append(',')
                                .append(leftSeq)
                                .append(',')
                                .append(rightSeq)
                                .append('\n');
                        pairs++;
                        bytes += size;
                    } catch (CompletionException e) {
                        throw new IOException(e.getCause());
                    } finally {
                        waiting.decrementAndGet();
                    }
                });
    }

    private CompletableFuture<Integer> save(Mat image, String cam, String file) {
        var path = dir.resolve("mav0").resolve(cam).resolve("data").resolve(file);
        return CompletableFuture.supplyAsync(
                () -> {
                    var png = new MatOfByte();
                    // Lossless either way; level 1 is the quickest that still halves the size
                    var options = new MatOfInt(Imgcodecs.IMWRITE_PNG_COMPRESSION, 1);
                    try {
                        if (!Imgcodecs.imencode(".png", image, png, options)) {
                            throw new IOException("an image could not be compressed");
                        }
                        var data = png.toArray();
                        Files.write(path, data);
                        return data.length;
                    } catch (IOException e) {
                        throw new CompletionException(e);
                    } finally {
                        image.release();
                        png.release();
                        options.release();
                    }
                },
                encoders);
    }

    /** As {@link VioManager#onImu}. */
    void imu(long[] timesNanos, double[] values) {
        if (stopping || imu == null || timesNanos.length == 0) return;
        steps.add(
                () -> {
                    for (int i = 0; i < timesNanos.length; i++) {
                        imu.rows.append(timesNanos[i]);
                        for (int k = 0; k < 6; k++) imu.rows.append(',').append(values[6 * i + k]);
                        imu.rows.append('\n');
                    }
                    imuReadings += timesNanos.length;
                });
    }

    /** What robot code said about where the robot is, as the estimator got it before a pair. */
    void fieldPose(long pairStamp, FieldPose p) {
        if (stopping) return;
        steps.add(
                () -> {
                    var row = fieldPoses.rows;
                    row.append(pairStamp).append(',').append(p.timeNanos()).append(',').append(p.id());
                    for (double v : p.pose()) row.append(',').append(v);
                    row.append(',').append(p.positionSigma()).append(',').append(p.yawSigma()).append('\n');
                });
    }

    /** One frame's result, and how old the images were by then. */
    void result(long pairStamp, JsonNode frame, double latencyMs) {
        if (stopping) return;
        steps.add(
                () -> {
                    ObjectNode row = frame.deepCopy();
                    // Its own timestampNs has the learned time offset in it
                    row.put("pairNs", pairStamp);
                    row.put("latencyMs", latencyMs);
                    results.rows.append(mapper.writeValueAsString(row)).append('\n');
                });
    }

    /** Ends the recording. What has come in is still written, on the recording's own thread. */
    void stop() {
        stopping = true;
    }

    /** Waits for the recording to be complete after {@link #stop}. */
    boolean join(long millis) throws InterruptedException {
        writer.join(millis);
        return !writer.isAlive();
    }

    // ---- What the web UI shows ------------------------------------------------------------------

    /** Why the recording ended by itself, or null. */
    String problem() {
        return problem;
    }

    boolean stopped() {
        return stopping;
    }

    String name() {
        return dir.getFileName().toString();
    }

    /** Whether files are still being written. */
    boolean writing() {
        return writer.isAlive();
    }

    Map<String, Object> status() {
        var out = new LinkedHashMap<String, Object>();
        out.put("name", name());
        out.put("seconds", seconds());
        out.put("pairs", pairs);
        out.put("dropped", dropped);
        out.put("imuReadings", imuReadings);
        out.put("bytes", bytes);
        out.put("freeBytes", freeBytes);
        return out;
    }

    private double seconds() {
        return ((endNanos != 0 ? endNanos : System.nanoTime()) - startNanos) * 1e-9;
    }

    // ---- The writer -----------------------------------------------------------------------------

    private void run() {
        ComputeManager.getInstance().applyToCurrentThread(ThreadRole.BACKGROUND);
        long flushed = System.nanoTime();
        try {
            while (true) {
                boolean last = stopping;
                var step = steps.poll(last ? 0 : 100, TimeUnit.MILLISECONDS);
                if (step != null) step.run();
                else if (last) break;
                if (System.nanoTime() - flushed > FLUSH_NANOS) {
                    flushed = System.nanoTime();
                    flush();
                    freeBytes = Files.getFileStore(dir).getUsableSpace();
                    if (freeBytes < MIN_FREE_BYTES && !stopping) {
                        problem = "The recording stopped because the disk is almost full.";
                        stopping = true;
                    }
                }
            }
        } catch (IOException e) {
            problem = "The recording stopped: writing it failed (" + e.getMessage() + ").";
            logger.error("Recording to " + dir + " failed", e);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } finally {
            stopping = true;
            endNanos = System.nanoTime();
            encoders.shutdown();
            try {
                flush();
                writeMeta();
            } catch (IOException e) {
                logger.error("Could not finish the recording " + dir, e);
            }
        }
        logger.info("Recorded " + pairs + " pairs to " + dir + ", left out " + dropped);
    }

    private void flush() throws IOException {
        // The images named in them are written already
        left.flush();
        right.flush();
        pairTable.flush();
        fieldPoses.flush();
        results.flush();
        if (imu != null) imu.flush();
    }

    private ObjectNode describe(Setup setup) {
        var s = setup.settings;
        var out = mapper.createObjectNode();
        out.put("format", "photonvision-vio-dataset");
        out.put("version", 1);
        out.put("source", "photonvision-vio");
        out.put("license", "not published");
        // Whether the cameras are triggered together is not known here; live/pairs.csv has the times
        out.putObject("stereo").put("baseline_m", s.stereo.baselineMeters);
        if (setup.withImu) out.put("imu_model", s.imuPreset);
        else out.putNull("imu_model");
        if (setup.estimatorConfig.has("tags")) out.put("tag_size_m", s.tagSizeMeters);
        out.put("notes", "Recorded by the PhotonVision server.");
        out.putObject("recording")
                .put("server_version", PhotonVersion.versionString)
                .put("started", Instant.now().toString());
        return out;
    }

    /** At the start, and again at the end with the counts. Without them, the power went first. */
    private void writeMeta() throws IOException {
        if (endNanos != 0) {
            var r = (ObjectNode) meta.get("recording");
            r.put("seconds", seconds());
            r.put("pairs", pairs);
            r.put("dropped_pairs", dropped);
            r.put("imu_readings", imuReadings);
            if (problem != null) r.put("problem", problem);
        }
        var file = dir.resolve("photonvision.json");
        var fresh = dir.resolve("photonvision.json.new");
        mapper.writerWithDefaultPrettyPrinter().writeValue(fresh.toFile(), meta);
        Files.move(fresh, file, StandardCopyOption.REPLACE_EXISTING);
    }

    // ---- sensor.yaml ----------------------------------------------------------------------------

    /** The body is the IMU where there is one, otherwise the robot. */
    private static void writeCalibration(Path mav, Setup setup) throws IOException {
        var s = setup.settings;
        double[] camera =
                opticalFrom((setup.withImu ? s.imuToCamera : s.robotToCamera).toTransform().toMatrix());
        writeCamera(mav.resolve("cam0"), setup, setup.left.with(s.stereo.leftRefined), camera);
        writeCamera(
                mav.resolve("cam1"),
                setup,
                setup.right.with(s.stereo.rightRefined),
                times(camera, s.stereo.leftFromRight));
        if (setup.withImu) {
            var yaml = new StringBuilder("sensor_type: imu\n");
            yaml.append(pose(new double[] {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}));
            yaml.append("rate_hz: ").append(rate(setup.imuHz)).append('\n');
            // With these the replay tools also expect a gyro and accelerometer that were not zeroed, as
            // the live estimator does. (A calibration run without a model has none.)
            var model = setup.estimatorConfig.path("imu_preset").path("model");
            for (String[] name :
                    new String[][] {
                        {"gyroscope_noise_density", "gyro_noise_density"},
                        {"gyroscope_random_walk", "gyro_bias_random_walk"},
                        {"accelerometer_noise_density", "accel_noise_density"},
                        {"accelerometer_random_walk", "accel_bias_random_walk"}
                    }) {
                if (model.has(name[1])) {
                    yaml.append(name[0]).append(": ").append(model.get(name[1])).append('\n');
                }
            }
            Files.writeString(mav.resolve("imu0").resolve("sensor.yaml"), yaml);
        }
    }

    private static void writeCamera(
            Path cam, Setup setup, StereoCalibrator.Lens lens, double[] bodyFromCamera)
            throws IOException {
        double[] d = lens.distortion();
        for (int i = 8; i < d.length; i++) {
            if (d[i] != 0) {
                throw new IllegalStateException("The camera's lens model cannot be recorded.");
            }
        }
        var out = new StringBuilder("sensor_type: camera\n");
        out.append(pose(bodyFromCamera));
        out.append("rate_hz: ").append(rate(setup.cameraFps)).append('\n');
        out.append("resolution: [")
                .append(setup.settings.stereo.width)
                .append(", ")
                .append(setup.settings.stereo.height)
                .append("]\n");
        out.append("camera_model: pinhole\nintrinsics: ").append(list(lens.intrinsics(), 0, 4));
        out.append("\ndistortion_model: radial-tangential\ndistortion_coefficients: ");
        out.append(list(d, 0, 4)).append('\n');
        if (d.length > 4) out.append("distortion_k3: ").append(d[4]).append('\n');
        if (d.length >= 8) {
            out.append("distortion_rational: ").append(list(d, 5, 8)).append('\n');
        }
        Files.writeString(cam.resolve("sensor.yaml"), out);
    }

    private static String rate(double hz) {
        return String.format(Locale.ROOT, "%.1f", hz);
    }

    private static String list(double[] v, int from, int to) {
        var out = new StringBuilder("[");
        for (int i = from; i < to; i++) {
            if (i > from) out.append(", ");
            out.append(i < v.length ? v[i] : 0.0);
        }
        return out.append(']').toString();
    }

    private static String pose(double[] m) {
        return "T_BS:\n  cols: 4\n  rows: 4\n  data: " + list(m, 0, 16) + "\n";
    }

    /** A camera's mount in WPILib axes as the pose of its optical frame, row by row. */
    private static double[] opticalFrom(Matrix<N4, N4> m) {
        var out = new double[16];
        for (int i = 0; i < 4; i++) {
            // The optical x is right, y down, z forward
            out[4 * i] = 0 - m.get(i, 1);
            out[4 * i + 1] = 0 - m.get(i, 2);
            out[4 * i + 2] = m.get(i, 0);
            out[4 * i + 3] = m.get(i, 3);
        }
        return out;
    }

    private static double[] times(double[] a, double[] b) {
        var out = new double[16];
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                for (int k = 0; k < 4; k++) out[4 * i + j] += a[4 * i + k] * b[4 * k + j];
            }
        }
        return out;
    }
}
