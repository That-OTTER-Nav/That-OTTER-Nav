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

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.util.datalog.DataLogReader;
import java.net.ServerSocket;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeSet;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.CleanupMode;
import org.junit.jupiter.api.io.TempDir;
import org.opencv.core.Mat;
import org.photonvision.PhotonVio;
import org.photonvision.PhotonVio.ImuReading;
import org.photonvision.PhotonVio.VioEstimate;
import org.photonvision.PhotonVio.VioStatus;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.configuration.ConfigManager;
import org.photonvision.common.dataflow.networktables.NetworkTablesManager;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameStaticProperties;
import org.photonvision.vision.frame.FrameThresholdType;
import org.photonvision.vision.opencv.CVMat;

/**
 * What robot code gets from a running estimator, over a real NetworkTables connection: the robot is
 * a server of its own, reads with photon-lib's PhotonVio, and shares nothing else with the manager.
 */
public class VioNetworkTest {
    private static final VioManager manager = VioManager.getInstance();
    private static final long SKEW_NANOS = 400_000;

    private static NetworkTableInstance robot;
    private static NetworkTable table;
    private static PhotonVio vio;
    private static Path logs;
    private static Mat[] pair;

    private long sequence = 0;
    private final TreeSet<Long> sentMicros = new TreeSet<>(); // when the pairs were taken
    private final List<VioEstimate> estimates = new ArrayList<>();

    @BeforeAll
    static void connect(@TempDir(cleanup = CleanupMode.NEVER) Path folder) throws Exception {
        LoadJNI.loadLibraries();
        StereoCalibratorTest.load();
        ConfigManager.getInstance().load();
        logs = folder;
        manager.setLogFolder(logs);
        manager.start();
        pair = StereoCalibratorTest.pictures().get(0);

        int port;
        try (var free = new ServerSocket(0)) {
            port = free.getLocalPort();
        }
        robot = NetworkTableInstance.create();
        robot.startServer("", "127.0.0.1", 0, port);
        table = robot.getTable(VioManager.feed().getPath());
        assertEquals("/photonvision/vio/" + NetworkTablesManager.getHostname(), table.getPath());
        // Answers the time synchronization too
        vio = new PhotonVio(robot, NetworkTablesManager.getHostname());
        var nt = NetworkTablesManager.getInstance().getNTInst();
        nt.stopLocal(); // Another test may have left it so, and then nothing connects
        nt.startClient4("photonvision");
        nt.setServer("127.0.0.1", port);
        waitFor("the connection", () -> nt.isConnected() && robot.isConnected());
        waitFor("the clocks", () -> VioManager.timeSyncOffset() != Long.MIN_VALUE);
    }

    @AfterAll
    static void disconnect() {
        NetworkTablesManager.getInstance().getNTInst().stopClient();
        vio.close();
        robot.close();
    }

    @AfterEach
    void off() {
        ConfigManager.getInstance().getConfig().setVioSettings(new VioSettings());
        manager.updateSettings(new VioSettings());
    }

    private static void waitFor(String what, BooleanSupplier done) throws InterruptedException {
        for (int i = 0; i < 1000; i++) {
            if (done.getAsBoolean()) return;
            Thread.sleep(10);
        }
        throw new AssertionError("never came: " + what);
    }

    private static VioSettings settings() {
        var s = new VioSettings();
        s.leftCamera = "L";
        s.rightCamera = "R";
        s.useTags = false;
        s.enabled = true;
        return s;
    }

    /** As measured, without going through the calibration. */
    private static void start(VioSettings s, boolean calibrated) {
        var before = new VioSettings();
        if (calibrated) {
            var c = new VioSettings.StereoCalibration();
            c.leftCamera = "L";
            c.rightCamera = "R";
            c.width = (int) StereoCalibratorTest.SIZE.width;
            c.height = (int) StereoCalibratorTest.SIZE.height;
            c.leftIntrinsics = StereoCalibratorTest.LEFT.intrinsics();
            c.rightIntrinsics = StereoCalibratorTest.RIGHT.intrinsics();
            c.leftFromRight = new double[] {1, 0, 0, 0.12, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            c.baselineMeters = 0.12;
            before.stereo = c;
        }
        ConfigManager.getInstance().getConfig().setVioSettings(before);
        manager.updateSettings(s);
    }

    private void send(String camera, Mat gray, StereoCalibrator.Lens lens, long stamp) {
        var frame =
                new Frame(
                        sequence,
                        new CVMat(gray.clone()),
                        new CVMat(),
                        FrameThresholdType.NONE,
                        stamp,
                        new FrameStaticProperties(
                                gray.cols(), gray.rows(), 70, VioManagerTest.calibration(lens)));
        manager.onFrame(camera, frame);
        frame.release();
    }

    /** Runs the cameras, and robot code's loop with its IMU, until something happens. */
    private void driveUntil(String what, boolean withImu, BooleanSupplier done)
            throws InterruptedException {
        for (int i = 0; i < 400; i++) {
            long now = NetworkTablesJNI.now() * 1000;
            sequence++;
            sentMicros.add((now + SKEW_NANOS / 2) / 1000);
            send("L", pair[0], StereoCalibratorTest.LEFT, now);
            send("R", pair[1], StereoCalibratorTest.RIGHT, now + SKEW_NANOS);
            for (int k = 0; k < 6; k++) {
                if (withImu) {
                    vio.sendImu(new ImuReading(NetworkTablesJNI.now() * 1e-6, 0, 0, 0, 0, 0, 9.80665));
                }
                Thread.sleep(5);
            }
            estimates.addAll(vio.getAllUnreadEstimates());
            if (done.getAsBoolean()) return;
        }
        throw new AssertionError("never came: " + what + "; at the end: " + manager.status());
    }

    /** Every estimate has the time its own images were taken. */
    private void checkTimes() {
        double last = 0;
        for (var e : estimates) {
            long micros = Math.round(e.timestampSeconds() * 1e6);
            var before = sentMicros.floor(micros);
            var after = sentMicros.ceiling(micros);
            long off =
                    Math.min(
                            before == null ? Long.MAX_VALUE : micros - before,
                            after == null ? Long.MAX_VALUE : after - micros);
            assertTrue(off < 5_000, "off by " + off + " us");
            assertTrue(e.timestampSeconds() > last);
            last = e.timestampSeconds();
        }
    }

    @Test
    void robotCodeGetsWhatTheEstimatorSays() throws Exception {
        vio.getAllUnreadEstimates();
        start(settings(), true);
        waitFor("starting", () -> vio.getStatus() == VioStatus.STARTING);
        driveUntil("estimates", false, () -> estimates.size() >= 10);
        assertEquals(VioStatus.RUNNING, vio.getStatus());
        checkTimes();
        for (var e : estimates) {
            assertFalse(e.onField());
            assertEquals(0, e.estimatedPose().getTranslation().getNorm(), 0.02); // It stands still
            assertEquals(0, e.velocity().getNorm(), 0.2);
            for (int k = 0; k < 3; k++) assertTrue(e.stdDevs().get(k, 0) > 0);
        }

        // Robot code says where it is, and gets poses from there
        var place = new Pose3d(3, 2, 0, new Rotation3d(0, 0, Math.PI / 2));
        estimates.clear();
        assertFalse(vio.isFieldPoseApplied());
        driveUntil(
                "the pose from robot code",
                false,
                () -> {
                    if (!vio.isFieldPoseApplied()) vio.setFieldPose(place, 0.05, 0.02);
                    return estimates.stream().filter(VioEstimate::onField).count() >= 5;
                });
        assertTrue(vio.isFieldPoseApplied());
        boolean placed = false;
        for (var e : estimates) {
            assertTrue(e.onField() || !placed, "it was on the field already");
            placed = e.onField();
            // Never the one while claiming the other
            var expected = placed ? place : new Pose3d();
            assertEquals(
                    0, e.estimatedPose().getTranslation().getDistance(expected.getTranslation()), 0.05);
            assertEquals(expected.getRotation().getZ(), e.estimatedPose().getRotation().getZ(), 0.05);
        }

        // Switched off, nothing says any more that it is on the field
        manager.updateSettings(new VioSettings());
        waitFor("off", () -> vio.getStatus() == VioStatus.OFF);
        waitFor("not applied", () -> !vio.isFieldPoseApplied());
        waitFor("not on the field", () -> !table.getEntry("onField").getBoolean(true));
    }

    @Test
    void theImuGoesThereAndPosesComeBack() throws Exception {
        var s = settings();
        s.mode = VioSettings.Mode.CAMERAS_AND_IMU;
        start(s, true);
        driveUntil("waiting", false, () -> vio.getStatus() == VioStatus.WAITING_FOR_IMU);
        vio.getAllUnreadEstimates();
        estimates.clear();
        driveUntil("estimates", true, () -> estimates.size() >= 30);
        assertEquals(VioStatus.RUNNING, vio.getStatus());
        checkTimes();
        for (var e : estimates) {
            assertEquals(0, e.estimatedPose().getTranslation().getNorm(), 0.05);
        }
        var diagnostics = table.getSubTable("diagnostics");
        waitFor("the IMU's rate", () -> diagnostics.getEntry("imuHz").getDouble(0) > 50);
        waitFor("the IMU's gaps", () -> diagnostics.getEntry("imuLongestGapMs").getDouble(0) > 0);
        waitFor("the clocks", () -> diagnostics.getEntry("clockSynchronized").getBoolean(false));
        waitFor(
                "the gyro's bias",
                () -> diagnostics.getEntry("gyroBias").getDoubleArray(new double[0]).length == 3);

        // Robot code stops sending: soon there are no poses, not wrong ones
        vio.setFieldPose(new Pose3d(3, 2, 0, new Rotation3d()), 0.05, 0.02);
        driveUntil("on the field", true, () -> table.getEntry("onField").getBoolean(false));
        driveUntil("no IMU", false, () -> vio.getStatus() == VioStatus.WAITING_FOR_IMU);
        waitFor("not on the field", () -> !table.getEntry("onField").getBoolean(true));
        waitFor("not applied", () -> !vio.isFieldPoseApplied());
        vio.getAllUnreadEstimates();
        estimates.clear();
        int[] pairs = {0};
        driveUntil("time without the IMU", false, () -> ++pairs[0] >= 20);
        assertEquals(List.of(), estimates);
        driveUntil("estimates again", true, () -> estimates.size() >= 10);
        assertEquals(VioStatus.RUNNING, vio.getStatus());
        assertTrue(estimates.stream().noneMatch(VioEstimate::onField));
    }

    @Test
    void diagnosticsSayWhatHappens() throws Exception {
        // Not calibrated
        start(settings(), false);
        driveUntil("the error", false, () -> vio.getStatus() == VioStatus.ERROR);
        var diagnostics = table.getSubTable("diagnostics");
        waitFor(
                "the reason",
                () ->
                        List.of(diagnostics.getEntry("warnings").getStringArray(new String[0])).stream()
                                .anyMatch(w -> w.contains("no stereo calibration")));

        PubSubOption[] all = {PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true)};
        try (var latency = diagnostics.getDoubleTopic("latencyMs").subscribe(0, all);
                var pose = table.getStructTopic("pose", Pose3d.struct).subscribe(new Pose3d(), all)) {
            waitFor("the topics", () -> latency.exists() && pose.exists());
            latency.readQueue();
            start(settings(), true);
            driveUntil("estimates", false, () -> estimates.size() >= 10);
            waitFor("rates", () -> diagnostics.getEntry("pairFps").getDouble(0) > 5);
            var status = manager.status();
            // An entry gets its first value a moment after it is first asked for
            waitFor(
                    "the activity", () -> diagnostics.getEntry("activity").getString("").equals("RUNNING"));
            waitFor(
                    "no more warnings",
                    () -> diagnostics.getEntry("warnings").getStringArray(new String[1]).length == 0);
            waitFor(
                    "the skew",
                    () -> Math.abs(diagnostics.getEntry("skewMs").getDouble(0) - SKEW_NANOS * 1e-6) < 0.01);

            // The page's numbers, once the last ones have arrived
            var frame = (Map<?, ?>) status.get("frame");
            for (var name : VioDiagnostics.FRAME_INTEGERS) {
                if (!frame.containsKey(name)) continue;
                long wanted = ((Number) frame.get(name)).longValue();
                waitFor(name, () -> diagnostics.getEntry(name).getInteger(-1) == wanted);
            }
            for (var name : VioDiagnostics.FRAME_DOUBLES) {
                if (!frame.containsKey(name)) continue;
                double wanted = ((Number) frame.get(name)).doubleValue();
                waitFor(name, () -> Math.abs(diagnostics.getEntry(name).getDouble(1e9) - wanted) < 1e-9);
            }
            assertTrue(((Number) frame.get("features")).intValue() > 0);

            // One for every pose, with its time
            var times = new TreeSet<Long>();
            for (var l : latency.readQueue()) times.add(l.timestamp);
            int poses = 0;
            for (var p : pose.readQueue()) {
                if (p.timestamp < times.first() - 1000) continue;
                poses++;
                assertFalse(times.subSet(p.timestamp - 1000, p.timestamp + 1000).isEmpty());
            }
            assertTrue(poses >= 10);
        }
    }

    private record Logged(String type, List<Long> times, List<byte[]> values) {}

    private static Map<String, Logged> read(Path file) throws Exception {
        var out = new HashMap<String, Logged>();
        var open = new HashMap<Integer, Logged>();
        var reader = new DataLogReader(file.toString());
        assertTrue(reader.isValid());
        for (var r : reader) {
            if (r.isStart()) {
                var d = r.getStartData();
                var entry =
                        out.computeIfAbsent(
                                d.name, n -> new Logged(d.type, new ArrayList<>(), new ArrayList<>()));
                open.put(d.entry, entry);
            } else if (!r.isControl()) {
                open.get(r.getEntry()).times.add(r.getTimestamp());
                open.get(r.getEntry()).values.add(r.getRaw());
            }
        }
        return out;
    }

    @Test
    void aNewHostnameGetsAFeedOfItsOwn() throws Exception {
        start(settings(), true);
        driveUntil("estimates", true, () -> estimates.size() >= 5);
        var network = ConfigManager.getInstance().getConfig().getNetworkConfig();
        boolean managed = network.shouldManage;
        var hostname = network.hostname;
        try (var renamed = new PhotonVio(robot, "rear")) {
            assertEquals(VioStatus.UNAVAILABLE, renamed.getStatus());
            network.shouldManage = true;
            network.hostname = "rear";
            var received = new ArrayList<VioEstimate>();
            driveUntil(
                    "estimates under the new name",
                    true,
                    () -> {
                        received.addAll(renamed.getAllUnreadEstimates());
                        return received.size() >= 5;
                    });
            assertEquals(VioStatus.RUNNING, renamed.getStatus());
            assertEquals(VioStatus.UNAVAILABLE, vio.getStatus());
        } finally {
            network.shouldManage = managed;
            network.hostname = hostname;
        }
    }

    @Test
    void theDeviceKeepsALog() throws Exception {
        int before = VioLog.files(logs).size();
        var s = settings();
        s.mode = VioSettings.Mode.CAMERAS_AND_IMU;
        start(s, true);
        driveUntil("estimates", true, () -> estimates.size() >= 20);
        waitFor("rates", () -> table.getEntry("diagnostics/imuHz").getDouble(0) > 50);
        manager.updateSettings(new VioSettings()); // Ends it

        var files = VioLog.files(logs);
        assertEquals(before + 1, files.size());
        var log = read(files.get(files.size() - 1));
        var pose = log.get("NT:" + table.getPath() + "/pose");
        assertEquals("struct:Pose3d", pose.type);
        assertTrue(pose.times.size() >= 20);
        assertTrue(log.containsKey("NT:/.schema/struct:Pose3d"), "nothing could read the poses");
        assertTrue(log.containsKey("NTConnection"));
        for (var name :
                List.of("features", "computeMs", "latencyMs", "gyroBias", "warnings", "imuHz")) {
            var d = log.get("NT:" + table.getPath() + "/diagnostics/" + name);
            assertTrue(d != null && !d.times.isEmpty(), name);
        }
        // The IMU as the estimator got it, on the images' clock
        var accel = log.get("vio/imu/accel");
        assertEquals("double[]", accel.type);
        assertEquals(24, accel.values.get(0).length);
        assertTrue(accel.times.size() >= 60);
        long middle = pose.times.get(pose.times.size() / 2);
        assertTrue(accel.times.stream().anyMatch(t -> Math.abs(t - middle) < 20_000));
        assertFalse(log.containsKey("NT:/photonvision/vio/imu"));
        var config = new String(log.get("vio/config").values.get(0));
        assertEquals("vio", VioConfigJson.read(config).get("mode").asText());
    }

    // Reading a log keeps its file mapped, and Windows does not delete it then
    @Test
    void oldLogsMakeRoom(@TempDir(cleanup = CleanupMode.NEVER) Path root) throws Exception {
        var nt = NetworkTableInstance.create();
        try (var log = new VioLog(root, nt.getTable("/photonvision/vio"), 20_000, 60_000)) {
            Files.writeString(root.resolve("notes.txt"), "mine");
            log.config("{}");
            for (int i = 0; i < 4_000; i++) {
                log.imu(new long[] {i * 5_000_000L}, new double[] {1, 2, 3, 4, 5, 6});
                if (i % 500 == 0) {
                    Thread.sleep(300); // Until it is written
                    log.rotate();
                }
            }
        } finally {
            nt.close();
        }
        var files = VioLog.files(root);
        long total = 0;
        for (var f : files) total += Files.size(f);
        assertTrue(files.size() >= 1 && files.size() <= 3, files.toString());
        assertTrue(total < 200_000, "" + total);
        assertFalse(files.get(0).getFileName().toString().startsWith("vio_000001_"));
        assertTrue(Files.exists(root.resolve("notes.txt")));
        // Each can be read by itself
        for (var f : files) {
            assertArrayEquals("{}".getBytes(), read(f).get("vio/config").values.get(0));
        }
    }
}
