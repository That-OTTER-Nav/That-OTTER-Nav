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

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.NetworkTable;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Pattern;
import org.opencv.core.Size;
import org.photonvision.common.configuration.CameraConfiguration;
import org.photonvision.common.configuration.ConfigManager;
import org.photonvision.common.dataflow.networktables.NetworkTablesManager;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;
import org.photonvision.common.util.TimedTaskManager;
import org.photonvision.common.util.math.MathUtils;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.calibration.CameraLensModel;
import org.photonvision.vision.calibration.JsonMatOfDouble;
import org.photonvision.vision.camera.PVCameraInfo;
import org.photonvision.vision.stereo.EurocStereoReplay;
import org.photonvision.vision.stereo.TimestampedFrame;
import org.photonvision.vision.stereo.TimingPerturbation;

/**
 * A recording in the EuRoC layout played as two live cameras and an IMU, to try the VIO page
 * without hardware: {@code --test-mode --vio-dataset DIR}. All streams share one clock and start
 * over together at the end.
 */
public final class EurocPlayback {
    private static final Logger logger = new Logger(EurocPlayback.class, LogGroup.VisionModule);
    private static final Map<Path, EurocPlayback> open = new HashMap<>();

    /** A break between laps, so that the jump back does not look like motion. */
    private static final long PAUSE_NANOS = 2_000_000_000L;

    /** Under the photonvision/vio table: see {@link #timeline}. */
    static final String TIMELINE_TOPIC = "playbackTimeline";

    private final Path root;
    private final EurocStereoReplay replay;
    private final long first, length;
    private final long start;

    private EurocPlayback(Path root) throws IOException {
        this.root = root;
        replay = EurocStereoReplay.load(root, TimingPerturbation.NONE);
        if (replay.left().isEmpty()) throw new IOException("no images in " + root);
        first = replay.left().get(0).captureNanos();
        length = replay.left().get(replay.left().size() - 1).captureNanos() - first;
        start = MathUtils.wpiNanoTime() + 1_000_000_000L;
    }

    /** The recording holding cam0 and cam1; the same one for every caller. */
    public static synchronized EurocPlayback of(Path root) throws IOException {
        root = root.toAbsolutePath().normalize();
        if (!Files.isDirectory(root.resolve("cam0"))) root = root.resolve("mav0");
        var p = open.get(root);
        if (p == null) open.put(root, p = new EurocPlayback(root));
        return p;
    }

    public List<TimestampedFrame<Path>> images(String camera) {
        return camera.equals("cam1") ? replay.right() : replay.left();
    }

    /** When something recorded at a time happens, on our clock, the given time round. */
    public long toLocal(long recordedNanos, long lap) {
        return start + (recordedNanos - first) + lap * (length + PAUSE_NANOS);
    }

    /** The two cameras, with the recording's calibration. */
    public List<CameraConfiguration> cameras() throws IOException {
        var out = new ArrayList<CameraConfiguration>();
        for (String cam : new String[] {"cam0", "cam1"}) {
            var yaml = Files.readString(root.resolve(cam).resolve("sensor.yaml"));
            double[] k = numbers(yaml, "intrinsics");
            double[] size = numbers(yaml, "resolution");
            var config =
                    new CameraConfiguration(
                            PVCameraInfo.fromFileInfo(
                                    root.resolve(cam).toString(),
                                    cam.equals("cam0") ? "Recording left" : "Recording right"));
            config.FOV = 90;
            config.streamIndex = cam.equals("cam0") ? 0 : 1;
            config.calibrations.add(
                    new CameraCalibrationCoefficients(
                            new Size(size[0], size[1]),
                            new JsonMatOfDouble(3, 3, new double[] {k[0], 0, k[2], 0, k[1], k[3], 0, 0, 1}),
                            distortion(yaml),
                            new double[0],
                            List.of(),
                            new Size(),
                            1,
                            CameraLensModel.LENSMODEL_OPENCV));
            out.add(config);
        }
        return out;
    }

    private static JsonMatOfDouble distortion(String yaml) {
        // PhotonVision's calibrations have at least five numbers
        double[] d = numbers(yaml, "distortion_coefficients");
        d = Arrays.copyOf(d, Math.max(5, d.length));
        // FORMAT.md's extra terms, which our own recordings have
        var k3 = Pattern.compile("(?m)^distortion_k3:\\s*(\\S+)").matcher(yaml);
        if (k3.find()) d[4] = Double.parseDouble(k3.group(1));
        if (yaml.contains("distortion_rational:")) {
            d = Arrays.copyOf(d, 8);
            System.arraycopy(numbers(yaml, "distortion_rational"), 0, d, 5, 3);
        }
        return new JsonMatOfDouble(1, d.length, d);
    }

    /** Sets up the VIO page for the recording, unless it has been set up for these cameras. */
    public void configure(CameraConfiguration left, CameraConfiguration right) throws IOException {
        var config = ConfigManager.getInstance().getConfig();
        var s = config.getVioSettings();
        if (s.leftCamera.equals(left.uniqueName) && s.rightCamera.equals(right.uniqueName)) return;
        s = new VioSettings();
        s.leftCamera = left.uniqueName;
        s.rightCamera = right.uniqueName;
        s.imuPreset = imuModel();
        s.useTags = false;
        var stereo = new VioSettings.StereoCalibration();
        stereo.leftCamera = left.uniqueName;
        stereo.rightCamera = right.uniqueName;
        var cl = left.calibrations.get(0);
        var cr = right.calibrations.get(0);
        stereo.width = (int) cl.unrotatedImageSize.width;
        stereo.height = (int) cl.unrotatedImageSize.height;
        stereo.leftIntrinsics = StereoCalibrator.Lens.of(cl).intrinsics();
        stereo.rightIntrinsics = StereoCalibrator.Lens.of(cr).intrinsics();
        double[] a = pose("cam0"), b = pose("cam1");
        // inverse(a) * b
        var m = new double[16];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 4; j++) {
                for (int n = 0; n < 3; n++)
                    m[4 * i + j] += a[4 * n + i] * (b[4 * n + j] - (j == 3 ? a[4 * n + 3] : 0));
            }
        }
        m[15] = 1;
        stereo.leftFromRight = m;
        stereo.baselineMeters = Math.hypot(Math.hypot(m[3], m[7]), m[11]);
        s.stereo = stereo;
        s.imuToCamera = mount(a);
        config.setVioSettings(s);
    }

    /** The recording's IMU if it names one we know, otherwise EuRoC's. */
    private String imuModel() throws IOException {
        var meta = root.resolveSibling("photonvision.json");
        if (Files.exists(meta)) {
            var name = VioConfigJson.read(Files.readString(meta)).path("imu_model").asText();
            if (VioConfigJson.imuPresets().stream().anyMatch(p -> p.name().equals(name))) return name;
        }
        return "adis16448";
    }

    private double[] pose(String cam) throws IOException {
        return numbers(Files.readString(root.resolve(cam).resolve("sensor.yaml")), "data");
    }

    /** A pose of the optical frame (4x4) as a mount of the camera in WPILib axes. */
    private static VioSettings.Mount mount(double[] t) {
        // Forward is the optical z, left its -x, up its -y
        var r = new Matrix<>(Nat.N3(), Nat.N3());
        for (int i = 0; i < 3; i++) {
            r.set(i, 0, t[4 * i + 2]);
            r.set(i, 1, -t[4 * i]);
            r.set(i, 2, -t[4 * i + 1]);
        }
        var out = new VioSettings.Mount();
        out.x = t[3];
        out.y = t[7];
        out.z = t[11];
        out.setRotation(new Rotation3d(r));
        return out;
    }

    private static double[] numbers(String yaml, String key) {
        var m = Pattern.compile("(?m)^\\s*" + key + ":\\s*\\[([^\\]]*)\\]").matcher(yaml);
        if (!m.find()) throw new IllegalArgumentException("sensor.yaml has no " + key);
        return Arrays.stream(m.group(1).split(","))
                .map(String::strip)
                .filter(s -> !s.isEmpty())
                .mapToDouble(Double::parseDouble)
                .toArray();
    }

    /**
     * What another computer needs to send the recorded IMU readings when they are due: the recorded
     * time of the first image (ns), when that image is played first on the robot's clock (us), and
     * how long a lap takes (us).
     *
     * @param offsetMicros the robot's clock less ours
     */
    long[] timeline(long offsetMicros) {
        return new long[] {first, start / 1000 + offsetMicros, (length + PAUSE_NANOS) / 1000};
    }

    /**
     * Leaves the IMU to another computer, which sends its readings over NetworkTables as robot code
     * does (devTools/benchimu). Tells it the timeline.
     */
    public void expectImuFromNetwork() {
        NetworkTable vio = NetworkTablesManager.getInstance().kRootTable.getSubTable("vio");
        var publisher = vio.getIntegerArrayTopic(TIMELINE_TOPIC).publish();
        TimedTaskManager.getInstance()
                .addTask(
                        "VioPlaybackTimeline",
                        () -> {
                            long offset = VioManager.timeSyncOffset();
                            if (offset != Long.MIN_VALUE) publisher.set(timeline(offset));
                        },
                        500);
    }

    /** Hands the recorded IMU readings to the VIO manager when they are due. */
    public void playImu() throws IOException {
        var csv = root.resolve("imu0").resolve("data.csv");
        if (!Files.exists(csv)) return;
        var times = new ArrayList<Long>();
        var values = new ArrayList<double[]>();
        for (String line : Files.readAllLines(csv)) {
            if (line.isBlank() || line.startsWith("#")) continue;
            var parts = line.split(",");
            times.add(Long.parseLong(parts[0].strip()));
            var v = new double[6];
            for (int i = 0; i < 6; i++) v[i] = Double.parseDouble(parts[i + 1]);
            values.add(v);
        }
        var thread =
                new Thread(
                        () -> {
                            try {
                                for (long lap = 0; ; lap++) {
                                    for (int i = 0; i < times.size(); ) {
                                        // What came in over the last 5 ms, as over a network
                                        long now = MathUtils.wpiNanoTime();
                                        int n = i;
                                        while (n < times.size() && toLocal(times.get(n), lap) <= now) n++;
                                        var t = new long[n - i];
                                        var v = new double[6 * (n - i)];
                                        for (int k = 0; k < t.length; k++) {
                                            t[k] = toLocal(times.get(i + k), lap);
                                            System.arraycopy(values.get(i + k), 0, v, 6 * k, 6);
                                        }
                                        VioManager.getInstance().onImu(t, v);
                                        i = n;
                                        Thread.sleep(5);
                                    }
                                }
                            } catch (InterruptedException e) {
                                logger.debug("IMU playback stopped");
                            }
                        },
                        "EuRoC IMU playback");
        thread.setDaemon(true);
        thread.start();
    }
}
