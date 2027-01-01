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
import com.fasterxml.jackson.databind.node.ObjectNode;
import edu.wpi.first.apriltag.AprilTagDetection;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.NetworkTable;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.LoadJNI.JNITypes;
import org.photonvision.common.configuration.ConfigManager;
import org.photonvision.common.configuration.NetworkConfig;
import org.photonvision.common.dataflow.DataChangeService;
import org.photonvision.common.dataflow.events.OutgoingUIEvent;
import org.photonvision.common.dataflow.networktables.NetworkTablesManager;
import org.photonvision.common.hardware.compute.ComputeManager;
import org.photonvision.common.hardware.compute.ThreadRole;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;
import org.photonvision.common.util.TimedTaskManager;
import org.photonvision.common.util.math.MathUtils;
import org.photonvision.vio.LiveImuCalibration;
import org.photonvision.vio.LiveVio;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.calibration.CameraLensModel;
import org.photonvision.vision.frame.Frame;
import org.photonvision.vision.frame.FrameThresholdType;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe.FindCornersPipeParams;
import org.photonvision.vision.pipeline.UICalibrationData;
import org.photonvision.vision.stereo.StereoPair;
import org.photonvision.vision.stereo.StereoSide;
import org.photonvision.vision.stereo.StereoSyncConfig;
import org.photonvision.vision.stereo.StereoSynchronizer;
import org.photonvision.vision.stereo.TimestampedFrame;

/**
 * Stereo VIO on two of the server's cameras.
 *
 * <p>The cameras keep running their own pipelines. Each one's vision thread hands a grayscale copy
 * of every frame to {@link #onFrame}; frames taken at the same time are paired, and one thread of
 * our own runs the estimator, or one of the calibrations, on the pairs. If it falls behind, pairs
 * are dropped, oldest first. Results go to NetworkTables ({@link VioPublisher}, {@link
 * VioDiagnostics}), a log on this device ({@link VioLog}) and the web UI.
 */
public class VioManager {
    private static final Logger logger = new Logger(VioManager.class, LogGroup.VisionModule);

    /** How long to hold a pair for IMU readings still on their way. */
    private static final long IMU_WAIT_NANOS = 60_000_000;

    /** From this share of missing IMU readings on, the page warns. */
    private static final double MANY_MISSING = 0.2;

    private static final long STATUS_PERIOD_MILLIS = 200;
    private static final long SOLVE_PERIOD_NANOS = 1_500_000_000L;
    private static final long RETRY_NANOS = 2_000_000_000L;

    /** Robots are switched off without warning, so what is learned is saved while driving. */
    private static final long KEEP_LEARNED_NANOS = 10_000_000_000L;

    /** px of the camera's own size. A careful calibration is not this far off: something moved. */
    private static final double MOVED_CAMERAS = 2.0;

    public enum Activity {
        OFF,
        RUNNING,
        STEREO_CALIBRATION,
        IMU_CALIBRATION,
        /** Which way is up on the robot: {@link VioSettings.LevelCalibration}. */
        LEVEL_CALIBRATION,
        /** Both at once, and the IMU's distance from the camera: {@link RigCalibration}. */
        RIG_CALIBRATION;

        boolean calibrates() {
            return this != OFF && this != RUNNING;
        }
    }

    /** Readings from before a recording that go into it: the estimator levels itself on 0.2 s. */
    private static final long RECENT_IMU_NANOS = 1_000_000_000L;

    private record ImuReadings(long[] timesNanos, double[] values) {
        long last() {
            return timesNanos[timesNanos.length - 1];
        }
    }

    private record Image(Mat gray, CameraCalibrationCoefficients calibration) {}

    private static class Singleton {
        static final VioManager INSTANCE = new VioManager();
    }

    public static VioManager getInstance() {
        return Singleton.INSTANCE;
    }

    // Read by the cameras' threads for every frame
    private volatile Activity activity = Activity.OFF;
    private volatile String leftCamera = "", rightCamera = "";
    private volatile StereoSynchronizer<Image> sync;
    private volatile LiveVio vio;
    private volatile LiveImuCalibration imuCalibration;
    private volatile RigCalibration rigCalibration;
    // The latest recording; it stays here after it has ended
    private volatile VioRecorder recorder;

    /** What the left camera's own pipeline found in the image taken then. */
    private record FoundTags(long leftNanos, List<AprilTagDetection> tags) {}

    private final ArrayBlockingQueue<FoundTags> foundTags = new ArrayBlockingQueue<>(16);
    // Used by the VIO thread: the last pairs' times, by their left image's
    private final TreeMap<Long, Long> pairTimes = new TreeMap<>();
    private final ArrayDeque<ImuReadings> recentImu = new ArrayDeque<>();
    private final ArrayBlockingQueue<StereoPair<Image>> pairs = new ArrayBlockingQueue<>(2);

    // Held while a pair is processed and while anything below changes
    private final Object lock = new Object();
    private Thread worker;
    private String unavailable = null;
    private boolean loaded = false;
    private int settingsRevision = 0;
    private ImuInput imuInput;
    private FieldPoseTopic fieldPoses;
    private FieldPose fieldPose; // for the next pair
    private NetworkTable feed; // where the next three publish to, and fieldPoses listens
    private VioPublisher publisher;
    private VioDiagnostics diagnostics; // since there is a publisher
    private volatile VioLog log; // while running or calibrating
    private Path logFolder = VioLog.root();
    private FindCornersPipeParams board;
    private StereoCalibrator stereoCalibrator;
    private StereoCalibrator.View boardView;
    private StereoCalibrator.Lens leftLens, rightLens;
    private Size imageSize;
    private boolean snapshotWanted = false;
    private JsonNode imuResult;
    private JsonNode levelResult;
    private long lastSolve = 0;
    // The calibration the estimator runs on, which what it learns belongs to
    private VioSettings.StereoCalibration stereoInUse;
    private long lastKept = 0;
    private String error = null;
    private long failedAt = 0;
    private JsonNode lastFrame;
    private long lastPairNanos = 0;
    private double latencyMs = 0;

    // Rates for the web UI, over the last second or so
    private final Rate leftRate = new Rate(), rightRate = new Rate();
    private final Rate pairRate = new Rate(), imuRate = new Rate();
    private final ImuGaps imuGaps = new ImuGaps();
    private volatile long lastImuNanos = 0;
    private int unusableImu = 0;
    private volatile long droppedPairs = 0; // changed with pairs held

    private VioManager() {}

    /** Loads the native library and starts with the saved settings. Call once, at start-up. */
    public void start() {
        synchronized (lock) {
            if (worker != null) return;
            try {
                LoadJNI.forceLoad(JNITypes.VIO);
                loaded = true;
            } catch (IOException | UnsatisfiedLinkError e) {
                logger.error("VIO is not available: its native library did not load", e);
                unavailable = "The VIO library did not load on this device.";
            }
            worker = new Thread(this::run, "VIO");
            worker.setDaemon(true);
            worker.start();
            if (settings().enabled) setActivity(Activity.RUNNING);
        }
        TimedTaskManager.getInstance()
                .addTask("VioStatus", this::publishStatusIfActive, STATUS_PERIOD_MILLIS);
    }

    private static VioSettings settings() {
        return ConfigManager.getInstance().getConfig().getVioSettings();
    }

    // ---- What the web UI asks for --------------------------------------------------------------

    /** Everything the page needs that is not in the live status. */
    public Map<String, Object> describe() throws IOException {
        synchronized (lock) {
            var out = new HashMap<String, Object>();
            out.put("settings", settings());
            out.put("imuPresets", VioConfigJson.imuPresets());
            out.put("unavailable", unavailable);
            return out;
        }
    }

    /**
     * Saves new settings and restarts the estimator with them. The calibrations in them are ignored:
     * those only change by calibrating.
     *
     * @throws IllegalArgumentException with a message for the user
     */
    public void updateSettings(VioSettings s) {
        if (s.robotToCamera == null || s.imuToCamera == null || s.mode == null || s.imuSource == null) {
            throw new IllegalArgumentException("The settings are incomplete.");
        }
        if (!s.leftCamera.isEmpty() && s.leftCamera.equals(s.rightCamera)) {
            throw new IllegalArgumentException("Choose two different cameras.");
        }
        if (!(s.maxSkewMs > 0 && s.maxSkewMs <= 100)) {
            throw new IllegalArgumentException("The time between the images has to be 0 to 100 ms.");
        }
        if (!(s.tagSizeMeters > 0)) {
            throw new IllegalArgumentException("The AprilTags need a size.");
        }
        if (!(s.imuNoiseScale > 0)) {
            throw new IllegalArgumentException("The IMU noise scale has to be above zero.");
        }
        if (!(s.accelNoiseScale > 0)) {
            throw new IllegalArgumentException("The accelerometer noise scale has to be above zero.");
        }
        synchronized (lock) {
            var old = settings();
            s.stereo = old.stereo;
            if (!s.learnStereoError && s.stereo != null) s.stereo.learned = null;
            s.imuCalibration = old.imuCalibration;
            s.level = old.level;
            s.dropStaleLevel(old);
            boolean camerasChanged =
                    !s.leftCamera.equals(old.leftCamera) || !s.rightCamera.equals(old.rightCamera);
            save(s);
            if (activity.calibrates() && !camerasChanged) return;
            setActivity(s.enabled ? Activity.RUNNING : Activity.OFF);
        }
    }

    private void save(VioSettings s) {
        ConfigManager.getInstance().getConfig().setVioSettings(s);
        ConfigManager.getInstance().requestSave();
        settingsRevision++;
    }

    /** Starts over: a new pose, new IMU biases, an empty map. */
    public void reset() {
        synchronized (lock) {
            if (activity == Activity.RUNNING) setActivity(Activity.RUNNING);
        }
    }

    public void startStereoCalibration(UICalibrationData board) {
        var params = StereoCalibrator.boardFrom(board);
        synchronized (lock) {
            requireCameras();
            setActivity(Activity.STEREO_CALIBRATION, params);
        }
    }

    /** Keeps the next pair in which both cameras see the board held still. */
    public void takeStereoSnapshot() {
        synchronized (lock) {
            require(Activity.STEREO_CALIBRATION);
            snapshotWanted = true;
        }
    }

    public void removeStereoSnapshot() {
        synchronized (lock) {
            require(Activity.STEREO_CALIBRATION);
            stereoCalibrator.removeLast();
        }
    }

    public VioSettings.StereoCalibration finishStereoCalibration() {
        synchronized (lock) {
            require(Activity.STEREO_CALIBRATION);
            if (leftLens == null || imageSize == null) {
                throw new IllegalStateException(error != null ? error : "No images have arrived yet.");
            }
            var result = stereoCalibrator.solve(leftLens, rightLens, imageSize);
            var s = settings();
            result.leftCamera = s.leftCamera;
            result.rightCamera = s.rightCamera;
            s.stereo = result;
            save(s);
            setActivity(s.enabled ? Activity.RUNNING : Activity.OFF);
            return result;
        }
    }

    public void startImuCalibration() {
        synchronized (lock) {
            requireCameras();
            var problem = stereoProblem(settings());
            if (problem != null) throw new IllegalStateException(problem);
            setActivity(Activity.IMU_CALIBRATION);
        }
    }

    public VioSettings.ImuCalibration finishImuCalibration() {
        synchronized (lock) {
            require(Activity.IMU_CALIBRATION);
            if (imuCalibration != null) solveImu();
            if (imuResult == null || !imuResult.get("ok").asBoolean()) {
                throw new IllegalStateException(
                        imuResult == null ? "There is no result yet." : imuResult.get("problem").asText());
            }
            var result = new VioSettings.ImuCalibration();
            result.timeOffsetMs = imuResult.get("timeOffsetMs").asDouble();
            result.timeOffsetSigmaMs = imuResult.get("timeOffsetSigmaMs").asDouble();
            result.rotationSigmaDeg = imuResult.get("rotationSigmaDeg").asDouble();
            result.residualDegPerSec = imuResult.get("residualDegPerSec").asDouble();
            var s = settings();
            var before = VioSettings.imuOf(s);
            s.imuCalibration = result;
            s.imuToCamera.setRotation(rotation(imuResult.get("rotation")));
            s.dropStaleLevel(before);
            save(s);
            setActivity(s.enabled ? Activity.RUNNING : Activity.OFF);
            return result;
        }
    }

    /** Finds which way is up, while the robot stands on a level floor or drives on it. */
    public void startLevelCalibration() {
        synchronized (lock) {
            requireCameras();
            var s = settings();
            if (s.mode != VioSettings.Mode.CAMERAS_AND_IMU) {
                throw new IllegalStateException("The level calibration needs an IMU.");
            }
            var problem = stereoProblem(s);
            if (problem != null) throw new IllegalStateException(problem);
            setActivity(Activity.LEVEL_CALIBRATION);
        }
    }

    public VioSettings.LevelCalibration finishLevelCalibration() {
        synchronized (lock) {
            require(Activity.LEVEL_CALIBRATION);
            if (levelResult == null || !levelResult.get("ok").asBoolean()) {
                throw new IllegalStateException(
                        levelResult == null ? "There is no result yet." : levelResult.get("problem").asText());
            }
            var result = new VioSettings.LevelCalibration();
            for (int i = 0; i < 3; i++) result.up[i] = levelResult.get("up").get(i).asDouble();
            result.atRest = levelResult.get("atRest").asBoolean();
            result.seconds = levelResult.get("seconds").asDouble();
            result.spreadDeg = levelResult.get("spreadDeg").asDouble();
            var mounting = levelResult.get("mountingDeg");
            result.mountingDeg = mounting.isNull() ? null : mounting.asDouble();
            var s = settings();
            s.level = result;
            save(s);
            setActivity(s.enabled ? Activity.RUNNING : Activity.OFF);
            return result;
        }
    }

    /** With the IMU too, if the settings use one. */
    public void startRigCalibration(UICalibrationData data) {
        var params = StereoCalibrator.boardFrom(data);
        if (data.boardType != UICalibrationData.BoardType.CHARUCOBOARD) {
            throw new IllegalArgumentException("The rig calibration needs a ChArUco board.");
        }
        synchronized (lock) {
            requireCameras();
            setActivity(Activity.RIG_CALIBRATION, params);
        }
    }

    /** Ends the recording. The result comes some seconds later, in the status. */
    public void finishRigCalibration() {
        synchronized (lock) {
            require(Activity.RIG_CALIBRATION);
            if (rigCalibration == null) {
                throw new IllegalStateException(error != null ? error : "No images have arrived yet.");
            }
            rigCalibration.finish();
            publishStatus();
        }
    }

    /** Saves the result. */
    public void applyRigCalibration() {
        synchronized (lock) {
            require(Activity.RIG_CALIBRATION);
            if (rigCalibration == null) throw new IllegalStateException("There is no result yet.");
            var s = settings();
            var before = VioSettings.imuOf(s);
            rigCalibration.apply(s);
            s.dropStaleLevel(before);
            save(s);
            setActivity(s.enabled ? Activity.RUNNING : Activity.OFF);
        }
    }

    public void cancelCalibration() {
        synchronized (lock) {
            if (activity.calibrates()) {
                setActivity(settings().enabled ? Activity.RUNNING : Activity.OFF);
            }
        }
    }

    /**
     * Starts saving images, IMU readings and results ({@link VioRecorder}). It ends with {@link
     * #stopRecording}, or when the settings change or VIO starts over.
     *
     * @throws IllegalStateException with a message for the user
     */
    public void startRecording() throws IOException {
        synchronized (lock) {
            if (activity != Activity.RUNNING && activity != Activity.IMU_CALIBRATION) {
                throw new IllegalStateException("Turn VIO on first.");
            }
            if (recorder != null && recorder.writing()) {
                throw new IllegalStateException(
                        recorder.stopped()
                                ? "The last recording is still being written. Try again in a moment."
                                : "A recording is running already.");
            }
            if (leftLens == null) {
                throw new IllegalStateException(error != null ? error : "No images have arrived yet.");
            }
            var s = settings();
            checkStereo(s);
            var next =
                    new VioRecorder(
                            VioRecordings.root(),
                            new VioRecorder.Setup(
                                    s,
                                    leftLens,
                                    rightLens,
                                    estimatorConfig(s),
                                    imuInput != null,
                                    pairRate.perSecond(),
                                    imuRate.perSecond()));
            synchronized (recentImu) {
                for (var x : recentImu) next.imu(x.timesNanos, x.values);
                recorder = next;
            }
            publishStatus();
        }
    }

    public void stopRecording() {
        synchronized (lock) {
            if (recorder != null) recorder.stop();
            publishStatus();
        }
    }

    /** Without the one that is being written. */
    public List<VioRecordings.Recording> recordings() throws IOException {
        var r = recorder;
        String busy = r != null && r.writing() ? r.name() : "";
        var out = new ArrayList<>(VioRecordings.list(VioRecordings.root()));
        out.removeIf(x -> x.name().equals(busy));
        return out;
    }

    /** Where a finished recording is, for reading or deleting it. */
    private Path finished(String name) {
        var r = recorder;
        if (r != null && r.writing() && r.name().equals(name)) {
            throw new IllegalStateException("That recording is still being written.");
        }
        return VioRecordings.find(VioRecordings.root(), name);
    }

    public void deleteRecording(String name) throws IOException {
        VioRecordings.delete(finished(name));
    }

    /**
     * Something that writes the recording as a zip file.
     *
     * @throws IllegalArgumentException if there is none of that name, before anything is written
     */
    public RecordingZip zipRecording(String name) {
        var dir = finished(name);
        return to -> VioRecordings.zip(dir, to);
    }

    /**
     * Something that writes the logs ({@link VioLog}) as a zip file.
     *
     * @throws IllegalStateException if there is none, before anything is written
     */
    public RecordingZip zipLogs() throws IOException {
        var files = VioLog.files(logFolder);
        if (files.isEmpty()) {
            throw new IllegalStateException("There are no logs yet. VIO writes them while it is on.");
        }
        return to -> VioLog.zip(files, to);
    }

    /** For tests. From the next time VIO is switched on. */
    void setLogFolder(Path folder) {
        synchronized (lock) {
            logFolder = folder;
        }
    }

    public interface RecordingZip {
        void write(OutputStream to) throws IOException;
    }

    private static Rotation3d rotation(JsonNode q) {
        return new Rotation3d(
                new Quaternion(
                        q.get(0).asDouble(), q.get(1).asDouble(), q.get(2).asDouble(), q.get(3).asDouble()));
    }

    private void require(Activity a) {
        if (activity != a) throw new IllegalStateException("That calibration is not running.");
    }

    private void requireCameras() {
        if (unavailable != null) throw new IllegalStateException(unavailable);
        var s = settings();
        if (s.leftCamera.isEmpty() || s.rightCamera.isEmpty()) {
            throw new IllegalStateException("Choose the left and right camera first.");
        }
    }

    // ---- Frames and readings coming in ----------------------------------------------------------

    /** Whether {@link #onFrame} has a use for this camera's color image. */
    public boolean wantsFrames(String cameraUniqueName) {
        return activity != Activity.OFF
                && (cameraUniqueName.equals(leftCamera) || cameraUniqueName.equals(rightCamera));
    }

    /** From the camera's vision thread, before its pipeline. Copies what it needs. */
    public void onFrame(String cameraUniqueName, Frame frame) {
        if (!wantsFrames(cameraUniqueName)) return;
        var color = frame.colorImage.getMat();
        var s = sync;
        if (color.empty() || s == null) return;
        var side = cameraUniqueName.equals(leftCamera) ? StereoSide.LEFT : StereoSide.RIGHT;
        (side == StereoSide.LEFT ? leftRate : rightRate).add(1);
        var gray = new Mat();
        var processed = frame.processedImage.getMat();
        if (frame.type == FrameThresholdType.GREYSCALE && processed.type() == CvType.CV_8UC1) {
            processed.copyTo(gray); // The pipeline's, so that it is not made twice
        } else if (color.channels() == 1) color.copyTo(gray);
        else Imgproc.cvtColor(color, gray, Imgproc.COLOR_BGR2GRAY);
        var image =
                new Image(
                        gray,
                        frame.frameStaticProperties == null
                                ? null
                                : frame.frameStaticProperties.cameraCalibration);
        for (var pair :
                s.offer(side, new TimestampedFrame<>(image, frame.timestampNanos, frame.sequenceID))) {
            synchronized (pairs) {
                if (sync != s) {
                    // The settings changed meanwhile: these may be other cameras' images
                    release(pair);
                    continue;
                }
                // Every pair, also those the estimator is too busy for
                var rec = recorder;
                if (rec != null) record(rec, pair);
                while (!pairs.offer(pair)) {
                    var oldest = pairs.poll();
                    if (oldest != null) {
                        release(oldest);
                        droppedPairs++;
                    }
                }
            }
        }
    }

    /**
     * What the camera's own AprilTag pipeline found in a frame that {@link #onFrame} had, so that the
     * estimator need not look for tags again.
     */
    public void onTags(String cameraUniqueName, long leftNanos, List<AprilTagDetection> tags) {
        if (activity != Activity.RUNNING || !cameraUniqueName.equals(leftCamera)) return;
        var found = new FoundTags(leftNanos, tags);
        while (!foundTags.offer(found)) foundTags.poll();
    }

    /** Gives the estimator the tags of this pair and of those before it. */
    private void giveTags(StereoPair<Image> pair) {
        pairTimes.put(pair.left().captureNanos(), pair.captureNanos());
        if (pairTimes.size() > 256) pairTimes.pollFirstEntry();
        for (int n = foundTags.size(); n > 0; n--) {
            var found = foundTags.poll();
            if (found == null) return;
            var time = pairTimes.get(found.leftNanos);
            if (time == null) {
                // Its pair is still to come, or was dropped
                if (found.leftNanos > pairTimes.lastKey()) foundTags.offer(found);
                continue;
            }
            int count = found.tags.size();
            var ids = new int[count];
            var corners = new double[8 * count];
            var margins = new double[count];
            for (int i = 0; i < count; i++) {
                var tag = found.tags.get(i);
                ids[i] = tag.getId();
                System.arraycopy(tag.getCorners(), 0, corners, 8 * i, 8);
                margins[i] = tag.getDecisionMargin();
            }
            vio.addTags(time, ids, corners, margins);
        }
    }

    private static void record(VioRecorder to, StereoPair<Image> p) {
        var l = p.left();
        var r = p.right();
        to.pair(
                p.captureNanos(),
                l.payload().gray,
                l.captureNanos(),
                l.sequence(),
                r.payload().gray,
                r.captureNanos(),
                r.sequence());
    }

    private static void release(StereoPair<Image> p) {
        p.left().payload().gray.release();
        p.right().payload().gray.release();
    }

    /**
     * IMU readings on our clock, in time order. Called with what robot code sends; a recording played
     * back calls it directly.
     */
    public void onImu(long[] timesNanos, double[] values) {
        if (timesNanos.length == 0) return;
        imuRate.add(timesNanos.length);
        imuGaps.add(timesNanos);
        lastImuNanos = MathUtils.wpiNanoTime();
        var v = vio;
        if (v != null) v.addImu(timesNanos, values);
        var c = imuCalibration;
        if (c != null) c.addImu(timesNanos, values);
        var g = rigCalibration;
        if (g != null) g.addImu(timesNanos, values);
        var l = log;
        if (l != null) l.imu(timesNanos, values);
        synchronized (recentImu) {
            recentImu.add(new ImuReadings(timesNanos, values));
            long old = timesNanos[timesNanos.length - 1] - RECENT_IMU_NANOS;
            while (recentImu.peek().last() < old) recentImu.poll();
            var r = recorder;
            if (r != null) r.imu(timesNanos, values);
        }
    }

    private void pollImu() {
        ImuInput.Batch batch;
        synchronized (lock) {
            if (imuInput == null) return;
            batch = imuInput.poll();
            unusableImu += batch.unusable();
        }
        onImu(batch.timesNanos(), batch.values());
    }

    /** Where robot code says the robot is. */
    void onFieldPose(FieldPose pose) {
        synchronized (lock) {
            if (activity == Activity.RUNNING) fieldPose = pose;
        }
    }

    /** Robot clock less ours (us), once the time synchronization has heard from the robot. */
    static long timeSyncOffset() {
        var nt = NetworkTablesManager.getInstance();
        long sincePong = nt.getTimeSinceLastPong();
        return sincePong >= 0 && sincePong < 10_000_000 ? nt.getOffset() : Long.MIN_VALUE;
    }

    // ---- Our thread ----------------------------------------------------------------------------

    /** Puts everything in its starting state for the activity. Call with the lock held. */
    private void setActivity(Activity next) {
        setActivity(next, null);
    }

    /**
     * @param board the calibration board, for the calibrations that use one
     */
    private void setActivity(Activity next, FindCornersPipeParams board) {
        if (unavailable != null) next = Activity.OFF;
        activity = Activity.OFF;
        synchronized (recentImu) {
            recentImu.clear(); // The next ones may come from another IMU
        }
        // What follows may have other settings than the recording says
        if (recorder != null) recorder.stop();
        synchronized (pairs) {
            var oldSync = sync;
            sync = null;
            if (oldSync != null) oldSync.flush();
            for (var p = pairs.poll(); p != null; p = pairs.poll()) release(p);
        }
        closeEstimators();
        this.board = board;
        if (stereoCalibrator != null) stereoCalibrator.close();
        stereoCalibrator = next == Activity.STEREO_CALIBRATION ? new StereoCalibrator(board) : null;
        boardView = null;
        leftLens = rightLens = null;
        imageSize = null;
        snapshotWanted = false;
        imuResult = null;
        levelResult = null;
        error = null;
        failedAt = 0;
        lastFrame = null;
        lastPairNanos = 0;
        foundTags.clear();
        pairTimes.clear();
        unusableImu = 0;
        droppedPairs = 0;
        for (var r : List.of(leftRate, rightRate, pairRate, imuRate)) r.clear();
        imuGaps.clear();
        if (imuInput != null) imuInput.close();
        imuInput = null;
        if (fieldPoses != null) fieldPoses.close();
        fieldPoses = null;
        fieldPose = null;

        var s = settings();
        leftCamera = s.leftCamera;
        rightCamera = s.rightCamera;
        var nt = NetworkTablesManager.getInstance();
        if (next == Activity.RUNNING) {
            if (publisher != null && hostnameChanged()) closeFeed();
            if (publisher == null) {
                feed = feed();
                publisher = new VioPublisher(feed);
                diagnostics = new VioDiagnostics(feed);
            }
            if (log == null) log = new VioLog(logFolder, feed);
            fieldPoses = new FieldPoseTopic(feed, VioManager::timeSyncOffset);
        }
        if (publisher != null) {
            publisher.notOnField();
            publisher.status(next == Activity.RUNNING ? "starting" : "off");
        }
        if (next != Activity.OFF) {
            sync =
                    new StereoSynchronizer<>(
                            new StereoSyncConfig(Math.round(s.maxSkewMs * 1e6), 8),
                            f -> f.payload().gray.release());
            if (s.mode == VioSettings.Mode.CAMERAS_AND_IMU || next == Activity.IMU_CALIBRATION) {
                imuInput =
                        s.imuSource == VioSettings.ImuSource.THIS_DEVICE
                                ? new IioImu()
                                : new ImuTopic(nt.getNTInst(), s.imuTopic, VioManager::timeSyncOffset);
            }
        }
        activity = next;
        publishStatus();
        if (next == Activity.OFF && log != null) {
            var ended = log;
            log = null;
            ended.close();
        }
    }

    /** This device's table: each coprocessor that runs VIO has its own, named after its hostname. */
    static NetworkTable feed() {
        var vio = NetworkTablesManager.getInstance().kRootTable.getSubTable("vio");
        var hostname = NetworkTablesManager.getHostname();
        // Nameless, it would look like none of them
        boolean named = hostname != null && !hostname.isBlank();
        return vio.getSubTable(named ? hostname : new NetworkConfig().hostname);
    }

    private boolean hostnameChanged() {
        return !feed().getPath().equals(feed.getPath());
    }

    private void closeFeed() {
        publisher.status("off");
        publisher.close();
        publisher = null;
        diagnostics.close();
        diagnostics = null;
        if (log != null) log.close();
        log = null;
    }

    /** Saves what the estimator learned about the stereo calibration, if that is still in use. */
    private void keepLearned() {
        var s = settings();
        if (vio == null || !s.learnStereoError || s.stereo == null || s.stereo != stereoInUse) return;
        var learned = VioConfigJson.learned(lastFrame, s.stereo.learned);
        if (learned == null) return;
        s.stereo.learned = learned;
        // Not save(): the settings the page shows are the same
        ConfigManager.getInstance().requestSave();
    }

    private void closeEstimators() {
        keepLearned();
        var v = vio;
        vio = null;
        if (v != null) v.close();
        var c = imuCalibration;
        imuCalibration = null;
        if (c != null) c.close();
        var g = rigCalibration;
        rigCalibration = null;
        if (g != null) g.close();
    }

    private void run() {
        ComputeManager.getInstance().applyToCurrentThread(ThreadRole.VIO);
        while (!Thread.interrupted()) {
            try {
                pollImu();
                var pair = pairs.poll(5, TimeUnit.MILLISECONDS);
                if (pair == null) continue;
                try {
                    process(pair);
                } finally {
                    release(pair);
                }
            } catch (InterruptedException e) {
                return;
            } catch (Exception e) {
                logger.error("Exception in the VIO thread", e);
            }
        }
    }

    private void process(StereoPair<Image> pair) throws InterruptedException {
        // Not under the lock: readings may take a while to come
        long give_up = MathUtils.wpiNanoTime() + IMU_WAIT_NANOS;
        for (var v = vio; v != null && !v.ready(pair.captureNanos()); v = vio) {
            // No use waiting for an IMU that isn't there
            long now = MathUtils.wpiNanoTime();
            if (now > give_up || now - lastImuNanos > 500_000_000L) break;
            Thread.sleep(1);
            pollImu();
        }
        synchronized (lock) {
            if (activity == Activity.OFF) return;
            pairRate.add(1);
            lastPairNanos = MathUtils.wpiNanoTime();
            if (failedAt != 0 && lastPairNanos - failedAt < RETRY_NANOS) return;
            try {
                handle(pair);
                error = null;
                failedAt = 0;
            } catch (IllegalArgumentException | IllegalStateException | IOException e) {
                if (!String.valueOf(e.getMessage()).equals(error)) logger.error("VIO: " + e.getMessage());
                error = String.valueOf(e.getMessage());
                failedAt = lastPairNanos;
                closeEstimators();
                if (publisher != null) {
                    publisher.notOnField();
                    publisher.status("error");
                }
            }
        }
    }

    private void handle(StereoPair<Image> pair) throws IOException {
        Image left = pair.left().payload(), right = pair.right().payload();
        if (leftLens == null) {
            var l = lens(left, "left");
            var r = lens(right, "right");
            if (left.gray.cols() != right.gray.cols() || left.gray.rows() != right.gray.rows()) {
                throw new IllegalStateException(
                        "The cameras run at different resolutions. Set both to the same one.");
            }
            imageSize = left.gray.size();
            rightLens = r;
            leftLens = l;
        }
        long stamp = pair.captureNanos();
        switch (activity) {
            case RUNNING -> {
                if (vio == null) vio = createEstimator();
                if (fieldPoses != null) {
                    var newest = fieldPoses.poll();
                    if (newest != null) fieldPose = newest;
                }
                if (fieldPose != null) {
                    var p = fieldPose;
                    fieldPose = null;
                    vio.setFieldPose(p.id(), p.timeNanos(), p.pose(), p.positionSigma(), p.yawSigma());
                    if (recorder != null) recorder.fieldPose(stamp, p);
                }
                giveTags(pair);
                lastFrame =
                        VioConfigJson.read(vio.process(stamp, left.gray.nativeObj, right.gray.nativeObj));
                latencyMs = (MathUtils.wpiNanoTime() - stamp) * 1e-6;
                if (recorder != null) recorder.result(stamp, lastFrame, latencyMs);
                var state = lastFrame.get("status").asText();
                boolean running = state.equals("running");
                diagnostics.frame(lastFrame, latencyMs);
                if (running && lastFrame.has("pose")) {
                    publisher.frame(lastFrame);
                } else {
                    publisher.notOnField(lastFrame.get("timestampNs").asLong());
                }
                publisher.status(state);
                if (MathUtils.wpiNanoTime() - lastKept > KEEP_LEARNED_NANOS) {
                    keepLearned();
                    lastKept = MathUtils.wpiNanoTime();
                }
            }
            case STEREO_CALIBRATION -> {
                boardView = stereoCalibrator.look(left.gray, right.gray);
                if (snapshotWanted && boardView.usable()) {
                    stereoCalibrator.keep();
                    snapshotWanted = false;
                }
            }
            case IMU_CALIBRATION -> {
                if (imuCalibration == null) {
                    var s = settings();
                    checkStereo(s);
                    imuCalibration =
                            new LiveImuCalibration(
                                    VioConfigJson.write(VioConfigJson.cameras(s, leftLens, rightLens)));
                }
                imuCalibration.process(stamp, left.gray.nativeObj, right.gray.nativeObj);
                if (MathUtils.wpiNanoTime() - lastSolve > SOLVE_PERIOD_NANOS) solveImu();
            }
            case LEVEL_CALIBRATION -> {
                if (vio == null) {
                    var s = settings();
                    checkStereo(s);
                    vio = new LiveVio(VioConfigJson.write(VioConfigJson.level(s, leftLens, rightLens)));
                }
                var result =
                        VioConfigJson.read(vio.process(stamp, left.gray.nativeObj, right.gray.nativeObj));
                if (result.has("level")) levelResult = result.get("level");
            }
            case RIG_CALIBRATION -> {
                if (rigCalibration == null) {
                    rigCalibration = new RigCalibration(settings(), board, leftLens, rightLens, imageSize);
                }
                rigCalibration.add(stamp, left.gray, right.gray);
            }
            case OFF -> {}
        }
    }

    private void solveImu() {
        try {
            imuResult = VioConfigJson.read(imuCalibration.solve());
        } catch (IOException e) {
            throw new IllegalStateException(e.getMessage(), e);
        }
        lastSolve = MathUtils.wpiNanoTime();
    }

    private LiveVio createEstimator() throws IOException {
        var s = settings();
        checkStereo(s);
        var config = VioConfigJson.write(estimatorConfig(s));
        var created = new LiveVio(config);
        if (log != null) log.config(config);
        stereoInUse = s.stereo;
        lastFrame = null; // An earlier estimator's
        return created;
    }

    private ObjectNode estimatorConfig(VioSettings s) throws IOException {
        var layout = ConfigManager.getInstance().getConfig().getApriltagFieldLayout();
        return VioConfigJson.estimator(s, leftLens, rightLens, layout);
    }

    private static StereoCalibrator.Lens lens(Image image, String side) {
        var c = image.calibration;
        if (c == null) {
            throw new IllegalStateException(
                    "The "
                            + side
                            + " camera is not calibrated at "
                            + image.gray.cols()
                            + "x"
                            + image.gray.rows()
                            + ". Calibrate it on the Cameras page first.");
        }
        if (c.lensmodel != null && c.lensmodel != CameraLensModel.LENSMODEL_OPENCV) {
            throw new IllegalStateException(
                    "The " + side + " camera's calibration uses a lens model VIO does not support.");
        }
        return StereoCalibrator.Lens.of(c);
    }

    private static String stereoProblem(VioSettings s) {
        if (s.stereo == null) return "The two cameras have no stereo calibration yet.";
        if (!s.stereo.leftCamera.equals(s.leftCamera) || !s.stereo.rightCamera.equals(s.rightCamera)) {
            return "The stereo calibration is of other cameras. Calibrate this pair.";
        }
        return null;
    }

    private void checkStereo(VioSettings s) {
        var problem = stereoProblem(s);
        if (problem != null) throw new IllegalStateException(problem);
        if (s.stereo.width != (int) imageSize.width || s.stereo.height != (int) imageSize.height) {
            throw new IllegalStateException(
                    "The stereo calibration was made at "
                            + s.stereo.width
                            + "x"
                            + s.stereo.height
                            + ", but the cameras now run at "
                            + (int) imageSize.width
                            + "x"
                            + (int) imageSize.height
                            + ".");
        }
        if (!Arrays.equals(s.stereo.leftIntrinsics, leftLens.intrinsics())
                || !Arrays.equals(s.stereo.rightIntrinsics, rightLens.intrinsics())) {
            throw new IllegalStateException(
                    "A camera was calibrated again since the stereo calibration. Repeat the stereo"
                            + " calibration.");
        }
    }

    // ---- Status for the web UI -------------------------------------------------------------------

    private void publishStatusIfActive() {
        if (activity == Activity.OFF) return;
        synchronized (lock) {
            if (activity == Activity.RUNNING && hostnameChanged()) {
                logger.info("The hostname changed: VIO starts over under " + feed().getPath());
                setActivity(Activity.RUNNING);
            }
        }
        publishStatus();
        var l = log;
        if (l != null) l.rotate();
    }

    public void publishStatus() {
        Map<String, Object> status;
        synchronized (lock) {
            status = status();
            if (diagnostics != null) {
                diagnostics.status(status, droppedPairs, timeSyncOffset() != Long.MIN_VALUE);
            }
        }
        DataChangeService.getInstance().publishEvent(OutgoingUIEvent.wrappedOf("vio", status));
    }

    /** The live state, as the web UI shows it. */
    public Map<String, Object> status() {
        synchronized (lock) {
            var out = new LinkedHashMap<String, Object>();
            out.put("activity", activity.name());
            out.put("settingsRevision", settingsRevision);
            out.put("warnings", warnings());
            if (recorder != null && !recorder.stopped()) out.put("recording", recorder.status());
            if (activity == Activity.OFF) return out;
            out.put("leftFps", leftRate.perSecond());
            out.put("rightFps", rightRate.perSecond());
            out.put("pairFps", pairRate.perSecond());
            out.put("imuHz", imuRate.perSecond());
            var gaps = imuRate.perSecond() > 0 ? imuGaps.get() : null;
            if (gaps != null) {
                out.put("imuMissing", gaps.missing());
                out.put("imuLongestGapMs", gaps.longestMs());
            }
            var s = sync;
            if (s != null) out.put("skewMs", s.stats().meanAbsSkewNanos() * 1e-6);
            if (activity == Activity.RUNNING && lastFrame != null && error == null) {
                out.put("frame", VioConfigJson.toMap(lastFrame));
                out.put("latencyMs", latencyMs);
            }
            if (activity == Activity.STEREO_CALIBRATION) {
                var c = new HashMap<String, Object>();
                c.put("snapshots", stereoCalibrator.snapshots());
                c.put("minSnapshots", StereoCalibrator.MIN_SNAPSHOTS);
                c.put("goodSnapshots", StereoCalibrator.GOOD_SNAPSHOTS);
                c.put("goodCoverage", StereoCalibrator.GOOD_COVERAGE);
                c.put("coverageColumns", StereoCalibrator.COVERAGE_COLUMNS);
                if (imageSize != null) {
                    c.put("leftCoverage", stereoCalibrator.coverage(false, imageSize));
                    c.put("rightCoverage", stereoCalibrator.coverage(true, imageSize));
                }
                c.put("waiting", snapshotWanted);
                if (boardView != null) {
                    c.put("leftCorners", boardView.left());
                    c.put("rightCorners", boardView.right());
                    c.put("commonCorners", boardView.common());
                    c.put("steady", boardView.steady());
                    c.put("usable", boardView.usable());
                }
                out.put("stereo", c);
            }
            if (activity == Activity.RIG_CALIBRATION && rigCalibration != null) {
                out.put("rig", rigCalibration.status());
            }
            if (activity == Activity.LEVEL_CALIBRATION && levelResult != null) {
                out.put("level", VioConfigJson.toMap(levelResult));
            }
            if (activity == Activity.IMU_CALIBRATION && imuResult != null) {
                var c = VioConfigJson.toMap(imuResult);
                var mount = new VioSettings.Mount();
                mount.setRotation(rotation(imuResult.get("rotation")));
                c.put("mount", mount);
                out.put("imu", c);
            }
            return out;
        }
    }

    private List<String> warnings() {
        var out = new ArrayList<String>();
        if (unavailable != null) out.add(unavailable);
        if (recorder != null && recorder.problem() != null) out.add(recorder.problem());
        if (activity == Activity.OFF) return out;
        if (leftCamera.isEmpty() || rightCamera.isEmpty()) {
            out.add("Choose the left and right camera.");
            return out;
        }
        boolean noLeft = leftRate.perSecond() == 0, noRight = rightRate.perSecond() == 0;
        if (noLeft) out.add("No images from the left camera.");
        if (noRight) out.add("No images from the right camera.");
        if (!noLeft && !noRight && pairRate.perSecond() == 0) {
            out.add(
                    "The two cameras' images are never taken within "
                            + settings().maxSkewMs
                            + " ms of each other. Trigger them together, or allow more time between them.");
        }
        if (error != null) out.add(error);
        if (imuInput != null) {
            if (imuRate.perSecond() == 0) {
                out.add(imuInput.nothingComes(unusableImu > 0));
            } else if (imuRate.perSecond() < 45) {
                out.add("The IMU readings come too slowly: send at least 50 a second, better 100 or more.");
            } else if (settings().imuSource == VioSettings.ImuSource.ROBOT) {
                var gaps = imuGaps.get();
                if (gaps != null && gaps.missing() >= MANY_MISSING) {
                    out.add(
                            "Many IMU readings are missing. Send them from a thread of their own, such as a"
                                    + " Notifier, not from addPeriodic.");
                }
            }
        }
        if (lastFrame != null && activity == Activity.RUNNING && error == null) {
            if (lastFrame.path("voLost").asBoolean()) {
                out.add("Too little to see: the cameras cannot measure the motion.");
            }
            if (Math.abs(lastFrame.path("disparityOffsetPx").asDouble()) > MOVED_CAMERAS) {
                out.add(
                        "The cameras are no longer as they were calibrated. Check that they are mounted"
                                + " firmly, then repeat the stereo calibration.");
            }
            if (lastFrame.has("xfeatProblem")) {
                out.add(lastFrame.get("xfeatProblem").asText() + " VIO runs without it.");
            }
            if (lastFrame.path("restarts").asInt() > 0) {
                out.add("The estimator failed and started over " + lastFrame.path("restarts") + " times.");
            }
        }
        return out;
    }

    /** Events per second over the last one to two seconds. Thread-safe. */
    static class Rate {
        private static final long WINDOW = 1_000_000_000L;
        private long start = 0;
        private long count = 0;
        private double previous = 0;

        synchronized void add(int n) {
            roll(MathUtils.wpiNanoTime());
            count += n;
        }

        synchronized double perSecond() {
            long now = MathUtils.wpiNanoTime();
            roll(now);
            // The last full second, or what there is of the first one
            return previous > 0 ? previous : count / Math.max((now - start) * 1e-9, 0.2);
        }

        synchronized void clear() {
            start = 0;
            count = 0;
            previous = 0;
        }

        private void roll(long now) {
            if (now - start < WINDOW) return;
            previous = now - start < 2 * WINDOW ? count / ((now - start) * 1e-9) : 0;
            count = 0;
            start = now;
        }
    }
}
