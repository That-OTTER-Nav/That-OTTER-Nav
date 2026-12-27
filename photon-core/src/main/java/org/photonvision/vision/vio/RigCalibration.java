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
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import java.io.IOException;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Size;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;
import org.photonvision.vio.LiveRigCalibration;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe.FindCornersPipeParams;

/**
 * Where the right camera and the IMU sit next to the left camera, from one recording of a ChArUco
 * board that stands still while the robot moves in front of it. Unlike the other two calibrations,
 * it also finds the distances between the IMU and the camera.
 *
 * <p>The images and {@link #finish} come from one thread at a time; the solution is found on a
 * thread of its own.
 */
class RigCalibration implements AutoCloseable {
    private static final Logger logger = new Logger(RigCalibration.class, LogGroup.VisionModule);

    /** The recording ends by itself after this long, so one left running costs no memory. */
    private static final long MAX_NANOS = 180_000_000_000L;

    /** Worse than this, the motion has not shown the camera's place along an axis (m). */
    static final double MAX_POSITION_SIGMA = 0.03;

    /** Worse than this about any axis, the camera's direction is not known. */
    static final double MAX_ROTATION_SIGMA_DEG = 1;

    enum State {
        RECORDING,
        SOLVING,
        /** With at least one result. */
        DONE,
        FAILED
    }

    /**
     * @param imuToCamera with what could not be measured as it was before
     * @param measured for x, y and z, whether the motion showed the camera's distance along it
     */
    record Inertial(
            VioSettings.Mount imuToCamera,
            boolean[] measured,
            VioSettings.ImuCalibration calibration,
            int views) {}

    private final FindCornersPipeParams board;
    private final BoardFinder leftFinder, rightFinder;
    private final StereoCalibrator.Lens left, right;
    private final Size size;
    private final VioSettings.Mount before;
    private final boolean usesImu;
    private final LiveRigCalibration calibrator;
    private final List<StereoCalibrator.Snapshot> snapshots = new ArrayList<>();

    private long firstNanos = 0;
    private volatile long imuReadings = 0;
    private volatile State state = State.RECORDING;
    private volatile Map<String, Object> progress = Map.of();
    private volatile String message = "";
    private volatile VioSettings.StereoCalibration stereo;
    private volatile Map<String, Object> stereoDetails;
    private volatile Inertial inertial;

    /**
     * @throws IllegalArgumentException with a message for the user, if the settings cannot work
     */
    RigCalibration(
            VioSettings s,
            FindCornersPipeParams board,
            StereoCalibrator.Lens left,
            StereoCalibrator.Lens right,
            Size size)
            throws IOException {
        this.board = board;
        this.left = left;
        this.right = right;
        this.size = size;
        leftFinder = new BoardFinder(board);
        rightFinder = new BoardFinder(board);
        before = s.imuToCamera;
        usesImu = s.mode == VioSettings.Mode.CAMERAS_AND_IMU;
        calibrator =
                new LiveRigCalibration(VioConfigJson.write(VioConfigJson.rig(s, left, right, size, board)));
    }

    State state() {
        return state;
    }

    void addImu(long[] timesNanos, double[] values) {
        if (!usesImu || state != State.RECORDING) return;
        calibrator.addImu(timesNanos, values);
        imuReadings += timesNanos.length;
    }

    /** Adds an image pair. */
    void add(long stampNanos, Mat leftGray, Mat rightGray) throws IOException {
        if (state != State.RECORDING) return;
        if (firstNanos == 0) firstNanos = stampNanos;
        var l = leftFinder.find(leftGray);
        var r = rightFinder.find(rightGray);
        var p =
                VioConfigJson.read(calibrator.addViews(stampNanos, ids(l), pixels(l), ids(r), pixels(r)));
        // It keeps a pair when the board is seen from a new place
        if (p.get("stereoViews").asInt() > snapshots.size()) {
            snapshots.add(StereoCalibrator.common(board, l, r));
        }
        var now = VioConfigJson.toMap(p);
        now.put("seconds", (stampNanos - firstNanos) * 1e-9);
        progress = now;
        if (stampNanos - firstNanos > MAX_NANOS) finish();
    }

    private static int[] ids(Point[] corners) {
        var out = new ArrayList<Integer>();
        for (int i = 0; i < corners.length; i++) if (corners[i] != null) out.add(i);
        return out.stream().mapToInt(i -> i).toArray();
    }

    private static double[] pixels(Point[] corners) {
        var out = new ArrayList<Double>();
        for (var c : corners) {
            if (c == null) continue;
            out.add(c.x);
            out.add(c.y);
        }
        return out.stream().mapToDouble(d -> d).toArray();
    }

    /** Ends the recording and solves, in the background. */
    void finish() {
        if (state != State.RECORDING) return;
        state = State.SOLVING;
        var thread = new Thread(this::solve, "RigCalibration");
        thread.setDaemon(true);
        thread.start();
    }

    private void solve() {
        var missing = new ArrayList<String>();
        try (calibrator) {
            var result = VioConfigJson.read(calibrator.solve());
            readStereo(result.get("stereo"), missing);
            if (usesImu) readImu(result.get("imu"), missing);
        } catch (IOException | RuntimeException e) {
            logger.error("The rig calibration failed", e);
            missing.add("The calibration failed: " + e.getMessage());
        }
        message = String.join(" ", missing);
        state = stereo == null && inertial == null ? State.FAILED : State.DONE;
        logger.info("Rig calibration: " + state + " " + message);
    }

    private void readStereo(JsonNode s, List<String> missing) {
        if (s.isNull()) {
            missing.add(
                    "The right camera's place was not found: both cameras have to see the board, from"
                            + " several places.");
            return;
        }
        try {
            stereo =
                    StereoCalibrator.describe(
                            doubles(s.get("leftFromRight")),
                            snapshots,
                            left,
                            right,
                            size,
                            s.get("rmsPixels").asDouble());
            stereo.snapshots = s.get("views").asInt();
            stereoDetails = VioConfigJson.toMap(s);
        } catch (IllegalStateException e) {
            missing.add(e.getMessage());
        }
    }

    private void readImu(JsonNode s, List<String> missing) {
        if (s.isNull()) {
            missing.add(
                    imuReadings == 0
                            ? "No IMU readings came."
                            : "The IMU's place was not found: move for longer, with the board in view.");
            return;
        }
        double[] rotationSigma = doubles(s.get("rotationSigmaDeg"));
        double worst = Math.max(rotationSigma[0], Math.max(rotationSigma[1], rotationSigma[2]));
        if (worst > MAX_ROTATION_SIGMA_DEG) {
            missing.add("The IMU's place was not found: turn more, about every axis.");
            return;
        }
        double[] at = doubles(s.get("position"));
        double[] sigma = doubles(s.get("positionSigma"));
        double[] old = {before.x, before.y, before.z};
        var measured = new boolean[3];
        for (int i = 0; i < 3; i++) {
            measured[i] = sigma[i] <= MAX_POSITION_SIGMA;
            if (!measured[i]) at[i] = old[i];
        }
        var mount = new VioSettings.Mount();
        mount.x = at[0];
        mount.y = at[1];
        mount.z = at[2];
        double[] q = doubles(s.get("rotation"));
        mount.setRotation(new Rotation3d(new Quaternion(q[0], q[1], q[2], q[3])));
        var c = new VioSettings.ImuCalibration();
        c.timeOffsetMs = s.get("timeOffsetMs").asDouble();
        c.timeOffsetSigmaMs = s.get("timeOffsetSigmaMs").asDouble();
        c.rotationSigmaDeg = worst;
        c.positionSigmaMeters = sigma;
        inertial = new Inertial(mount, measured, c, s.get("views").asInt());
    }

    private static double[] doubles(JsonNode list) {
        var out = new double[list.size()];
        for (int i = 0; i < out.length; i++) out[i] = list.get(i).asDouble();
        return out;
    }

    /**
     * Puts what was found into the settings.
     *
     * @throws IllegalStateException with a message for the user, if there is nothing
     */
    void apply(VioSettings s) {
        if (state != State.DONE) {
            throw new IllegalStateException(message.isEmpty() ? "There is no result yet." : message);
        }
        if (stereo != null) {
            stereo.leftCamera = s.leftCamera;
            stereo.rightCamera = s.rightCamera;
            s.stereo = stereo;
        }
        if (inertial != null) {
            s.imuToCamera = inertial.imuToCamera;
            s.imuCalibration = inertial.calibration;
        }
    }

    /** For the web UI. */
    Map<String, Object> status() {
        var out = new LinkedHashMap<String, Object>(progress);
        out.put("state", state.name());
        out.put("usesImu", usesImu);
        out.put("imuReadings", imuReadings);
        out.put("message", message);
        if (state == State.DONE) {
            if (stereo != null) {
                var c = new LinkedHashMap<String, Object>();
                c.put("baselineMeters", stereo.baselineMeters);
                c.put("rowErrorPixels", stereo.rowErrorPixels);
                c.put("rmsPixels", stereo.rmsPixels);
                c.put("snapshots", stereo.snapshots);
                c.put("positionSigma", stereoDetails.get("positionSigma"));
                c.put("rotationSigmaDeg", stereoDetails.get("rotationSigmaDeg"));
                out.put("stereo", c);
            }
            if (inertial != null) out.put("imu", inertial);
        }
        return out;
    }

    @Override
    public void close() {
        // While it solves, the calibrator is the other thread's to close
        if (state == State.RECORDING) {
            state = State.FAILED;
            calibrator.close();
        }
    }
}
