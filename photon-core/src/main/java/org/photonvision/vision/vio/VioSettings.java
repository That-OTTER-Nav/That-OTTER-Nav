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

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;

/** What the user sets up on the web UI's VIO page. Saved with the rest of the configuration. */
public class VioSettings {
    public enum Mode {
        /** Mode a: stereo visual odometry alone. */
        CAMERAS_ONLY,
        /** Mode b: visual-inertial odometry, with raw IMU readings. */
        CAMERAS_AND_IMU
    }

    /** Where the IMU's readings come from. */
    public enum ImuSource {
        /** Robot code, over {@link #imuTopic}. */
        ROBOT,
        /** An IMU wired to the device PhotonVision runs on ({@link IioImu}). */
        THIS_DEVICE
    }

    /** A transform as people type it: metres and degrees, WPILib axes. */
    public static class Mount {
        public double x, y, z;
        public double rollDeg, pitchDeg, yawDeg;

        public Mount() {}

        public Mount(Transform3d t) {
            x = t.getX();
            y = t.getY();
            z = t.getZ();
            setRotation(t.getRotation());
        }

        public void setRotation(Rotation3d r) {
            rollDeg = Math.toDegrees(r.getX());
            pitchDeg = Math.toDegrees(r.getY());
            yawDeg = Math.toDegrees(r.getZ());
        }

        public Transform3d toTransform() {
            return new Transform3d(
                    new Translation3d(x, y, z),
                    new Rotation3d(
                            Math.toRadians(rollDeg), Math.toRadians(pitchDeg), Math.toRadians(yawDeg)));
        }
    }

    public boolean enabled = false;

    /** Unique names of the two cameras, as seen from behind them. */
    public String leftCamera = "";

    public String rightCamera = "";

    /** Frames taken farther apart than this are not a stereo pair. */
    public double maxSkewMs = 5.0;

    public Mode mode = Mode.CAMERAS_ONLY;

    /** The left camera on the robot. */
    public Mount robotToCamera = new Mount();

    /** The left camera on the IMU: the axes the IMU's readings are given in. */
    public Mount imuToCamera = new Mount();

    /** A name from imu-presets.json. */
    public String imuPreset = "pigeon2";

    /** Datasheet noise is for a still sensor; a driving robot shakes. */
    public double imuNoiseScale = 10.0;

    /** The accelerometer's, on top of {@link #imuNoiseScale}: it feels the shaking most. */
    public double accelNoiseScale = 10.0;

    public ImuSource imuSource = ImuSource.ROBOT;
    public String imuTopic = ImuTopic.DEFAULT_NAME;

    public boolean useTags = true;
    public double tagSizeMeters = 0.1651;
    public boolean mapReuse = true;

    /** Learn while driving what the stereo calibration is off by, and keep it for the next start. */
    public boolean learnStereoError = true;

    /**
     * With an IMU: while no AprilTags are seen, solve the last camera views and the IMU readings
     * between them together, on a thread of its own, and correct VIO with it. With tags in view it
     * rests: it gained nothing then (devTools/bench/ABLATION.md).
     */
    public boolean tightFusion = false;

    /**
     * Find features that were lost, after a jolt or a blurred image, with the XFeat neural network.
     * It needs the NPU of an RK3588; elsewhere VIO runs without, and says so.
     */
    public boolean xfeatRecover = false;

    /** With {@link #mapReuse}: know places again by XFeat's descriptors. Needs the same NPU. */
    public boolean xfeatPlaces = false;

    /**
     * VIO follows its features in images at most this wide, shrunk in proportion; 0: the cameras' own
     * size. AprilTags are always looked for in the full image. Why 640: devTools/bench/SPEED.md.
     */
    public int trackingWidth = 640;

    /** Null until calibrated. */
    public StereoCalibration stereo = null;

    /** Null until calibrated; {@link #imuToCamera}'s rotation then came from it. */
    public ImuCalibration imuCalibration = null;

    /**
     * Null until calibrated: up is then as {@link #robotToCamera} has it. It is in the IMU's axes, so
     * it goes when the IMU does ({@link #dropStaleLevel}).
     */
    public LevelCalibration level = null;

    /** Turned by more than this, the IMU or the camera has been moved (deg). */
    private static final double MOVED_DEG = 2;

    /** What {@link #dropStaleLevel} compares with, as it is now. */
    static VioSettings imuOf(VioSettings s) {
        var out = new VioSettings();
        out.imuPreset = s.imuPreset;
        out.imuSource = s.imuSource;
        out.imuTopic = s.imuTopic;
        out.imuToCamera = new Mount(s.imuToCamera.toTransform());
        return out;
    }

    /** Forgets {@link #level} if it was found with another IMU, or one that sat differently. */
    void dropStaleLevel(VioSettings before) {
        double turned =
                imuToCamera
                        .toTransform()
                        .getRotation()
                        .minus(before.imuToCamera.toTransform().getRotation())
                        .getAngle();
        if (!imuPreset.equals(before.imuPreset)
                || imuSource != before.imuSource
                || !imuTopic.equals(before.imuTopic)
                || Math.toDegrees(turned) > MOVED_DEG) {
            level = null;
        }
    }

    /** How the right camera sits next to the left one. */
    public static class StereoCalibration {
        public String leftCamera = "", rightCamera = "";
        public int width, height;

        /** fx, fy, cx, cy of each camera at the time: a new camera calibration makes this stale. */
        public double[] leftIntrinsics = {}, rightIntrinsics = {};

        /**
         * The same, refined on the pictures both cameras took of the board. VIO uses these; null: the
         * cameras' own. The distortion is always the cameras' own.
         */
        public double[] leftRefined = null, rightRefined = null;

        /** 4x4, row by row, right optical frame to left. */
        public double[] leftFromRight = {};

        public double baselineMeters;

        /** Reprojection error over all corners (px RMS). */
        public double rmsPixels;

        /** How far matching corners are off the same image row once rectified (px RMS). */
        public double rowErrorPixels;

        /** Those used, and those taken: ones that did not fit the others are left out. */
        public int snapshots;

        public int taken;

        /** Null until learned. It is part of the calibration, so that a new one starts without. */
        public LearnedError learned = null;
    }

    /**
     * By how much the distances between matching points (along the row) are off, from errors in the
     * angle between the cameras, the image centers and the focal lengths. Found while driving. In
     * pixels of the camera's own size, whatever {@link #trackingWidth} is.
     *
     * @param offset in the middle of the image
     * @param slope its change over one focal length to the right
     */
    public record LearnedError(double offset, double offsetSigma, double slope, double slopeSigma) {}

    /** Which way is up on the robot, so that VIO can start while it drives. */
    public static class LevelCalibration {
        /** The direction in the IMU's axes that points up when the robot stands level. */
        public double[] up = {0, 0, 1};

        /** Found standing still, else while driving. */
        public boolean atRest;

        /** How long that took (s), and how far the robot tilted meanwhile (deg RMS). */
        public double seconds, spreadDeg;

        /** From what {@link #robotToCamera} says (deg); null if that was not set. */
        public Double mountingDeg = null;
    }

    /** The result of the camera-to-IMU calibration that is not in {@link #imuToCamera}. */
    public static class ImuCalibration {
        /** Image time on the IMU's clock = image timestamp + this. */
        public double timeOffsetMs;

        public double timeOffsetSigmaMs;
        public double rotationSigmaDeg;

        /** Between the camera's turning and the gyro's; 0 after a rig calibration. */
        public double residualDegPerSec;

        /**
         * After a rig calibration, how well it knows {@link #imuToCamera}'s x, y and z (m). Null if
         * they were typed in.
         */
        public double[] positionSigmaMeters = null;
    }
}
