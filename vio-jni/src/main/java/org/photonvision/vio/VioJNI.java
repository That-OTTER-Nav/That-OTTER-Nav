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

package org.photonvision.vio;

/**
 * The raw native calls. Use {@link LiveVio} and {@link LiveImuCalibration}, which own the handles.
 * Every call that can fail throws IllegalArgumentException with a message for the user.
 */
final class VioJNI {
    private VioJNI() {}

    static native long create(String config);

    static native void destroy(long handle);

    /** values: gyro x, y, z (rad/s) and accelerometer x, y, z (m/s^2) for each time */
    static native void addImu(long handle, long[] timesNanos, double[] values);

    static native boolean ready(long handle, long stampNanos);

    /** pose: x, y, z (m), then the rotation as a quaternion w, x, y, z */
    static native void setFieldPose(
            long handle, long id, long stampNanos, double[] pose, double positionSigma, double yawSigma);

    /** corners: x and y (px) of four corners for each tag, in the detector's order */
    static native void addTags(
            long handle, long stampNanos, int[] ids, double[] corners, double[] margins);

    static native String process(long handle, long stampNanos, long leftMat, long rightMat);

    static native long createCalibration(String config);

    static native void destroyCalibration(long handle);

    static native void addCalibrationImu(long handle, long[] timesNanos, double[] values);

    static native void processCalibration(long handle, long stampNanos, long leftMat, long rightMat);

    static native String solveCalibration(long handle);

    static native long createRig(String config);

    static native void destroyRig(long handle);

    static native void addRigImu(long handle, long[] timesNanos, double[] values);

    /** ids: OpenCV's ChArUco corner ids; pixels: x and y for each */
    static native String addRigViews(
            long handle,
            long stampNanos,
            int[] leftIds,
            double[] leftPixels,
            int[] rightIds,
            double[] rightPixels);

    static native String solveRig(long handle);

    static native long createNapa(String family, int maxHamming);

    static native void destroyNapa(long handle);

    /** For each tag 11 values: id, hamming, decision margin, then x and y (px) of its corners */
    static native double[] detectNapa(long handle, long grayMat);
}
