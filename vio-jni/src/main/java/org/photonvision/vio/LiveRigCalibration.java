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
 * Finds where the right camera and the IMU sit next to the left camera, from a ChArUco board that
 * stands still while the rig moves (vio-core's LiveRigCalibration; LiveVio.h describes the JSON).
 */
public final class LiveRigCalibration implements AutoCloseable {
    private long handle;

    /**
     * @throws IllegalArgumentException with a message for the user, if the configuration cannot work
     */
    public LiveRigCalibration(String config) {
        handle = VioJNI.createRig(config);
    }

    /** As {@link LiveVio#addImu}. */
    public synchronized void addImu(long[] timesNanos, double[] values) {
        if (handle != 0) VioJNI.addRigImu(handle, timesNanos, values);
    }

    /**
     * The board's inner corners in an image pair, by OpenCV's ChArUco ids, with x and y for each.
     *
     * @return the progress, as JSON
     */
    public synchronized String addViews(
            long stampNanos, int[] leftIds, double[] leftPixels, int[] rightIds, double[] rightPixels) {
        if (handle == 0) throw new IllegalStateException("closed");
        return VioJNI.addRigViews(handle, stampNanos, leftIds, leftPixels, rightIds, rightPixels);
    }

    /** The result, as JSON. Takes seconds. */
    public synchronized String solve() {
        if (handle == 0) throw new IllegalStateException("closed");
        return VioJNI.solveRig(handle);
    }

    @Override
    public synchronized void close() {
        if (handle != 0) VioJNI.destroyRig(handle);
        handle = 0;
    }
}
