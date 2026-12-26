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
 * Finds how the left camera sits on the IMU, and the offset between their clocks, while both are
 * turned by hand (vio-core's {@code vio::LiveImuCalibration}). Thread-safe.
 */
public final class LiveImuCalibration implements AutoCloseable {
    private long handle;

    /**
     * @throws IllegalArgumentException with a message for the user, if the configuration cannot work
     */
    public LiveImuCalibration(String config) {
        handle = VioJNI.createCalibration(config);
    }

    /** As {@link LiveVio#addImu}. */
    public synchronized void addImu(long[] timesNanos, double[] values) {
        if (handle != 0) VioJNI.addCalibrationImu(handle, timesNanos, values);
    }

    public synchronized void process(long stampNanos, long leftMat, long rightMat) {
        if (handle != 0) VioJNI.processCalibration(handle, stampNanos, leftMat, rightMat);
    }

    /** The result so far, as JSON (LiveVio.h). */
    public synchronized String solve() {
        if (handle == 0) throw new IllegalStateException("closed");
        return VioJNI.solveCalibration(handle);
    }

    @Override
    public synchronized void close() {
        if (handle != 0) VioJNI.destroyCalibration(handle);
        handle = 0;
    }
}
