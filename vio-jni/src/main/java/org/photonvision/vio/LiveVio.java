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
 * The stereo VIO estimator (vio-core's {@code vio::LiveVio}). The JSON it takes and returns is
 * described in vio-core/src/main/native/include/vio/live/LiveVio.h.
 *
 * <p>{@link #addImu} may be called from any thread; the rest from one at a time.
 */
public final class LiveVio implements AutoCloseable {
    private long handle;

    /**
     * @throws IllegalArgumentException with a message for the user, if the configuration cannot work
     */
    public LiveVio(String config) {
        handle = VioJNI.create(config);
    }

    /**
     * IMU readings, in time order, on the images' clock.
     *
     * @param values gyro x, y, z (rad/s) and accelerometer x, y, z (m/s^2) for each time
     */
    public synchronized void addImu(long[] timesNanos, double[] values) {
        if (handle != 0) VioJNI.addImu(handle, timesNanos, values);
    }

    /** Whether the IMU readings for an image taken then have all arrived. */
    public synchronized boolean ready(long stampNanos) {
        return handle != 0 && VioJNI.ready(handle, stampNanos);
    }

    /**
     * Processes a stereo pair of grayscale images (native addresses of the Mats) and returns the
     * status.
     */
    public String process(long stampNanos, long leftMat, long rightMat) {
        if (handle == 0) throw new IllegalStateException("closed");
        return VioJNI.process(handle, stampNanos, leftMat, rightMat);
    }

    /** Not while {@link #process} runs. */
    @Override
    public synchronized void close() {
        if (handle != 0) VioJNI.destroy(handle);
        handle = 0;
    }
}
