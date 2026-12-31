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

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;

/**
 * The stereo VIO estimator (vio-core's {@code vio::LiveVio}). The JSON it takes and returns is
 * described in vio-core/src/main/native/include/vio/live/LiveVio.h.
 *
 * <p>{@link #addImu} may be called from any thread; the rest from one at a time.
 */
public final class LiveVio implements AutoCloseable {
    private static Path xfeatModel;

    private long handle;

    /** XFeat's network for the NPU, as a file for the configuration's {@code xfeat_model}. */
    public static synchronized Path xfeatModel() throws IOException {
        if (xfeatModel == null || !Files.exists(xfeatModel)) {
            try (var in = LiveVio.class.getResourceAsStream("xfeat.rnpu")) {
                if (in == null) throw new IOException("xfeat.rnpu is missing from the program");
                var file = Files.createTempFile("xfeat", ".rnpu");
                file.toFile().deleteOnExit();
                Files.copy(in, file, StandardCopyOption.REPLACE_EXISTING);
                xfeatModel = file;
            }
        }
        return xfeatModel;
    }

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
     * Where robot code says the robot was at a time, on the field. It is applied once, with the first
     * images from that time or later, moved along by the motion measured since; the status then has
     * its id as {@code fieldPoseId}. Nothing happens if the time is too long ago, 2 s or before the
     * estimator started.
     *
     * @param id not 0
     * @param stampNanos on the images' clock
     * @param pose x, y, z (m), then the rotation as a quaternion w, x, y, z. Roll and pitch only
     *     count without an IMU.
     * @param positionSigma how far off the position may be, 1 sigma (m)
     * @param yawSigma how far off the heading may be, 1 sigma (rad)
     * @throws IllegalArgumentException if a value is not finite, or an uncertainty not above 0
     */
    public void setFieldPose(
            long id, long stampNanos, double[] pose, double positionSigma, double yawSigma) {
        if (handle == 0) throw new IllegalStateException("closed");
        VioJNI.setFieldPose(handle, id, stampNanos, pose, positionSigma, yawSigma);
    }

    /**
     * What someone else found in the left image of the pair with this stamp, also when that is
     * nothing: before or after {@link #process} has that pair. While these come, the estimator does
     * not look for tags itself.
     *
     * @param ids of the tags of the field layout's family, read without corrected bits
     * @param corners x and y (px, pixel centers at integers) of four corners for each tag, in the
     *     detector's order
     * @param margins the decision margin of each tag
     */
    public void addTags(long stampNanos, int[] ids, double[] corners, double[] margins) {
        if (handle == 0) throw new IllegalStateException("closed");
        VioJNI.addTags(handle, stampNanos, ids, corners, margins);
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
