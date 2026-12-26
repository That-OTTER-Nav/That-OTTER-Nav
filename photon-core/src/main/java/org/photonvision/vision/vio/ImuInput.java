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

/** Where VIO gets its IMU readings. One thread calls it. */
interface ImuInput extends AutoCloseable {
    /**
     * Readings with a gyro and accelerometer, on the images' clock, in time order.
     *
     * @param values gyro x, y, z (rad/s) and accelerometer x, y, z (m/s^2) for each time
     * @param unusable how many more came that cannot be used
     */
    record Batch(long[] timesNanos, double[] values, int unusable) {}

    /** Everything that came since the last call. */
    Batch poll();

    /**
     * Why there are no readings, for the user.
     *
     * @param unusable whether some came that cannot be used
     */
    String nothingComes(boolean unusable);

    @Override
    void close();
}
