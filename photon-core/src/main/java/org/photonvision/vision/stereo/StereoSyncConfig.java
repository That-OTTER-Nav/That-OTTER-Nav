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

package org.photonvision.vision.stereo;

/**
 * How strictly frames are paired.
 *
 * @param toleranceNanos the largest |right - left| capture-time difference accepted as a pair
 * @param maxQueue frames kept per side while waiting for the other camera; older ones are dropped
 */
public record StereoSyncConfig(long toleranceNanos, int maxQueue) {
    public enum TriggerMode {
        /** Both sensors exposed by one trigger signal: tight tolerance. */
        HARDWARE_TRIGGER,
        /** Independent free-running cameras: anything closer than half a frame period. */
        FREE_RUN
    }

    /** The Phase 2 target for triggered stereo: under 1 ms skew. */
    public static final long HARDWARE_TRIGGER_TOLERANCE_NANOS = 1_000_000;

    public StereoSyncConfig {
        if (toleranceNanos < 0) throw new IllegalArgumentException("tolerance must be >= 0");
        if (maxQueue < 1) throw new IllegalArgumentException("maxQueue must be >= 1");
    }

    public static StereoSyncConfig forFrameRate(double fps, TriggerMode mode) {
        if (!(fps > 0)) throw new IllegalArgumentException("fps must be > 0");
        long period = Math.round(1e9 / fps);
        long tol =
                switch (mode) {
                    case HARDWARE_TRIGGER -> Math.min(HARDWARE_TRIGGER_TOLERANCE_NANOS, period / 2);
                    // Strictly less than half a period, so a frame can never match two frames of the other
                    // side.
                    case FREE_RUN -> period / 2 - 1;
                };
        return new StereoSyncConfig(tol, 8);
    }
}
