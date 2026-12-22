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

import java.util.Random;

/**
 * Timing faults to inject into replayed stereo streams: per-frame Gaussian jitter, a constant skew
 * on the right camera, and random frame drops. Seeded, so a test sees the same faults every run.
 *
 * @param jitterSigmaNanos standard deviation of the per-frame capture-time noise (each side)
 * @param rightSkewNanos constant offset added to every right-camera timestamp
 * @param dropProbability chance of dropping each frame (each side, independently)
 * @param seed random seed
 */
public record TimingPerturbation(
        long jitterSigmaNanos, long rightSkewNanos, double dropProbability, long seed) {
    public static final TimingPerturbation NONE = new TimingPerturbation(0, 0, 0, 0);

    public TimingPerturbation {
        if (jitterSigmaNanos < 0) throw new IllegalArgumentException("jitter must be >= 0");
        if (dropProbability < 0 || dropProbability >= 1)
            throw new IllegalArgumentException("drop probability must be in [0, 1)");
    }

    Random newRandom() {
        return new Random(seed);
    }
}
