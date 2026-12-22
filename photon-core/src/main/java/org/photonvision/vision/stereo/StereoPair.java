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

/** A matched left/right pair. Skew is right minus left capture time. */
public record StereoPair<T>(TimestampedFrame<T> left, TimestampedFrame<T> right) {
    public long skewNanos() {
        return right.captureNanos() - left.captureNanos();
    }

    /** The pair's timestamp: the midpoint of the two capture times. */
    public long captureNanos() {
        return left.captureNanos() + skewNanos() / 2;
    }
}
