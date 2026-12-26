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

/**
 * Where robot code says the robot was, on the field.
 *
 * @param id names it: robot code repeats a pose until the estimator reports its id. Never 0.
 * @param timeNanos when, on the images' clock
 * @param pose x, y, z (m), then the rotation as a quaternion w, x, y, z
 * @param positionSigma how far off the position may be, 1 sigma (m)
 * @param yawSigma how far off the heading may be, 1 sigma (rad)
 */
record FieldPose(long id, long timeNanos, double[] pose, double positionSigma, double yawSigma) {}
