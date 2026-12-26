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

import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.PubSubOption;
import java.util.Arrays;
import java.util.function.LongSupplier;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;

/**
 * The robot's pose from robot code, over the NetworkTables topic {@code fieldPose}. Eleven numbers:
 *
 * <pre>
 *   id, not 0 (a whole number below 2^53)
 *   when the robot was there, microseconds of the robot's clock (RobotController.getFPGATime)
 *   x, y, z (m), then the rotation as a quaternion w, x, y, z
 *   how far off the position (m) and the heading (rad) may be, 1 sigma
 * </pre>
 */
class FieldPoseTopic implements AutoCloseable {
    static final String NAME = "fieldPose";
    private static final Logger logger = new Logger(FieldPoseTopic.class, LogGroup.VisionModule);

    private final DoubleArraySubscriber subscriber;
    private final LongSupplier timeSyncOffsetMicros;
    private double refused = 0; // the last id, to say it once: robot code repeats them

    /**
     * @param timeSyncOffsetMicros the robot's clock less ours, or Long.MIN_VALUE while not known
     */
    FieldPoseTopic(NetworkTable table, LongSupplier timeSyncOffsetMicros) {
        this.timeSyncOffsetMicros = timeSyncOffsetMicros;
        subscriber =
                table
                        .getDoubleArrayTopic(NAME)
                        .subscribe(new double[0], PubSubOption.sendAll(true), PubSubOption.periodic(0.01));
    }

    /** The newest since the last call, or null if there is none that can be used. */
    FieldPose poll() {
        var queue = subscriber.readQueue();
        if (queue.length == 0) return null;
        double[] v = queue[queue.length - 1].value;
        if (!valid(v)) {
            refuse(v, "it is not valid");
            return null;
        }
        long offset = timeSyncOffsetMicros.getAsLong();
        if (offset == Long.MIN_VALUE) {
            // No telling when the robot was there. Robot code sees that it was not applied.
            refuse(v, "the clocks of the robot and this device are not synchronized");
            return null;
        }
        return new FieldPose(
                (long) v[0], ((long) v[1] - offset) * 1000, Arrays.copyOfRange(v, 2, 9), v[9], v[10]);
    }

    private static boolean valid(double[] v) {
        return v.length == 11
                && Arrays.stream(v).allMatch(Double::isFinite)
                && (long) v[0] != 0
                && Math.abs(v[5] * v[5] + v[6] * v[6] + v[7] * v[7] + v[8] * v[8] - 1) < 0.01
                && v[9] > 0
                && v[10] > 0;
    }

    private void refuse(double[] v, String why) {
        double id = v.length > 0 ? v[0] : -1;
        if (id != refused) logger.warn("Ignoring the robot's pose from robot code: " + why);
        refused = id;
    }

    @Override
    public void close() {
        subscriber.close();
    }
}
