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

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawSubscriber;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.function.LongSupplier;

/**
 * IMU readings from robot code, over a raw NetworkTables topic. Each value holds one or more
 * readings of 44 bytes, little-endian (vio-core's ImuWireSample):
 *
 * <pre>
 *   u8  version (1)
 *   u8  flags: bit 0 gyro, bit 1 accelerometer, bit 2 yaw
 *   u16 sequence number
 *   i64 timestamp, microseconds, the robot's clock (RobotController.getFPGATime)
 *   f32 gyro x, y, z (rad/s)
 *   f32 accelerometer x, y, z (m/s^2, reading +9.8 up when still)
 *   f32 yaw (rad)
 *   u32 reserved (0)
 * </pre>
 */
public class ImuTopic implements ImuInput {
    // Not in a coprocessor's own table: the robot sends its IMU's readings once, for all of them
    public static final String DEFAULT_NAME = "/photonvision/vio/imu";
    static final int SAMPLE_BYTES = 44;
    static final int VERSION = 1;

    private final String name;
    private final RawSubscriber subscriber;
    private final LongSupplier timeSyncOffsetMicros;
    private final ClockOffset arrivalOffset = new ClockOffset();

    /**
     * @param timeSyncOffsetMicros the robot's clock less ours, or Long.MIN_VALUE while not known
     */
    public ImuTopic(NetworkTableInstance nt, String name, LongSupplier timeSyncOffsetMicros) {
        this.name = name;
        this.timeSyncOffsetMicros = timeSyncOffsetMicros;
        subscriber =
                nt.getRawTopic(name)
                        .subscribe(
                                "raw",
                                new byte[0],
                                PubSubOption.sendAll(true),
                                PubSubOption.keepDuplicates(true),
                                PubSubOption.pollStorage(1000),
                                PubSubOption.periodic(0.005));
    }

    @Override
    public Batch poll() {
        var queue = subscriber.readQueue();
        int count = 0;
        for (var v : queue) count += v.value.length / SAMPLE_BYTES;
        var times = new long[count];
        var values = new double[6 * count];
        int n = 0;
        int unusable = 0;
        long sync = timeSyncOffsetMicros.getAsLong();
        for (var v : queue) {
            var buf = ByteBuffer.wrap(v.value).order(ByteOrder.LITTLE_ENDIAN);
            if (v.value.length % SAMPLE_BYTES != 0) unusable++;
            // Of several readings in one value, only the newest was sent right away
            int newest = v.value.length / SAMPLE_BYTES - 1;
            if (newest >= 0) {
                arrivalOffset.add(buf.getLong(newest * SAMPLE_BYTES + 4), v.timestamp);
            }
            long offset = sync != Long.MIN_VALUE ? sync : -arrivalOffset.get();
            for (int i = 0; i <= newest; i++) {
                int at = i * SAMPLE_BYTES;
                int flags = buf.get(at + 1);
                if (buf.get(at) != VERSION || (flags & 3) != 3) {
                    unusable++;
                    continue;
                }
                times[n] = (buf.getLong(at + 4) - offset) * 1000;
                for (int k = 0; k < 6; k++) values[6 * n + k] = buf.getFloat(at + 12 + 4 * k);
                n++;
            }
        }
        if (n < count) {
            times = Arrays.copyOf(times, n);
            values = Arrays.copyOf(values, 6 * n);
        }
        return new Batch(times, values, unusable);
    }

    @Override
    public String nothingComes(boolean unusable) {
        return unusable
                ? "The values on " + name + " are not IMU readings VIO can use."
                : "No IMU readings on " + name + ".";
    }

    @Override
    public void close() {
        subscriber.close();
    }

    /** One reading in the wire format. */
    public static byte[] encode(int sequence, long timestampMicros, double[] gyroAccel, double yaw) {
        var buf = ByteBuffer.allocate(SAMPLE_BYTES).order(ByteOrder.LITTLE_ENDIAN);
        buf.put((byte) VERSION).put((byte) 7).putShort((short) sequence).putLong(timestampMicros);
        for (int k = 0; k < 6; k++) buf.putFloat((float) gyroAccel[k]);
        buf.putFloat((float) yaw).putInt(0);
        return buf.array();
    }

    /**
     * Our clock less the sender's, from when readings arrive: the least seen over the last ten
     * seconds, so it includes the shortest trip time (vio-core's ClockOffsetEstimator). Used while
     * there is no time synchronization; the filter learns what is left of it.
     */
    static class ClockOffset {
        private static final long WINDOW_MICROS = 10_000_000;
        private final ArrayDeque<long[]> pairs = new ArrayDeque<>(); // local time, difference

        void add(long remoteMicros, long localMicros) {
            long d = localMicros - remoteMicros;
            while (!pairs.isEmpty() && pairs.peekLast()[1] >= d) pairs.pollLast();
            pairs.addLast(new long[] {localMicros, d});
            while (pairs.peekFirst()[0] < localMicros - WINDOW_MICROS) pairs.pollFirst();
        }

        long get() {
            return pairs.isEmpty() ? 0 : pairs.peekFirst()[1];
        }
    }
}
