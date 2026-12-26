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

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.util.math.MathUtils;

/** The driver against files laid out as the kernel's. */
public class IioImuTest {
    @TempDir Path root;

    @BeforeAll
    public static void load() {
        LoadJNI.loadLibraries();
    }

    // ':' isn't allowed in file names on Windows
    private Path device(int n, String name, String... kinds) throws Exception {
        Path d = Files.createDirectories(root.resolve("sys/iio_device" + n));
        Files.createDirectories(d.resolve("scan_elements"));
        Files.createDirectories(d.resolve("buffer"));
        Files.createDirectories(d.resolve("trigger"));
        put(d, "name", name);
        put(d, "buffer/enable", "0");
        put(d, "buffer/length", "2");
        put(d, "current_timestamp_clock", "realtime");
        int index = 0;
        for (String kind : kinds) {
            for (String axis : List.of("x", "y", "z")) {
                String e = "scan_elements/in_" + kind + "_" + axis;
                put(d, e + "_en", "0");
                put(d, e + "_index", String.valueOf(index++));
                put(d, e + "_type", "le:s16/16>>0");
            }
        }
        put(d, "scan_elements/in_temp_en", "1");
        put(d, "scan_elements/in_timestamp_en", "0");
        put(d, "scan_elements/in_timestamp_index", String.valueOf(index));
        put(d, "scan_elements/in_timestamp_type", "le:s64/64>>0");
        return d;
    }

    private static void put(Path device, String file, String value) throws Exception {
        Files.writeString(device.resolve(file), value + "\n");
    }

    private static String get(Path device, String file) throws Exception {
        return Files.readString(device.resolve(file)).strip();
    }

    private void data(int n, ByteBuffer scans) throws Exception {
        Files.createDirectories(root.resolve("dev"));
        Files.write(root.resolve("dev/iio_device" + n), scans.array());
    }

    private record Reading(long nanos, double[] v) {}

    private static List<Reading> readings(IioImu imu, int count) throws Exception {
        var out = new ArrayList<Reading>();
        for (int tries = 0; tries < 500 && out.size() < count; tries++) {
            var batch = imu.poll();
            for (int i = 0; i < batch.timesNanos().length; i++) {
                out.add(
                        new Reading(
                                batch.timesNanos()[i], Arrays.copyOfRange(batch.values(), 6 * i, 6 * i + 6)));
            }
            Thread.sleep(10);
        }
        assertEquals(count, out.size());
        return out;
    }

    private static ByteBuffer buffer(int bytes) {
        return ByteBuffer.allocate(bytes).order(ByteOrder.LITTLE_ENDIAN);
    }

    @Test
    public void readsACombinedDevice() throws Exception {
        Path d = device(0, "bmi160", "anglvel", "accel");
        put(d, "in_anglvel_scale", "0.001");
        put(d, "in_accel_scale", "0.01");
        put(d, "in_accel_z_offset", "5");
        put(d, "sampling_frequency", "100");
        put(d, "sampling_frequency_available", "25 100 200.000000 400 1600");
        put(d, "trigger/current_trigger", "");
        Path trigger = Files.createDirectories(root.resolve("sys/trigger3"));
        put(trigger, "name", "bmi160-dev0");

        long now = System.nanoTime();
        var scans = buffer(24 * 2); // six 2-byte values, padding to 16, the time
        for (int i = 0; i < 2; i++) {
            for (int v : new int[] {100, -200, 300, -1, 2, 976 + i}) scans.putShort((short) v);
            scans.putInt(0).putLong(now + i * 5_000_000L);
        }
        data(0, scans);

        try (var imu = new IioImu(root.resolve("sys"), root.resolve("dev"))) {
            var got = readings(imu, 2);
            assertArrayEquals(new double[] {0.1, -0.2, 0.3, -0.01, 0.02, 9.81}, got.get(0).v(), 1e-12);
            assertEquals(9.82, got.get(1).v()[5], 1e-12);
            assertEquals(5_000_000, got.get(1).nanos() - got.get(0).nanos());
            // In the images' clock
            assertEquals(MathUtils.wpiNanoTime() / 1e9, got.get(0).nanos() / 1e9, 5);
            assertEquals("1", get(d, "buffer/enable"));
            assertEquals("200.000000", get(d, "sampling_frequency"));
            assertEquals("monotonic", get(d, "current_timestamp_clock"));
            assertEquals("bmi160-dev0", get(d, "trigger/current_trigger"));
            assertEquals("0", get(d, "scan_elements/in_temp_en"));
            assertEquals("1", get(d, "scan_elements/in_accel_y_en"));
        }
        assertEquals("0", get(d, "buffer/enable"));
    }

    @Test
    public void joinsSeparateDevices() throws Exception {
        device(0, "icm42605-gyro", "anglvel");
        device(1, "icm42605-accel", "accel");
        var gyro = buffer(16 * 4);
        for (int i = 0; i < 4; i++) {
            for (int v : new int[] {i, 0, 0, 0}) gyro.putShort((short) v);
            gyro.putLong(1_000_000L * i);
        }
        var accel = buffer(16 * 2);
        for (int i = 0; i < 2; i++) {
            for (int v : new int[] {20 * i, 0, 10, 0}) accel.putShort((short) v);
            accel.putLong(500_000L + 2_000_000L * i);
        }
        data(0, gyro);
        data(1, accel);
        try (var imu = new IioImu(root.resolve("sys"), root.resolve("dev"))) {
            // Accelerations at 0.5 and 2.5 ms: gyro readings at 0 and 3 ms have none around them
            var got = readings(imu, 2);
            assertArrayEquals(new double[] {1, 0, 0, 5, 0, 10}, got.get(0).v(), 1e-9);
            assertArrayEquals(new double[] {2, 0, 0, 15, 0, 10}, got.get(1).v(), 1e-9);
            Thread.sleep(100);
            assertEquals(0, imu.poll().timesNanos().length);
        }
    }

    @Test
    public void saysWhatIsWrong() throws Exception {
        try (var imu = new IioImu(root.resolve("sys"), root.resolve("dev"))) {
            assertEquals(0, imu.poll().timesNanos().length);
            assertTrue(imu.nothingComes(false).contains("No IMU was found"));
        }
        device(0, "bmi160", "anglvel", "accel"); // which cannot be opened
        try (var imu = new IioImu(root.resolve("sys"), root.resolve("dev"))) {
            imu.poll();
            assertTrue(imu.nothingComes(false).contains("cannot be read"));
        }
        data(0, buffer(0)); // ends at once, as when the device goes away
        try (var imu = new IioImu(root.resolve("sys"), root.resolve("dev"))) {
            imu.poll();
            for (int i = 0; i < 100 && !imu.nothingComes(false).contains("stopped"); i++)
                Thread.sleep(20);
            assertTrue(imu.nothingComes(false).contains("stopped"), imu.nothingComes(false));
        }
    }

    @Test
    public void decodesChannelTypes() throws Exception {
        var scan = ByteBuffer.wrap(new byte[] {(byte) 0xFF, (byte) 0xF0, 0x7F, (byte) 0xF0});
        // Twelve bits, left aligned
        assertEquals(-1, IioImu.Channel.parse("be:s12/16>>4", 0).value(scan, 0));
        assertEquals(4095, IioImu.Channel.parse("be:u12/16>>4", 0).value(scan, 0));
        assertEquals(2047, IioImu.Channel.parse("be:s12/16>>4", 2).value(scan, 0));
    }

    @Test
    public void needsBothSensors() throws Exception {
        assertNull(IioImu.find(root.resolve("sys")));
        device(0, "adxl345", "accel");
        assertNull(IioImu.find(root.resolve("sys")));
    }
}
