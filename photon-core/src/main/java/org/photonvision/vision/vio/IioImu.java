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

import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.regex.Pattern;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;
import org.photonvision.common.util.math.MathUtils;

/**
 * An IMU wired to this computer (I2C or SPI) that Linux has an Industrial I/O driver for: BMI088,
 * BMI160, BMI270, ICM-426xx, LSM6DSx, MPU-6050 and others. The kernel stamps each reading, so the
 * vision code's load doesn't blur their times. Needs write access to sysfs, as root has.
 *
 * <p>Some drivers show the gyro and the accelerometer as two devices; the accelerations are then
 * interpolated to the gyro's times. Axes are the chip's own: the IMU's pose in the settings takes
 * care of how it is mounted.
 */
class IioImu implements ImuInput {
    private static final Logger logger = new Logger(IioImu.class, LogGroup.VisionModule);

    private static final Path SYSFS = Path.of("/sys/bus/iio/devices"), DEV = Path.of("/dev");

    /** Fast enough for a robot's motion; more only costs CPU time. */
    private static final double RATE_HZ = 200;

    private static final int BUFFER_SCANS = 256;
    private static final int MAX_WAITING = 2000;
    private static final String GYRO = "in_anglvel_", ACCEL = "in_accel_", TIMESTAMP = "in_timestamp";
    private static final long SEARCH_INTERVAL_NANOS = 2_000_000_000L;

    /** Where a device's buffer can be read: the same one twice, if it has both sensors. */
    record Devices(Path gyro, Path accel) {}

    private final Path sysfs, dev;
    private final List<Reader> readers = new ArrayList<>();
    private volatile boolean stopped = true; // no device is being read
    private long lastSearch = System.nanoTime() - SEARCH_INTERVAL_NANOS;
    private volatile String problem = "";

    // From the readers' threads: the time on the images' clock and the values
    private final ArrayDeque<Sample> received = new ArrayDeque<>();

    private record Sample(long nanos, double[] v) {}

    IioImu() {
        this(SYSFS, DEV);
    }

    IioImu(Path sysfs, Path dev) {
        this.sysfs = sysfs;
        this.dev = dev;
    }

    @Override
    public Batch poll() {
        long now = System.nanoTime();
        if (stopped && now - lastSearch >= SEARCH_INTERVAL_NANOS) {
            lastSearch = now;
            open();
        }
        synchronized (received) {
            int n = received.size();
            var times = new long[n];
            var values = new double[6 * n];
            for (int i = 0; i < n; i++) {
                var sample = received.poll();
                times[i] = sample.nanos;
                System.arraycopy(sample.v, 0, values, 6 * i, 6);
            }
            return new Batch(times, values, 0);
        }
    }

    @Override
    public String nothingComes(boolean unusable) {
        return stopped ? problem : "The IMU connected to this device sends no readings.";
    }

    private void open() {
        closeReaders();
        var devices = find(sysfs);
        if (devices == null) {
            problem =
                    "No IMU was found on this device. It needs a gyro and accelerometer that Linux has an"
                            + " Industrial I/O driver for.";
            return;
        }
        // The kernel's monotonic clock is System.nanoTime's; images are stamped with WPILib's
        long toImageClock = MathUtils.wpiNanoTime() - System.nanoTime();
        try {
            if (devices.gyro.equals(devices.accel)) {
                readers.add(
                        new Reader(devices.gyro, List.of(GYRO, ACCEL), (t, v) -> receive(t + toImageClock, v)));
            } else {
                var merger = new Merger((t, v) -> receive(t + toImageClock, v));
                readers.add(new Reader(devices.gyro, List.of(GYRO), merger::addGyro));
                readers.add(new Reader(devices.accel, List.of(ACCEL), merger::addAccel));
            }
            stopped = false;
            for (Reader r : readers) r.start();
            logger.info("Reading the IMU " + name(devices.gyro));
        } catch (IOException | RuntimeException e) {
            stopped = true;
            closeReaders();
            String now = "The IMU connected to this device cannot be read (" + e + ").";
            if (!now.equals(problem)) logger.error("Can't read the IMU " + devices.gyro, e);
            problem = now;
        }
    }

    private void receive(long nanos, double[] v) {
        synchronized (received) {
            if (received.size() >= MAX_WAITING) received.poll();
            received.add(new Sample(nanos, v));
        }
    }

    private void closeReaders() {
        readers.forEach(Reader::close);
        readers.clear();
    }

    @Override
    public void close() {
        closeReaders();
    }

    /** The first IMU Linux knows, or null. */
    static Devices find(Path sysfs) {
        if (!Files.isDirectory(sysfs)) return null;
        List<Path> devices;
        try (var all = Files.list(sysfs)) {
            devices =
                    all.filter(p -> p.getFileName().toString().matches("iio.device\\d+")).sorted().toList();
        } catch (IOException e) {
            logger.error("Can't list the IIO devices", e);
            return null;
        }
        var gyros = devices.stream().filter(d -> hasAxes(d, GYRO)).toList();
        var accels = devices.stream().filter(d -> hasAxes(d, ACCEL)).toList();
        for (Path g : gyros) if (accels.contains(g)) return new Devices(g, g);
        if (gyros.isEmpty() || accels.isEmpty()) return null;
        return new Devices(gyros.get(0), accels.get(0));
    }

    private static boolean hasAxes(Path device, String kind) {
        for (String axis : new String[] {"x", "y", "z"}) {
            if (!Files.exists(device.resolve("scan_elements/" + kind + axis + "_en"))) return false;
        }
        return Files.exists(device.resolve("scan_elements/" + TIMESTAMP + "_en"));
    }

    private static String read(Path file) throws IOException {
        return Files.readString(file).strip();
    }

    private static String name(Path device) throws IOException {
        Path file = device.resolve("name");
        return Files.exists(file) ? read(file) : device.getFileName().toString();
    }

    private interface Sink {
        void accept(long nanos, double[] values);
    }

    /** One value in a scan, as the kernel describes it, e.g. {@code le:s16/16>>0}. */
    record Channel(boolean bigEndian, boolean signed, int bits, int bytes, int shift, int offset) {
        private static final Pattern TYPE = Pattern.compile("([bl])e:([su])(\\d+)/(\\d+)(?:>>(\\d+))?");

        static Channel parse(String type, int offset) throws IOException {
            var m = TYPE.matcher(type);
            if (!m.matches()) throw new IOException("Unknown IIO type " + type);
            return new Channel(
                    m.group(1).equals("b"),
                    m.group(2).equals("s"),
                    Integer.parseInt(m.group(3)),
                    Integer.parseInt(m.group(4)) / 8,
                    m.group(5) == null ? 0 : Integer.parseInt(m.group(5)),
                    offset);
        }

        long value(ByteBuffer scan, int start) {
            scan.order(bigEndian ? ByteOrder.BIG_ENDIAN : ByteOrder.LITTLE_ENDIAN);
            int at = start + offset;
            long raw =
                    switch (bytes) {
                        case 1 -> scan.get(at);
                        case 2 -> scan.getShort(at);
                        case 4 -> scan.getInt(at);
                        default -> scan.getLong(at);
                    };
            raw >>= shift;
            if (bits == 64) return raw;
            int unused = 64 - bits;
            return signed ? raw << unused >> unused : raw << unused >>> unused;
        }
    }

    /** Reads one device's buffer. */
    private class Reader {
        private final Path device;
        private final Sink sink;
        private final List<Channel> channels = new ArrayList<>(); // values, then the time
        private final double[] scales, offsets;
        private int scanBytes;
        private volatile boolean closed;

        Reader(Path device, List<String> kinds, Sink sink) throws IOException {
            this.device = device;
            this.sink = sink;
            scales = new double[3 * kinds.size()];
            offsets = new double[scales.length];

            write("buffer/enable", "0");
            write("current_timestamp_clock", "monotonic");
            var wanted = new ArrayList<String>();
            for (String kind : kinds) {
                setRate(kind);
                for (String axis : new String[] {"x", "y", "z"}) {
                    int i = wanted.size();
                    wanted.add(kind + axis);
                    scales[i] = number(kind, axis, "scale", 1);
                    offsets[i] = number(kind, axis, "offset", 0);
                }
            }
            wanted.add(TIMESTAMP);
            layOut(wanted);
            setTrigger();
            write("buffer/length", String.valueOf(BUFFER_SCANS));
        }

        private void write(String file, String value) throws IOException {
            Files.writeString(device.resolve(file), value);
        }

        private double number(String kind, String axis, String what, double otherwise)
                throws IOException {
            // An axis may have its own
            for (String prefix : new String[] {kind + axis + "_", kind}) {
                Path file = device.resolve(prefix + what);
                if (Files.exists(file)) return Double.parseDouble(read(file));
            }
            return otherwise;
        }

        private void setRate(String kind) throws IOException {
            for (String prefix : new String[] {kind, ""}) {
                Path file = device.resolve(prefix + "sampling_frequency");
                if (!Files.exists(file)) continue;
                Path available = device.resolve(prefix + "sampling_frequency_available");
                double rate = RATE_HZ;
                String choice = String.valueOf((int) RATE_HZ);
                // A range in brackets takes any rate
                if (Files.exists(available) && !read(available).startsWith("[")) {
                    choice =
                            Arrays.stream(read(available).split("\\s+"))
                                    .min(
                                            Comparator.comparingDouble(
                                                    s -> {
                                                        double v = Double.parseDouble(s);
                                                        // The slowest that is fast enough, otherwise the fastest
                                                        return v >= 0.99 * rate ? v : 1e6 - v;
                                                    }))
                                    .orElse(choice);
                }
                Files.writeString(file, choice);
                return;
            }
        }

        /** Turns on the wanted channels only, and finds where they are in a scan. */
        private void layOut(List<String> wanted) throws IOException {
            Path elements = device.resolve("scan_elements");
            List<Path> switches;
            try (var files = Files.list(elements)) {
                switches = files.filter(f -> f.getFileName().toString().endsWith("_en")).toList();
            }
            for (Path s : switches) {
                String name = s.getFileName().toString().replaceFirst("_en$", "");
                Files.writeString(s, wanted.contains(name) ? "1" : "0");
            }
            record Element(String name, int index, String type) {}
            var order = new ArrayList<Element>();
            for (String name : wanted) {
                order.add(
                        new Element(
                                name,
                                Integer.parseInt(read(elements.resolve(name + "_index"))),
                                read(elements.resolve(name + "_type"))));
            }
            order.sort(Comparator.comparingInt(Element::index));
            // Each value is aligned to its own size, the scan to the largest
            var found = new Channel[wanted.size()];
            int at = 0, largest = 1;
            for (Element e : order) {
                int bytes = Channel.parse(e.type(), 0).bytes();
                at = (at + bytes - 1) / bytes * bytes;
                found[wanted.indexOf(e.name())] = Channel.parse(e.type(), at);
                at += bytes;
                largest = Math.max(largest, bytes);
            }
            scanBytes = (at + largest - 1) / largest * largest;
            channels.addAll(List.of(found));
        }

        /** Without a FIFO, a chip needs a trigger: its own data-ready one, if none is set. */
        private void setTrigger() throws IOException {
            Path current = device.resolve("trigger/current_trigger");
            if (!Files.exists(current) || !read(current).isEmpty()) return;
            String number = device.getFileName().toString().replaceAll("\\D", "");
            try (var all = Files.list(sysfs)) {
                for (Path t :
                        all.filter(p -> p.getFileName().toString().startsWith("trigger")).sorted().toList()) {
                    if (Files.exists(t.resolve("name"))
                            && read(t.resolve("name")).endsWith("-dev" + number)) {
                        Files.writeString(current, read(t.resolve("name")));
                        return;
                    }
                }
            }
        }

        void start() throws IOException {
            write("buffer/enable", "1");
            var in = Files.newInputStream(dev.resolve(device.getFileName().toString()));
            var thread = new Thread(() -> run(in), "IMU " + name(device));
            thread.setDaemon(true);
            thread.start();
        }

        private void run(InputStream in) {
            byte[] bytes = new byte[scanBytes * BUFFER_SCANS];
            var scans = ByteBuffer.wrap(bytes);
            int have = 0;
            try (in) {
                while (!closed) {
                    int n = in.read(bytes, have, bytes.length - have);
                    if (n < 0) break;
                    have += n;
                    int start = 0;
                    for (; start + scanBytes <= have; start += scanBytes) deliver(scans, start);
                    System.arraycopy(bytes, start, bytes, 0, have - start);
                    have -= start;
                }
                if (!closed) logger.error("The IMU stopped");
            } catch (IOException | RuntimeException e) {
                if (!closed) logger.error("Can't read the IMU anymore", e);
            }
            // Look for it again: it may come back
            if (!closed) {
                problem = "The IMU connected to this device stopped.";
                stopped = true;
            }
        }

        private void deliver(ByteBuffer scans, int start) {
            double[] v = new double[scales.length];
            for (int i = 0; i < v.length; i++) {
                v[i] = (channels.get(i).value(scans, start) + offsets[i]) * scales[i];
            }
            sink.accept(channels.get(v.length).value(scans, start), v);
        }

        void close() {
            closed = true;
            try {
                write("buffer/enable", "0"); // which also ends a waiting read
            } catch (IOException e) {
                logger.warn("Can't stop the IMU: " + e.getMessage());
            }
        }
    }

    /** Joins the readings of a gyro and an accelerometer that run by clocks of their own. */
    static class Merger {
        private final Sink sink;
        private final ArrayDeque<Sample> gyro = new ArrayDeque<>(), accel = new ArrayDeque<>();

        Merger(Sink sink) {
            this.sink = sink;
        }

        synchronized void addGyro(long nanos, double[] v) {
            gyro.addLast(new Sample(nanos, v));
            if (gyro.size() > MAX_WAITING) gyro.pollFirst();
            merge();
        }

        synchronized void addAccel(long nanos, double[] v) {
            accel.addLast(new Sample(nanos, v));
            if (accel.size() > MAX_WAITING) accel.pollFirst();
            merge();
        }

        private void merge() {
            while (!gyro.isEmpty() && !accel.isEmpty()) {
                Sample g = gyro.peekFirst();
                if (accel.peekLast().nanos() < g.nanos()) return; // not known yet
                Sample a = null;
                while (accel.peekFirst().nanos() < g.nanos()) a = accel.pollFirst();
                Sample b = accel.peekFirst();
                gyro.pollFirst();
                if (a == null) {
                    if (b.nanos() != g.nanos()) continue; // before the first acceleration
                    a = b;
                } else {
                    accel.addFirst(a); // the next one may need it too
                }
                long span = b.nanos() - a.nanos();
                double f = span <= 0 ? 0 : (g.nanos() - a.nanos()) / (double) span;
                double[] v = Arrays.copyOf(g.v(), 6);
                for (int i = 0; i < 3; i++) v[3 + i] = a.v()[i] + f * (b.v()[i] - a.v()[i]);
                sink.accept(g.nanos(), v);
            }
        }
    }
}
