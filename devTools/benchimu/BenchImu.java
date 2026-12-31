import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.util.WPIUtilJNI;
import java.io.ByteArrayOutputStream;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Random;
import org.photonvision.common.LoadJNI;
import org.photonvision.vision.vio.ImuTopic;

/**
 * Stands in for the robot on a bench: this computer runs the NetworkTables server and the time
 * synchronization, and sends IMU readings as robot code would. See README.md.
 *
 * <pre>
 *   java -cp that-otter-nav-winx64.jar BenchImu.java still [--up x|y|z|-x|-y|-z] [--rate 200]
 *   java -cp that-otter-nav-winx64.jar BenchImu.java recording DIR
 * </pre>
 */
public class BenchImu {
    static final double G = 9.80665;

    // Noise of a still IMU: a plausible size, not a model of any device
    static final double GYRO_SIGMA = 0.002; // rad/s per reading
    static final double ACCEL_SIGMA = 0.03; // m/s^2 per reading

    static NetworkTableInstance nt;

    public static void main(String[] args) throws Exception {
        if (args.length == 0
                || !(args[0].equals("still") || args[0].equals("recording") && args.length > 1)) {
            System.err.println("usage: BenchImu still [--up x|y|z|-x|-y|-z] [--rate HZ] | recording DIR");
            System.exit(2);
        }
        if (!LoadJNI.loadLibraries())
            throw new IllegalStateException("the native libraries did not load");
        nt = NetworkTableInstance.getDefault();
        nt.startServer("");
        var sync = new Thread(BenchImu::answerTimeSync, "time sync");
        sync.setDaemon(true);
        sync.start();
        var status = new Thread(BenchImu::report, "status");
        status.setDaemon(true);
        status.start();
        System.out.println(
                "NetworkTables server running. In PhotonVision, enter this computer's address as the team number.");
        if (args[0].equals("still")) still(args);
        else recording(Path.of(args[1]));
    }

    /** The roboRIO's side of PhotonVision's time synchronization (UDP port 5810). */
    static void answerTimeSync() {
        try (var socket = new DatagramSocket(5810)) {
            var in = new byte[64];
            while (true) {
                var p = new DatagramPacket(in, in.length);
                socket.receive(p);
                var ping = ByteBuffer.wrap(in).order(ByteOrder.LITTLE_ENDIAN);
                if (p.getLength() < 10 || ping.get(0) != 1 || ping.get(1) != 1) continue;
                var pong = ByteBuffer.allocate(18).order(ByteOrder.LITTLE_ENDIAN);
                pong.put((byte) 1).put((byte) 2).putLong(ping.getLong(2)).putLong(WPIUtilJNI.now());
                socket.send(new DatagramPacket(pong.array(), 18, p.getSocketAddress()));
            }
        } catch (Exception e) {
            System.err.println(
                    "Time synchronization stopped (is robot code or a simulation running?): " + e);
            System.exit(1);
        }
    }

    static volatile long sent = 0;

    /** The table of the coprocessor's VIO, which has its hostname. Waits until it is there. */
    static String feed(String topic) throws InterruptedException {
        while (true) {
            for (var t : nt.getTopics("/photonvision/vio/")) {
                if (t.getName().matches("/photonvision/vio/[^/]+/" + topic) && t.exists()) {
                    return t.getName().substring(0, t.getName().length() - topic.length());
                }
            }
            Thread.sleep(200);
        }
    }

    static void report() {
        String feed;
        try {
            System.out.println("Waiting for a coprocessor with VIO on");
            feed = feed("status");
            System.out.println("VIO is under " + feed);
        } catch (InterruptedException e) {
            return;
        }
        var state = nt.getStringTopic(feed + "status").subscribe("");
        var pose =
                nt.getTopic(feed + "pose")
                        .genericSubscribe(PubSubOption.sendAll(true), PubSubOption.pollStorage(1000));
        long lastSent = 0;
        try {
            while (true) {
                Thread.sleep(2000);
                boolean connected = nt.getConnections().length > 0;
                int poses = pose.readQueue().length;
                long n = sent;
                System.out.printf(
                        "%s | IMU %d/s | VIO %s, %.1f poses/s%n",
                        connected ? "connected" : "waiting for PhotonVision",
                        (n - lastSent) / 2,
                        state.get().isEmpty() ? "-" : state.get(),
                        connected ? poses / 2.0 : 0);
                lastSent = n;
            }
        } catch (InterruptedException e) {
            // Ending
        }
    }

    /** Sends readings as PhotonVio does: right away, all of them. */
    static class Sender {
        final edu.wpi.first.networktables.RawPublisher topic =
                nt.getRawTopic(ImuTopic.DEFAULT_NAME)
                        .publish("raw", PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
        final ByteArrayOutputStream batch = new ByteArrayOutputStream();
        int sequence = 0;

        void add(long micros, double[] gyroAccel) {
            batch.writeBytes(ImuTopic.encode(sequence++, micros, gyroAccel, 0));
            sent++;
        }

        void send() {
            if (batch.size() == 0) return;
            topic.set(batch.toByteArray());
            batch.reset();
            nt.flush();
        }
    }

    static void still(String[] args) throws InterruptedException {
        String up = "z";
        double rate = 200;
        for (int i = 1; i + 1 < args.length; i += 2) {
            switch (args[i]) {
                case "--up" -> up = args[i + 1];
                case "--rate" -> rate = Double.parseDouble(args[i + 1]);
                default -> throw new IllegalArgumentException(args[i]);
            }
        }
        int axis = "xyz".indexOf(up.charAt(up.length() - 1));
        if (axis < 0 || !up.matches("-?[xyz]") || !(rate >= 50 && rate <= 1000))
            throw new IllegalArgumentException("--up x|y|z|-x|-y|-z, --rate 50 to 1000");
        var random = new Random(1);
        var sender = new Sender();
        double period = 1e6 / rate;
        long start = WPIUtilJNI.now();
        for (long i = 0; ; i++) {
            long at = start + Math.round(i * period);
            while (WPIUtilJNI.now() < at) {
                sender.send();
                Thread.sleep(1);
            }
            var v = new double[6];
            for (int k = 0; k < 3; k++) {
                v[k] = random.nextGaussian() * GYRO_SIGMA;
                v[3 + k] = random.nextGaussian() * ACCEL_SIGMA;
            }
            v[3 + axis] += up.startsWith("-") ? -G : G;
            sender.add(at, v);
        }
    }

    /**
     * The IMU of a recording that PhotonVision plays with --vio-dataset DIR --vio-imu-from-network.
     */
    static void recording(Path dir) throws Exception {
        var csv = dir.resolve("imu0/data.csv");
        if (!Files.exists(csv)) csv = dir.resolve("mav0/imu0/data.csv");
        var times = new ArrayList<Long>();
        var values = new ArrayList<double[]>();
        for (var line : Files.readAllLines(csv)) {
            if (line.isBlank() || line.startsWith("#")) continue;
            var parts = line.split(",");
            times.add(Long.parseLong(parts[0].strip()));
            var v = new double[6];
            for (int i = 0; i < 6; i++) v[i] = Double.parseDouble(parts[i + 1]);
            values.add(v);
        }
        System.out.println(times.size() + " IMU readings from " + csv);
        var timeline =
                nt.getIntegerArrayTopic(feed("playbackTimeline") + "playbackTimeline")
                        .subscribe(new long[0]);
        var sender = new Sender();
        long last = Long.MIN_VALUE; // what was sent up to, on the robot's clock
        while (true) {
            Thread.sleep(3);
            long[] t = timeline.get();
            if (t.length != 3 || nt.getConnections().length == 0) continue;
            long now = WPIUtilJNI.now();
            // After a gap (a restart of PhotonVision, say), go on from now
            if (last < now - 1_000_000 || last > now) last = now;
            long lap = Math.floorDiv(now - t[1], t[2]);
            // Two laps, for readings around the start of one
            for (long l = lap - 1; l <= lap; l++) {
                if (l < 0) continue;
                long origin = t[1] + l * t[2];
                int i = java.util.Collections.binarySearch(times, t[0] + (last - origin) * 1000 + 999);
                for (i = i < 0 ? -i - 1 : i + 1; i < times.size(); i++) {
                    long at = origin + (times.get(i) - t[0]) / 1000;
                    if (at > now) break;
                    if (at > last) sender.add(at, values.get(i));
                }
            }
            last = now;
            sender.send();
        }
    }
}
