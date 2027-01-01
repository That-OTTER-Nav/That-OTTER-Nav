/*
 * MIT License
 *
 * Copyright (c) PhotonVision
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package org.photonvision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.numbers.N4;
import edu.wpi.first.math.numbers.N6;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawPublisher;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.StructSubscriber;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.photonvision.timesync.TimeSyncSingleton;

/**
 * Visual-inertial odometry running in PhotonVision: sends it the robot's IMU readings and receives
 * its estimates. Set it up on the VIO page of the web UI.
 *
 * <p>With VIO on several coprocessors, create one for each, by its hostname. Send the IMU's
 * readings through only one of them: all coprocessors get them.
 */
public class PhotonVio implements AutoCloseable {
    /** The hostname of a coprocessor that was not renamed. */
    public static final String kDefaultHostname = "thatotternav";

    /** The topic PhotonVision reads IMU readings from, unless changed on the VIO page. */
    public static final String kDefaultImuTopic = "/photonvision/vio/imu";

    private static final int IMU_READING_BYTES = 44;
    private static final byte IMU_WIRE_VERSION = 1;
    private static final byte HAS_GYRO_AND_ACCEL = 3;

    private static final int QUEUE_LENGTH = 20;

    // The parts of an estimate are sent with the same timestamp, but each is converted to the
    // robot's clock by itself. Estimates are at least several milliseconds apart.
    private static final long SAME_TIME_MICROS = 1000;

    /** What VIO is doing. */
    public enum VioStatus {
        /** PhotonVision is not connected, or VIO has not been switched on since it started. */
        UNAVAILABLE(""),
        /** Switched off, or calibrating. */
        OFF("off"),
        /** Switched on, no camera images used yet. */
        STARTING("starting"),
        /** No usable IMU readings yet. */
        WAITING_FOR_IMU("waitingForImu"),
        /**
         * AprilTags are on, none has been seen yet and setFieldPose was not used, so the position on
         * the field is unknown.
         */
        WAITING_FOR_TAG("waitingForTag"),
        /** Giving estimates. */
        RUNNING("running"),
        /** Something is wrong. The VIO page says what. */
        ERROR("error");

        private final String name;

        VioStatus(String name) {
            this.name = name;
        }

        private static VioStatus of(String name) {
            for (var s : values()) {
                if (s.name.equals(name)) return s;
            }
            return UNAVAILABLE;
        }
    }

    /**
     * One reading of the IMU's gyro and accelerometer, in the IMU's own axes: not turned into the
     * robot's or the field's.
     *
     * @param timestampSeconds When it was measured, on the clock of {@link
     *     edu.wpi.first.wpilibj.Timer#getFPGATimestamp()}. The time the IMU gives for the reading is
     *     better than the time it was read, but must first be converted to this clock.
     * @param gyroX The angular rate about x, in radians per second
     * @param gyroY The angular rate about y, in radians per second
     * @param gyroZ The angular rate about z, in radians per second
     * @param accelX The acceleration along x, in meters per second squared. Includes gravity: when
     *     still, the axis pointing up reads +9.8.
     * @param accelY The acceleration along y, in meters per second squared
     * @param accelZ The acceleration along z, in meters per second squared
     */
    public record ImuReading(
            double timestampSeconds,
            double gyroX,
            double gyroY,
            double gyroZ,
            double accelX,
            double accelY,
            double accelZ) {}

    /**
     * One estimate of where the robot is.
     *
     * @param estimatedPose The robot's pose: on the field if onField, else relative to where VIO
     *     started
     * @param timestampSeconds When the images were taken, on the clock WPILib's pose estimators use
     * @param stdDevs Standard deviations of x (meters), y (meters) and heading (radians), as WPILib's
     *     pose estimators take them
     * @param stdDevs3d For robot code that uses the whole pose: standard deviations of x, y and z
     *     (meters), roll, pitch and yaw (radians). Roll and pitch are about the robot's forward and
     *     left directions, taken level.
     * @param velocity The robot's velocity in the pose's frame, in meters per second
     * @param onField Whether the pose is on the field: true once an AprilTag was seen or a pose from
     *     setFieldPose was applied. Never give a pose to a field-relative pose estimator when this is
     *     false.
     */
    public record VioEstimate(
            Pose3d estimatedPose,
            double timestampSeconds,
            Matrix<N3, N1> stdDevs,
            Matrix<N6, N1> stdDevs3d,
            Translation3d velocity,
            boolean onField) {
        /**
         * The standard deviations as WPILib's 3D pose estimators take them, such as {@link
         * edu.wpi.first.math.estimator.SwerveDrivePoseEstimator3d}.
         *
         * @return x, y and z (meters), and one angle (radians) for roll, pitch and yaw: the largest of
         *     the three
         */
        public Matrix<N4, N1> poseEstimator3dStdDevs() {
            return VecBuilder.fill(
                    stdDevs3d.get(0, 0),
                    stdDevs3d.get(1, 0),
                    stdDevs3d.get(2, 0),
                    Math.max(stdDevs3d.get(3, 0), Math.max(stdDevs3d.get(4, 0), stdDevs3d.get(5, 0))));
        }
    }

    private record Timed<T>(long timestamp, T value) {}

    private final NetworkTableInstance instance;
    private final RawPublisher imuPublisher;
    private final StructSubscriber<Pose3d> poseSubscriber;
    private final DoubleArraySubscriber stdDevsSubscriber;
    private final DoubleArraySubscriber stdDevs3dSubscriber;
    private final StructSubscriber<Translation3d> velocitySubscriber;
    private final BooleanSubscriber onFieldSubscriber;
    private final StringSubscriber statusSubscriber;
    private final DoubleArrayPublisher fieldPosePublisher;
    private final IntegerSubscriber fieldPoseIdSubscriber;

    // Received, but the pose they belong to has not been
    private final ArrayDeque<Timed<double[]>> stdDevs = new ArrayDeque<>();
    private final ArrayDeque<Timed<double[]>> stdDevs3d = new ArrayDeque<>();
    private final ArrayDeque<Timed<Translation3d>> velocities = new ArrayDeque<>();
    private final ArrayDeque<Timed<Boolean>> onFields = new ArrayDeque<>();

    private int imuSequence = 0;

    // The last setFieldPose: its id, and what it said without the time
    private long fieldPoseId = 0;
    private double[] fieldPose = {};

    /** Constructs a PhotonVio for a coprocessor that still has the default hostname. */
    public PhotonVio() {
        this(kDefaultHostname);
    }

    /**
     * Constructs a PhotonVio.
     *
     * @param hostname The coprocessor's hostname, as in its network settings
     */
    public PhotonVio(String hostname) {
        this(NetworkTableInstance.getDefault(), hostname);
    }

    /**
     * Constructs a PhotonVio.
     *
     * @param instance The NetworkTableInstance to use. This can be a custom instance in simulation,
     *     but should *usually* be the default NTInstance from NetworkTableInstance::getDefault
     * @param hostname The coprocessor's hostname, as in its network settings
     */
    public PhotonVio(NetworkTableInstance instance, String hostname) {
        this(instance, hostname, kDefaultImuTopic);
    }

    /**
     * Constructs a PhotonVio.
     *
     * @param instance The NetworkTableInstance to use. This can be a custom instance in simulation,
     *     but should *usually* be the default NTInstance from NetworkTableInstance::getDefault
     * @param hostname The coprocessor's hostname, as in its network settings
     * @param imuTopic The topic for the IMU readings, as set on the VIO page
     */
    public PhotonVio(NetworkTableInstance instance, String hostname, String imuTopic) {
        this.instance = instance;
        PubSubOption[] everyValue = {
            PubSubOption.sendAll(true),
            PubSubOption.keepDuplicates(true),
            PubSubOption.periodic(0.01),
            PubSubOption.pollStorage(QUEUE_LENGTH)
        };
        imuPublisher =
                instance
                        .getRawTopic(imuTopic)
                        .publish("raw", PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
        var table = instance.getTable(PhotonCamera.kTableName).getSubTable("vio").getSubTable(hostname);
        poseSubscriber =
                table.getStructTopic("pose", Pose3d.struct).subscribe(new Pose3d(), everyValue);
        stdDevsSubscriber = table.getDoubleArrayTopic("stdDevs").subscribe(new double[0], everyValue);
        stdDevs3dSubscriber =
                table.getDoubleArrayTopic("stdDevs3d").subscribe(new double[0], everyValue);
        velocitySubscriber =
                table
                        .getStructTopic("velocity", Translation3d.struct)
                        .subscribe(new Translation3d(), everyValue);
        onFieldSubscriber = table.getBooleanTopic("onField").subscribe(false, everyValue);
        statusSubscriber = table.getStringTopic("status").subscribe("");
        fieldPosePublisher =
                table
                        .getDoubleArrayTopic("fieldPose")
                        .publish(PubSubOption.sendAll(true), PubSubOption.periodic(0.01));
        fieldPoseIdSubscriber = table.getIntegerTopic("fieldPoseId").subscribe(0);

        // PhotonVision needs the robot's clock to place the IMU readings in time
        TimeSyncSingleton.load();
    }

    /**
     * Sends IMU readings to PhotonVision, right away. Call this 100 times a second or more, from a
     * {@link edu.wpi.first.wpilibj.Notifier}: {@code TimedRobot.addPeriodic} waits for the main loop,
     * and readings go missing. If the IMU collects readings between calls, give all of them, oldest
     * first. Always call it from the same thread, which need not be the one that calls the rest.
     *
     * @param readings The readings since the last call
     */
    public void sendImu(ImuReading... readings) {
        if (readings.length == 0) return;
        var buf =
                ByteBuffer.allocate(IMU_READING_BYTES * readings.length).order(ByteOrder.LITTLE_ENDIAN);
        for (var r : readings) {
            buf.put(IMU_WIRE_VERSION).put(HAS_GYRO_AND_ACCEL).putShort((short) imuSequence++);
            buf.putLong(Math.round(r.timestampSeconds * 1e6));
            buf.putFloat((float) r.gyroX).putFloat((float) r.gyroY).putFloat((float) r.gyroZ);
            buf.putFloat((float) r.accelX).putFloat((float) r.accelY).putFloat((float) r.accelZ);
            buf.putFloat(0).putInt(0); // no yaw; reserved
        }
        imuPublisher.set(buf.array());
        instance.flush();
    }

    /**
     * Tells VIO where the robot is on the field now. See {@link #setFieldPose(Pose3d, double, double,
     * double)}.
     *
     * @param robot The robot's pose on the field
     * @param positionStdDev How far off the position may be: 1 standard deviation, in meters
     * @param headingStdDev How far off the heading may be: 1 standard deviation, in radians
     */
    public void setFieldPose(Pose3d robot, double positionStdDev, double headingStdDev) {
        setFieldPose(robot, positionStdDev, headingStdDev, NetworkTablesJNI.now() * 1e-6);
    }

    /**
     * Tells VIO where the robot is on the field, so that it does not have to see an AprilTag first.
     * Tags correct the pose from then on. PhotonVision can miss this, because it is still starting or
     * starts over, so repeat it until it was applied:
     *
     * <pre>{@code
     * public void disabledPeriodic() {
     *   if (!vio.isFieldPoseApplied()) vio.setFieldPose(startingPose, 0.05, Math.toRadians(2));
     * }
     * }</pre>
     *
     * <p>Repeating a pose that was not applied yet does not apply it twice.
     *
     * @param robot The robot's pose on the field, in the blue alliance's coordinates. With an IMU,
     *     VIO knows the roll and pitch better and ignores these.
     * @param positionStdDev How far off the position may be: 1 standard deviation, in meters
     * @param headingStdDev How far off the heading may be: 1 standard deviation, in radians
     * @param timestampSeconds When the robot was there, on the clock of {@link
     *     edu.wpi.first.wpilibj.Timer#getFPGATimestamp()}. At most 2 seconds ago.
     */
    public void setFieldPose(
            Pose3d robot, double positionStdDev, double headingStdDev, double timestampSeconds) {
        if (!(positionStdDev > 0) || !(headingStdDev > 0)) {
            throw new IllegalArgumentException("The standard deviations must be above zero");
        }
        var q = robot.getRotation().getQuaternion();
        double[] said = {
            robot.getX(),
            robot.getY(),
            robot.getZ(),
            q.getW(),
            q.getX(),
            q.getY(),
            q.getZ(),
            positionStdDev,
            headingStdDev
        };
        if (isFieldPoseApplied() || !Arrays.equals(said, fieldPose)) {
            // Different after a restart of the robot code too
            fieldPoseId = Math.max(NetworkTablesJNI.now(), fieldPoseId + 1);
            fieldPose = said;
        }
        var value = new double[2 + said.length];
        value[0] = fieldPoseId;
        value[1] = Math.round(timestampSeconds * 1e6);
        System.arraycopy(said, 0, value, 2, said.length);
        fieldPosePublisher.set(value);
    }

    /**
     * Whether VIO's estimates include the pose last given to setFieldPose.
     *
     * @return True if so. False if none was given, and again after VIO starts over.
     */
    public boolean isFieldPoseApplied() {
        return fieldPoseId != 0
                && fieldPoseIdSubscriber.getTopic().exists()
                && fieldPoseIdSubscriber.get() == fieldPoseId;
    }

    /**
     * The estimates received since the last call, oldest first. Calling this function clears the
     * internal queue, so call it exactly ONCE per loop of your robot code. The queue holds 20
     * estimates; older ones are lost if this is not called often enough.
     *
     * @return The estimates, possibly none
     */
    public List<VioEstimate> getAllUnreadEstimates() {
        // The pose is sent after the values that belong to it, so read it before them
        var poses = poseSubscriber.readQueue();
        for (var v : stdDevsSubscriber.readQueue()) stdDevs.add(new Timed<>(v.timestamp, v.value));
        for (var v : stdDevs3dSubscriber.readQueue()) stdDevs3d.add(new Timed<>(v.timestamp, v.value));
        for (var v : velocitySubscriber.readQueue()) velocities.add(new Timed<>(v.timestamp, v.value));
        for (var v : onFieldSubscriber.readQueue()) onFields.add(new Timed<>(v.timestamp, v.value));

        var out = new ArrayList<VioEstimate>(poses.length);
        for (var pose : poses) {
            var s = take(stdDevs, pose.timestamp);
            var all = take(stdDevs3d, pose.timestamp);
            var velocity = take(velocities, pose.timestamp);
            var onField = take(onFields, pose.timestamp);
            if (s == null || s.length != 3 || all == null || all.length != 6 || velocity == null)
                continue;
            out.add(
                    new VioEstimate(
                            pose.value,
                            pose.timestamp * 1e-6,
                            VecBuilder.fill(s[0], s[1], s[2]),
                            VecBuilder.fill(all[0], all[1], all[2], all[3], all[4], all[5]),
                            velocity,
                            onField != null && onField));
        }
        trim(stdDevs);
        trim(stdDevs3d);
        trim(velocities);
        trim(onFields);
        return out;
    }

    /**
     * What VIO is doing.
     *
     * @return The status
     */
    public VioStatus getStatus() {
        // The last value stays readable after PhotonVision disconnects
        if (!statusSubscriber.getTopic().exists()) return VioStatus.UNAVAILABLE;
        return VioStatus.of(statusSubscriber.get());
    }

    /** Removes everything up to a time. Returns the value from that time, or null without one. */
    private static <T> T take(ArrayDeque<Timed<T>> from, long timestamp) {
        while (!from.isEmpty() && from.peek().timestamp < timestamp - SAME_TIME_MICROS) from.remove();
        if (from.isEmpty() || from.peek().timestamp > timestamp + SAME_TIME_MICROS) return null;
        return from.remove().value;
    }

    private static void trim(ArrayDeque<?> values) {
        while (values.size() > QUEUE_LENGTH) values.remove();
    }

    @Override
    public void close() {
        imuPublisher.close();
        poseSubscriber.close();
        stdDevsSubscriber.close();
        stdDevs3dSubscriber.close();
        velocitySubscriber.close();
        onFieldSubscriber.close();
        statusSubscriber.close();
        fieldPosePublisher.close();
        fieldPoseIdSubscriber.close();
    }
}
