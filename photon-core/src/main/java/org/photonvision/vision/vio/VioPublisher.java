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

import com.fasterxml.jackson.databind.JsonNode;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructPublisher;

/**
 * The estimator's results for robot code, under {@link VioManager#feed}. Every value's
 * NetworkTables timestamp is when the images were taken, so that {@code getAtomic()} gives what
 * PoseEstimator.addVisionMeasurement needs.
 */
class VioPublisher implements AutoCloseable {
    private final StructPublisher<Pose3d> pose;
    private final DoubleArrayPublisher stdDevs;
    private final DoubleArrayPublisher stdDevs3d;
    private final StructPublisher<Translation3d> velocity;
    private final BooleanPublisher onField;
    private final IntegerPublisher fieldPoseId;
    private final StringPublisher status;
    private final NetworkTableInstance nt;

    VioPublisher(NetworkTable table) {
        nt = table.getInstance();
        // Every value, also when it did not change: photon-lib puts those with the same timestamp
        // together
        PubSubOption[] all = {
            PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true), PubSubOption.periodic(0.01)
        };
        // The robot on the field if onField, otherwise from its start
        pose = table.getStructTopic("pose", Pose3d.struct).publish(all);
        // x (m), y (m), heading (rad): the order WPILib's pose estimators take
        stdDevs = table.getDoubleArrayTopic("stdDevs").publish(all);
        // x, y, z (m), roll, pitch, yaw (rad)
        stdDevs3d = table.getDoubleArrayTopic("stdDevs3d").publish(all);
        // Of the robot's centre, in the pose's frame (m/s)
        velocity = table.getStructTopic("velocity", Translation3d.struct).publish(all);
        onField = table.getBooleanTopic("onField").publish(all);
        // The last pose from robot code (FieldPoseTopic) that these include, 0 if none
        fieldPoseId = table.getIntegerTopic("fieldPoseId").publish();
        status = table.getStringTopic("status").publish();
        notOnField();
    }

    /** Call after the frame it belongs to: it sends everything right away. */
    void status(String s) {
        status.set(s);
        nt.flush();
    }

    /** The pose stops being on the field: before the first tag, or when stopped. */
    void notOnField() {
        onField.set(false);
        fieldPoseId.set(0);
    }

    /**
     * A frame without a pose. With its images' time: NetworkTables leaves out what is older than the
     * last value, which would be the next frames' if this had the time it is now.
     */
    void notOnField(long timestampNs) {
        onField.set(false, timestampNs / 1000);
        fieldPoseId.set(0);
    }

    void frame(JsonNode f) {
        long micros = f.get("timestampNs").asLong() / 1000;
        var p = f.get("pose");
        // The pose goes last: whoever has it, has the rest
        fieldPoseId.set(f.path("fieldPoseId").asLong());
        onField.set(f.path("onField").asBoolean(), micros);
        stdDevs.set(list(f.get("stdDevs")), micros);
        stdDevs3d.set(list(f.get("stdDevs3d")), micros);
        velocity.set(translation(f.get("velocity")), micros);
        pose.set(
                new Pose3d(
                        translation(p),
                        new Rotation3d(
                                new Quaternion(
                                        p.get(3).asDouble(),
                                        p.get(4).asDouble(),
                                        p.get(5).asDouble(),
                                        p.get(6).asDouble()))),
                micros);
    }

    private static Translation3d translation(JsonNode v) {
        return new Translation3d(v.get(0).asDouble(), v.get(1).asDouble(), v.get(2).asDouble());
    }

    static double[] list(JsonNode v) {
        var out = new double[v.size()];
        for (int i = 0; i < out.length; i++) out[i] = v.get(i).asDouble();
        return out;
    }

    @Override
    public void close() {
        pose.close();
        stdDevs.close();
        stdDevs3d.close();
        velocity.close();
        onField.close();
        fieldPoseId.close();
        status.close();
    }
}
