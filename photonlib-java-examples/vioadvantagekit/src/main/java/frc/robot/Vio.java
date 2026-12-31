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

package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import java.util.ArrayList;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonVio.VioStatus;

/** Logs what VIO says, and passes on the poses that a pose estimator can use. */
public class Vio {
    /** The robot does not fly: a pose farther from the carpet than this is wrong (m). */
    static final double MAX_Z = 0.75;

    /** As SwerveDrivePoseEstimator.addVisionMeasurement. */
    @FunctionalInterface
    public interface VisionConsumer {
        void accept(Pose2d robot, double timestampSeconds, Matrix<N3, N1> stdDevs);
    }

    private final VioIO io;
    private final VioIOInputsAutoLogged inputs = new VioIOInputsAutoLogged();
    private final AprilTagFieldLayout field;
    private final VisionConsumer consumer;
    private final Alert disconnected = new Alert("VIO is not connected.", AlertType.kWarning);
    private final Alert problem = new Alert("", AlertType.kError);

    public Vio(VioIO io, AprilTagFieldLayout field, VisionConsumer consumer) {
        this.io = io;
        this.field = field;
        this.consumer = consumer;
    }

    /** Call once per loop. */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Vio", inputs);

        disconnected.set(!inputs.connected);
        problem.setText("VIO: " + String.join(" ", inputs.warnings));
        problem.set(inputs.connected && inputs.status == VioStatus.ERROR);

        var accepted = new ArrayList<Pose3d>();
        var rejected = new ArrayList<Pose3d>();
        for (var e : inputs.estimates) {
            if (!usable(e)) {
                rejected.add(e.pose());
                continue;
            }
            accepted.add(e.pose());
            consumer.accept(
                    e.pose().toPose2d(),
                    e.timestampSeconds(),
                    VecBuilder.fill(e.xStdDev(), e.yStdDev(), e.headingStdDev()));
        }
        Logger.recordOutput("Vio/PosesAccepted", accepted.toArray(Pose3d[]::new));
        Logger.recordOutput("Vio/PosesRejected", rejected.toArray(Pose3d[]::new));
    }

    private boolean usable(VioIO.Estimate e) {
        // Until it is on the field, the pose is measured from where VIO started
        return e.onField()
                && Math.abs(e.pose().getZ()) < MAX_Z
                && e.pose().getX() > 0
                && e.pose().getX() < field.getFieldLength()
                && e.pose().getY() > 0
                && e.pose().getY() < field.getFieldWidth();
    }

    /** Tells VIO where the robot starts. Repeat it while disabled: it stops once VIO knows. */
    public void setStart(Pose3d robot) {
        // How far off it may be, 1 standard deviation: 5 cm, 2 degrees
        if (!inputs.fieldPoseApplied) io.setFieldPose(robot, 0.05, Math.toRadians(2));
    }
}
