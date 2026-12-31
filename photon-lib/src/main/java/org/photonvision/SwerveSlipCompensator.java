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

import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

/**
 * Takes wheel slip out of a swerve drive's odometry. It goes between the modules and WPILib's
 * SwerveDrivePoseEstimator or SwerveDriveOdometry, which need no change:
 *
 * <pre>{@code
 * poseEstimator.update(gyroAngle, slip.update(gyroAngle, measuredPositions));
 * }</pre>
 *
 * <p>Without the part that turning causes, all modules must report the same motion. They don't when
 * wheels slip, and two facts tell what the robot really did:
 *
 * <ul>
 *   <li>A driven wheel that slips turns too fast, so the slower modules count for more.
 *   <li>Friction limits how fast tires can change the robot's speed, so the estimate can't change
 *       faster either, even when every wheel slips.
 * </ul>
 *
 * <p>The idea of comparing the modules is from Orbit 1690's software sessions. It can't see a robot
 * being pushed, or sliding with its wheels stopped. Use it from one thread, and call update in
 * every loop.
 */
public class SwerveSlipCompensator {
    /** Between tread and carpet. */
    public static final double kDefaultFrictionCoefficient = 1.1;

    private static final double GRAVITY = 9.80665;

    /** m/s. A module this much faster than the slowest counts for 1/e as much. */
    private static final double SPREAD = 0.4;

    /** How long after a slip vision is trusted more, and by how much. */
    private static final double DOUBT_SECONDS = 0.25;

    private static final double DOUBT_FACTOR = 1.0 / 3;

    private final Translation2d[] modules;
    private final double maxAcceleration;

    private final double[] distance;
    private final Rotation2d[] angle;
    private Rotation2d gyro;
    private double time;

    // The robot's speed, m/s, in the frame the gyro measures from
    private double vx;
    private double vy;

    private final double[] compensatedDistance;
    private final Rotation2d[] compensatedAngle;
    private boolean slipping;
    private double lastSlip = Double.NEGATIVE_INFINITY;

    /**
     * @param modulePositions Where the modules are on the robot, in the order of the kinematics
     */
    public SwerveSlipCompensator(Translation2d... modulePositions) {
        this(kDefaultFrictionCoefficient, modulePositions);
    }

    /**
     * @param frictionCoefficient Between wheels and floor. The hardest acceleration the robot can
     *     reach, in g. Rather too high than too low: when too low, the estimate lags behind hard
     *     starts and stops
     * @param modulePositions Where the modules are on the robot, in the order of the kinematics
     */
    public SwerveSlipCompensator(double frictionCoefficient, Translation2d... modulePositions) {
        if (!(frictionCoefficient > 0)) {
            throw new IllegalArgumentException("The friction coefficient must be above 0");
        }
        if (modulePositions.length < 2) {
            throw new IllegalArgumentException("Slip shows only between two or more modules");
        }
        modules = modulePositions.clone();
        maxAcceleration = frictionCoefficient * GRAVITY;
        distance = new double[modules.length];
        angle = new Rotation2d[modules.length];
        compensatedDistance = new double[modules.length];
        compensatedAngle = new Rotation2d[modules.length];
    }

    /**
     * Call in every loop, with the values the pose estimator would get.
     *
     * @param gyroAngle The gyro's heading
     * @param positions The modules' measured positions
     * @return Module positions without the slip, for the pose estimator
     */
    public SwerveModulePosition[] update(Rotation2d gyroAngle, SwerveModulePosition[] positions) {
        return updateWithTime(MathSharedStore.getTimestamp(), gyroAngle, positions);
    }

    /**
     * Call in every loop, with the values the pose estimator would get.
     *
     * @param timestampSeconds When they were measured
     * @param gyroAngle The gyro's heading
     * @param positions The modules' measured positions
     * @return Module positions without the slip, for the pose estimator
     */
    public SwerveModulePosition[] updateWithTime(
            double timestampSeconds, Rotation2d gyroAngle, SwerveModulePosition[] positions) {
        checkLength(positions);
        if (gyro == null) {
            for (int i = 0; i < modules.length; i++) {
                compensatedDistance[i] = positions[i].distanceMeters;
                compensatedAngle[i] = positions[i].angle;
            }
            remember(timestampSeconds, gyroAngle, positions);
            return getModulePositions();
        }
        double dt = timestampSeconds - time;
        if (!(dt > 0)) {
            return getModulePositions();
        }

        // What each module moved, in the robot's frame, without the part that turning caused
        double turned = gyroAngle.minus(gyro).getRadians();
        double[] dx = new double[modules.length];
        double[] dy = new double[modules.length];
        double[] speed = new double[modules.length];
        double slowest = Double.POSITIVE_INFINITY;
        double fastest = 0;
        for (int i = 0; i < modules.length; i++) {
            double moved = positions[i].distanceMeters - distance[i];
            Rotation2d along = angle[i].interpolate(positions[i].angle, 0.5);
            dx[i] = moved * along.getCos() + turned * modules[i].getY();
            dy[i] = moved * along.getSin() - turned * modules[i].getX();
            speed[i] = Math.hypot(dx[i], dy[i]) / dt;
            slowest = Math.min(slowest, speed[i]);
            fastest = Math.max(fastest, speed[i]);
        }

        // The slower a module, the more it counts
        double sum = 0;
        double x = 0;
        double y = 0;
        for (int i = 0; i < modules.length; i++) {
            double weight = Math.exp((slowest - speed[i]) / SPREAD);
            sum += weight;
            x += weight * dx[i];
            y += weight * dy[i];
        }

        // Towards that speed, but no faster than the tires can push the robot. In the gyro's frame,
        // because turning the robot does not turn its motion
        Rotation2d heading = gyro.interpolate(gyroAngle, 0.5);
        double cos = heading.getCos();
        double sin = heading.getSin();
        double changeX = (cos * x - sin * y) / (sum * dt) - vx;
        double changeY = (sin * x + cos * y) / (sum * dt) - vy;
        double change = Math.hypot(changeX, changeY);
        double possible = maxAcceleration * dt;
        double share = change > possible ? possible / change : 1;
        vx += share * changeX;
        vy += share * changeY;

        slipping = share < 1 || fastest - slowest > SPREAD;
        if (slipping) {
            lastSlip = timestampSeconds;
        }

        // The positions of modules that roll without slip on a robot that moved so
        double robotX = (cos * vx + sin * vy) * dt;
        double robotY = (-sin * vx + cos * vy) * dt;
        for (int i = 0; i < modules.length; i++) {
            double mx = robotX - turned * modules[i].getY();
            double my = robotY + turned * modules[i].getX();
            double moved = Math.hypot(mx, my);
            compensatedDistance[i] += moved;
            if (moved > 1e-9) {
                compensatedAngle[i] = new Rotation2d(mx, my);
            }
        }
        remember(timestampSeconds, gyroAngle, positions);
        return getModulePositions();
    }

    /**
     * The latest positions without the slip. Give these to the pose estimator's resetPosition, not
     * the measured ones.
     *
     * @return Module positions, in the order of the kinematics
     */
    public SwerveModulePosition[] getModulePositions() {
        if (gyro == null) {
            throw new IllegalStateException("Call update first");
        }
        var out = new SwerveModulePosition[modules.length];
        for (int i = 0; i < modules.length; i++) {
            out[i] = new SwerveModulePosition(compensatedDistance[i], compensatedAngle[i]);
        }
        return out;
    }

    /**
     * Call after setting the gyro's heading or the encoders to another value, so that the jump isn't
     * taken for motion. Not needed when only the pose estimator's pose is reset.
     *
     * @param gyroAngle The gyro's heading, as it is now
     * @param positions The modules' measured positions, as they are now
     */
    public void reset(Rotation2d gyroAngle, SwerveModulePosition[] positions) {
        checkLength(positions);
        if (gyro == null) {
            return; // the first update starts from whatever it gets
        }
        // The robot keeps moving; only the frame its speed is given in turns
        Translation2d v = new Translation2d(vx, vy).rotateBy(gyroAngle.minus(gyro));
        vx = v.getX();
        vy = v.getY();
        remember(time, gyroAngle, positions);
    }

    /**
     * Whether wheels slipped in the latest update. For logs and dashboards.
     *
     * @return True if the modules disagreed, or sped up or slowed down harder than friction allows
     */
    public boolean isSlipping() {
        return slipping;
    }

    /**
     * Standard deviations for addVisionMeasurement: x and y are divided by 3 during a slip and for a
     * quarter of a second after it, so that vision corrects what is left of the error sooner. The
     * heading's stays, because it comes from the gyro.
     *
     * @param stdDevs Standard deviations of x (meters), y (meters) and heading (radians)
     * @return The standard deviations to use now
     */
    public Matrix<N3, N1> adjustStdDevs(Matrix<N3, N1> stdDevs) {
        double k = time - lastSlip < DOUBT_SECONDS ? DOUBT_FACTOR : 1;
        return VecBuilder.fill(stdDevs.get(0, 0) * k, stdDevs.get(1, 0) * k, stdDevs.get(2, 0));
    }

    private void remember(
            double timestampSeconds, Rotation2d gyroAngle, SwerveModulePosition[] positions) {
        time = timestampSeconds;
        gyro = gyroAngle;
        for (int i = 0; i < modules.length; i++) {
            distance[i] = positions[i].distanceMeters;
            angle[i] = positions[i].angle;
        }
    }

    private void checkLength(SwerveModulePosition[] positions) {
        if (positions.length != modules.length) {
            throw new IllegalArgumentException(
                    "Got " + positions.length + " module positions for " + modules.length + " modules");
        }
    }
}
