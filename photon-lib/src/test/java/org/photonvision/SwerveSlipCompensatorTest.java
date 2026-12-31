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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import java.io.IOException;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.photonvision.jni.LibraryLoader;

class SwerveSlipCompensatorTest {
    private static final double DT = 0.02;
    private static final double R = 0.385 / Math.sqrt(2);
    private static final Translation2d[] MODULES = {
        new Translation2d(R, R),
        new Translation2d(R, -R),
        new Translation2d(-R, R),
        new Translation2d(-R, -R)
    };

    private SwerveDriveKinematics kinematics;
    private SwerveSlipCompensator slip;

    // A drive whose modules measure whatever they are told to
    private final double[] distance = new double[4];
    private final double[] angle = new double[4];
    private double heading;
    private double time;

    @BeforeAll
    static void load() throws IOException {
        LibraryLoader.loadWpiLibraries();
    }

    @BeforeEach
    void start() {
        kinematics = new SwerveDriveKinematics(MODULES);
        slip = new SwerveSlipCompensator(MODULES);
        slip.updateWithTime(0, gyro(), measured());
    }

    private Rotation2d gyro() {
        return new Rotation2d(heading);
    }

    private SwerveModulePosition[] measured() {
        var p = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++)
            p[i] = new SwerveModulePosition(distance[i], new Rotation2d(angle[i]));
        return p;
    }

    /** One loop in which module i moves by x[i], y[i] in the robot's frame, besides turning. */
    private SwerveModulePosition[] drive(double turned, double[] x, double[] y) {
        for (int i = 0; i < 4; i++) {
            double mx = x[i] - turned * MODULES[i].getY();
            double my = y[i] + turned * MODULES[i].getX();
            // The angle halfway through the loop is the direction moved in. Like a real module, it runs
            // the wheel backward rather than turn more than 90 degrees
            double turn = mx == 0 && my == 0 ? 0 : MathUtil.angleModulus(Math.atan2(my, mx) - angle[i]);
            boolean backward = Math.abs(turn) > Math.PI / 2;
            if (backward) turn = MathUtil.angleModulus(turn + Math.PI);
            distance[i] += backward ? -Math.hypot(mx, my) : Math.hypot(mx, my);
            angle[i] += 2 * turn;
        }
        heading += turned;
        time += DT;
        return slip.updateWithTime(time, gyro(), measured());
    }

    private static double[] all(double v) {
        return new double[] {v, v, v, v};
    }

    @Test
    void motionWithoutSlipIsKept() {
        double v = 0;
        for (int n = 0; n < 200; n++) {
            v = Math.min(v + 0.5 * 9.8 * DT, 3);
            var before = slip.getModulePositions();
            var twist = kinematics.toTwist2d(before, drive(0.03, all(v * DT), all(-0.5 * v * DT)));
            assertEquals(v * DT, twist.dx, 1e-9);
            assertEquals(-0.5 * v * DT, twist.dy, 1e-9);
            assertEquals(0.03, twist.dtheta, 1e-9);
            assertFalse(slip.isSlipping());
        }
    }

    /** The same numbers as test_friction_known_values in devTools/bench/tests/test_skid.py. */
    @Test
    void matchesTheBench() {
        double[][] moves = {
            {0.002, 0.002, 0.002, 0.002}, {0.006, 0.006, 0.02, 0.006}, {0.01, 0.05, 0.05, 0.012}
        };
        double[][] want = {
            {2.0e-3, 0}, {6.314374133e-3, -3.793954e-6}, {1.0626414812e-2, -1.4553188e-5}
        };
        boolean[] slipping = {false, true, true};
        for (int n = 0; n < 3; n++) {
            var before = slip.getModulePositions();
            var twist = kinematics.toTwist2d(before, drive(0.02, moves[n], all(0)));
            assertEquals(want[n][0], twist.dx, 1e-10);
            assertEquals(want[n][1], twist.dy, 1e-10);
            assertEquals(slipping[n], slip.isSlipping());
        }
    }

    @Test
    void aSpinningWheelHardlyMovesThePose() {
        var plain = new SwerveDrivePoseEstimator(kinematics, gyro(), measured(), Pose2d.kZero);
        var compensated =
                new SwerveDrivePoseEstimator(kinematics, gyro(), slip.getModulePositions(), Pose2d.kZero);
        double x = 0;
        double v = 0;
        for (int n = 0; n < 100; n++) {
            v = Math.min(v + 0.5 * 9.8 * DT, 2);
            x += v * DT;
            double[] moves = all(v * DT);
            if (n > 30 && n < 60) moves[0] = moves[1] = 4 * DT;
            var p = drive(0, moves, all(0));
            plain.updateWithTime(time, gyro(), measured());
            compensated.updateWithTime(time, gyro(), p);
        }
        assertTrue(plain.getEstimatedPosition().getX() - x > 0.5);
        assertEquals(x, compensated.getEstimatedPosition().getX(), 0.02);
    }

    @Test
    void notEvenFourSpinningWheelsBeatFriction() {
        double last = 0;
        for (int n = 0; n < 100; n++) {
            var before = slip.getModulePositions();
            double v = kinematics.toTwist2d(before, drive(0, all(4 * DT), all(0))).dx / DT;
            assertTrue(
                    v - last <= SwerveSlipCompensator.kDefaultFrictionCoefficient * 9.80665 * DT + 1e-9);
            last = v;
        }
        assertEquals(4, last, 1e-9);
    }

    @Test
    void visionCountsForMoreAfterASlip() {
        var std = VecBuilder.fill(0.3, 0.6, 0.1);
        drive(0, all(0), all(0));
        assertEquals(0.3, slip.adjustStdDevs(std).get(0, 0), 1e-12);
        drive(0, new double[] {0.04, 0, 0, 0}, all(0));
        assertEquals(0.1, slip.adjustStdDevs(std).get(0, 0), 1e-12);
        assertEquals(0.2, slip.adjustStdDevs(std).get(1, 0), 1e-12);
        assertEquals(0.1, slip.adjustStdDevs(std).get(2, 0), 1e-12);
        for (int n = 0; n < 20; n++) drive(0, all(0), all(0));
        assertEquals(0.3, slip.adjustStdDevs(std).get(0, 0), 1e-12);
    }

    @Test
    void zeroingTheGyroOrTheEncodersIsNoMotion() {
        for (int n = 0; n < 50; n++) drive(0.01, all(0.02), all(0));
        heading = 2;
        distance[2] = -7;
        slip.reset(gyro(), measured());
        var before = slip.getModulePositions();
        var twist = kinematics.toTwist2d(before, drive(0.01, all(0.02), all(0)));
        assertEquals(0.02, twist.dx, 1e-4);
        assertEquals(0, twist.dy, 3e-4);
        assertFalse(slip.isSlipping());
    }

    @Test
    void aRepeatedTimestampChangesNothing() {
        drive(0, all(0.002), all(0));
        var before = slip.getModulePositions();
        distance[0] += 1;
        assertEquals(before[0], slip.updateWithTime(time, gyro(), measured())[0]);
    }

    @Test
    void wrongUseIsRefused() {
        assertThrows(IllegalArgumentException.class, () -> new SwerveSlipCompensator(0, MODULES));
        assertThrows(IllegalArgumentException.class, () -> new SwerveSlipCompensator(MODULES[0]));
        assertThrows(
                IllegalStateException.class, () -> new SwerveSlipCompensator(MODULES).getModulePositions());
        assertThrows(
                IllegalArgumentException.class, () -> slip.update(gyro(), new SwerveModulePosition[3]));
    }
}
