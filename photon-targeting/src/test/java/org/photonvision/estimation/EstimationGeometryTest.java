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

package org.photonvision.estimation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Pure-Java geometry in the estimation package: RotTrlTransform3d, CameraTargetRelation,
 * TargetModel.
 */
public class EstimationGeometryTest {
    private static final double EPS = 1e-9;

    private static void assertTrl(Translation3d e, Translation3d a, String what) {
        assertEquals(0, e.getDistance(a), 1e-9, what + ": expected " + e + ", got " + a);
    }

    private static void assertPose(Pose3d e, Pose3d a, String what) {
        assertTrl(e.getTranslation(), a.getTranslation(), what);
        assertEquals(
                0, EstimationTestUtil.rotationErrorDeg(e.getRotation(), a.getRotation()), 1e-7, what);
    }

    private static final Pose3d CAM = new Pose3d(1.5, -2.0, 0.6, new Rotation3d(0.1, -0.2, 0.7));

    // ---- RotTrlTransform3d ----

    @Test
    public void makeRelativeToMapsThePoseToTheOrigin() {
        var rt = RotTrlTransform3d.makeRelativeTo(CAM);
        assertPose(new Pose3d(), rt.apply(CAM), "pose relative to itself");
    }

    @Test
    public void makeRelativeToAgreesWithTransform3d() {
        var rt = RotTrlTransform3d.makeRelativeTo(CAM);
        var p = new Translation3d(4, 1, 1.2);
        assertTrl(
                new Transform3d(CAM, new Pose3d(p, new Rotation3d())).getTranslation(),
                rt.apply(p),
                "point");
        var q = new Pose3d(3, 3, 0, new Rotation3d(0, 0, 2));
        assertPose(new Pose3d().plus(new Transform3d(CAM, q)), rt.apply(q), "pose");
    }

    @Test
    public void inverseUndoesApply() {
        var rt = new RotTrlTransform3d(new Rotation3d(0.3, 0.2, -1.1), new Translation3d(2, -1, 0.5));
        var inv = rt.inverse();
        for (var p :
                List.of(new Translation3d(), new Translation3d(1, 2, 3), new Translation3d(-7, 0.1, 4))) {
            assertTrl(p, inv.apply(rt.apply(p)), "inverse(apply(p))");
            assertTrl(p, rt.apply(inv.apply(p)), "apply(inverse(p))");
        }
        var r = new Rotation3d(0.5, 0, 0.1);
        assertEquals(0, EstimationTestUtil.rotationErrorDeg(r, inv.apply(rt.apply(r))), 1e-7);
    }

    @Test
    public void twoPoseConstructorMapsInitialToLastForYawOnlyPoses() {
        var a = new Pose3d(1, 2, 0, new Rotation3d(0, 0, 0.3));
        var b = new Pose3d(-4, 0.5, 0, new Rotation3d(0, 0, 2.0));
        assertPose(b, new RotTrlTransform3d(a, b).apply(a), "initial -> last");
    }

    /**
     * Regression test for a photonvision-vio fix: upstream set rot = last.minus(initial), which is
     * only right when the two rotations commute (this case was ~26 deg off).
     */
    @Test
    public void twoPoseConstructorMapsInitialToLastIn3d() {
        var a = new Pose3d(1, 2, 3, new Rotation3d(0.1, 0.2, 0.3));
        var b = new Pose3d(-4, 0.5, 1, new Rotation3d(-0.3, 0.0, 2.0));
        var rt = new RotTrlTransform3d(a, b);
        assertPose(b, rt.apply(a), "initial -> last");
        assertPose(a, rt.inverse().apply(b), "last -> initial");
        // It moves every pose rigidly: the relative transform between two poses is preserved.
        var c = new Pose3d(0.5, -1, 2, new Rotation3d(0.4, -0.2, -1.0));
        var rel = new Transform3d(a, c);
        assertPose(rt.apply(a).transformBy(rel), rt.apply(c), "rigid motion");
    }

    @Test
    public void twoPoseConstructorWithLargeRotations() {
        var a = new Pose3d(0, 0, 0, new Rotation3d(Math.PI / 2, 0, 0));
        var b = new Pose3d(1, 1, 1, new Rotation3d(0, Math.PI / 2, Math.PI / 2));
        assertPose(b, new RotTrlTransform3d(a, b).apply(a), "initial -> last");
    }

    @Test
    public void transformRoundTripAndListHelpers() {
        var trf = new Transform3d(new Translation3d(0.4, -0.2, 1.0), new Rotation3d(0.2, 0.1, -0.4));
        var rt = new RotTrlTransform3d(trf);
        assertTrl(trf.getTranslation(), rt.getTransform().getTranslation(), "getTransform translation");
        assertEquals(
                0,
                EstimationTestUtil.rotationErrorDeg(trf.getRotation(), rt.getTransform().getRotation()),
                1e-7);

        var pts = List.of(new Translation3d(1, 0, 0), new Translation3d(0, 1, 0));
        var applied = rt.applyTrls(pts);
        assertEquals(2, applied.size());
        assertTrl(rt.apply(pts.get(1)), applied.get(1), "applyTrls");
        var poses = rt.applyPoses(List.of(CAM));
        assertPose(rt.apply(CAM), poses.get(0), "applyPoses");
        var rots = rt.applyRots(List.of(CAM.getRotation()));
        assertEquals(
                0, EstimationTestUtil.rotationErrorDeg(rt.apply(CAM.getRotation()), rots.get(0)), 1e-7);

        var identity = new RotTrlTransform3d();
        assertPose(CAM, identity.apply(CAM), "identity");
    }

    // ---- CameraTargetRelation ----

    @Test
    public void relationYawPitchAndDistance() {
        var cam = new Pose3d(); // looking down +X
        // Target 2 m ahead and 2 m to the left, facing back at the camera.
        var rel = new CameraTargetRelation(cam, new Pose3d(2, 2, 0, new Rotation3d(0, 0, Math.PI)));
        assertEquals(Math.sqrt(8), rel.camToTargDist, EPS);
        assertEquals(Math.sqrt(8), rel.camToTargDistXY, EPS);
        assertEquals(45, rel.camToTargYaw.getDegrees(), 1e-9, "left is positive yaw");
        assertEquals(0, rel.camToTargPitch.getDegrees(), 1e-9);

        // Target 3 m ahead and 1 m below: positive pitch means below the camera.
        var below = new CameraTargetRelation(cam, new Pose3d(3, 0, -1, new Rotation3d(0, 0, Math.PI)));
        assertEquals(Math.toDegrees(Math.atan2(1, 3)), below.camToTargPitch.getDegrees(), 1e-9);
        assertEquals(3, below.camToTargDistXY, EPS);
        assertEquals(Math.sqrt(10), below.camToTargDist, EPS);
    }

    @Test
    public void relationFromTheTargetsPointOfView() {
        // Target faces -X towards a camera straight in front of it: the camera is dead ahead of the
        // target.
        var rel =
                new CameraTargetRelation(new Pose3d(), new Pose3d(2, 0, 0, new Rotation3d(0, 0, Math.PI)));
        assertEquals(0, rel.targToCamYaw.getDegrees(), 1e-9);
        assertEquals(2, rel.targToCam.getX(), EPS);
        assertEquals(0, rel.camToTargAngle.getDegrees(), 1e-9);
    }

    // ---- TargetModel ----

    @Test
    public void aprilTagModelsHaveTheRightSize() {
        var v = TargetModel.kAprilTag36h11.vertices;
        assertEquals(4, v.size());
        assertEquals(Units.inchesToMeters(6.5), v.get(0).getDistance(v.get(1)), EPS);
        assertEquals(Units.inchesToMeters(6.5), v.get(1).getDistance(v.get(2)), EPS);
        assertTrue(TargetModel.kAprilTag36h11.isPlanar);
        assertFalse(TargetModel.kAprilTag36h11.isSpherical);
        var v16 = TargetModel.kAprilTag16h5.vertices;
        assertEquals(Units.inchesToMeters(6), v16.get(0).getDistance(v16.get(1)), EPS);
    }

    @Test
    public void fieldVerticesFollowTheTagPose() {
        var tagPose = new Pose3d(16.58, 5.55, 1.45, new Rotation3d(0, 0, Math.PI));
        var model = TargetModel.kAprilTag36h11;
        var field = model.getFieldVertices(tagPose);
        // All corners lie in the tag's plane (x = 16.58) and are centered on the tag.
        double sumY = 0, sumZ = 0;
        for (var p : field) {
            assertEquals(16.58, p.getX(), 1e-9);
            sumY += p.getY();
            sumZ += p.getZ();
        }
        assertEquals(5.55, sumY / 4, 1e-9);
        assertEquals(1.45, sumZ / 4, 1e-9);
        // Each field vertex is the model vertex carried by the tag pose.
        for (int i = 0; i < 4; i++) {
            assertTrl(
                    tagPose
                            .transformBy(new Transform3d(model.vertices.get(i), new Rotation3d()))
                            .getTranslation(),
                    field.get(i),
                    "vertex " + i);
        }
    }

    @Test
    public void orientedPoseFacesTheCamera() {
        var tgt = new Translation3d(5, 1, 0.5);
        var camTrl = new Translation3d(2, 1, 0.5);
        var pose = TargetModel.getOrientedPose(tgt, camTrl);
        assertTrl(tgt, pose.getTranslation(), "translation kept");
        // The target's +X axis points back at the camera.
        var xAxis = new Translation3d(1, 0, 0).rotateBy(pose.getRotation());
        assertTrl(new Translation3d(-1, 0, 0), xAxis, "x axis toward camera");
    }
}
