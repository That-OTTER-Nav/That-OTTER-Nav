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

package org.photonvision.vision.pipeline.golden;

import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.vision.pipeline.result.CVPipelineResult;
import org.photonvision.vision.target.TrackedTarget;

/**
 * A platform-neutral, JSON-serializable snapshot of a pipeline result, used for golden-output
 * regression tests. Values are rounded to 6 decimal places so regenerated files diff cleanly.
 */
public final class GoldenSnapshot {
    private GoldenSnapshot() {}

    public record Corner(double x, double y) {}

    /** Translation in meters plus a unit quaternion (w, x, y, z). */
    public record Pose(double x, double y, double z, double qw, double qx, double qy, double qz) {
        static Pose of(Transform3d t) {
            if (t == null) return null;
            Quaternion q = t.getRotation().getQuaternion();
            // Fix the sign so equal rotations serialize identically.
            double s = q.getW() < 0 ? -1 : 1;
            // Quaternions keep 9 decimals: at 6, rounding alone shifts small angles by ~0.2 deg.
            return new Pose(
                    round(t.getX()),
                    round(t.getY()),
                    round(t.getZ()),
                    round9(s * q.getW()),
                    round9(s * q.getX()),
                    round9(s * q.getY()),
                    round9(s * q.getZ()));
        }
    }

    public record Target(
            int fiducialId,
            List<Corner> corners,
            double area,
            double yaw,
            double pitch,
            double skew,
            double poseAmbiguity,
            Pose bestCameraToTarget,
            Pose altCameraToTarget) {}

    /** Multi-tag result. {@code best}/{@code alt} are the field-to-camera transforms. */
    public record MultiTag(
            List<Integer> fiducialIdsUsed,
            Pose best,
            double bestReprojErr,
            Pose alt,
            double altReprojErr,
            double ambiguity) {}

    public record Snapshot(int targetCount, List<Target> targets, MultiTag multiTag) {}

    public static Snapshot of(CVPipelineResult result) {
        List<Target> targets = new ArrayList<>();
        for (TrackedTarget t : result.targets) {
            List<Corner> corners = new ArrayList<>();
            if (t.getTargetCorners() != null) {
                for (var p : t.getTargetCorners()) corners.add(new Corner(round(p.x), round(p.y)));
            }
            targets.add(
                    new Target(
                            t.getFiducialId(),
                            corners,
                            round(t.getArea()),
                            round(t.getYaw()),
                            round(t.getPitch()),
                            round(t.getSkew()),
                            round(t.getPoseAmbiguity()),
                            Pose.of(t.getBestCameraToTarget3d()),
                            Pose.of(t.getAltCameraToTarget3d())));
        }
        // Deterministic order: by tag ID, then by first corner position.
        targets.sort(
                Comparator.comparingInt(Target::fiducialId)
                        .thenComparingDouble(t -> t.corners().isEmpty() ? 0 : t.corners().get(0).x())
                        .thenComparingDouble(t -> t.corners().isEmpty() ? 0 : t.corners().get(0).y()));

        MultiTag multiTag = null;
        if (result.multiTagResult != null && result.multiTagResult.isPresent()) {
            MultiTargetPNPResult m = result.multiTagResult.get();
            List<Integer> ids = new ArrayList<>();
            for (Short id : m.fiducialIDsUsed) ids.add((int) id);
            ids.sort(Integer::compare);
            multiTag =
                    new MultiTag(
                            ids,
                            Pose.of(m.estimatedPose.best),
                            round(m.estimatedPose.bestReprojErr),
                            Pose.of(m.estimatedPose.alt),
                            round(m.estimatedPose.altReprojErr),
                            round(m.estimatedPose.ambiguity));
        }
        return new Snapshot(targets.size(), targets, multiTag);
    }

    static double round(double v) {
        if (!Double.isFinite(v)) return v;
        return Math.round(v * 1e6) / 1e6;
    }

    static double round9(double v) {
        if (!Double.isFinite(v)) return v;
        return Math.round(v * 1e9) / 1e9;
    }
}
