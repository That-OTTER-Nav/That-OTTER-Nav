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

package org.photonvision.vio;

import edu.wpi.first.apriltag.AprilTagDetection;
import java.util.ArrayList;
import java.util.List;

/**
 * NAPA's AprilTag detector (Copyright (c) 2026 Zachary Wilson, https://github.com/zwatx/NAPA),
 * about a hundred times as fast as the AprilTag library's. Not thread-safe. Needs the viojni
 * library.
 */
public final class NapaDetector implements AutoCloseable {
    private static final int VALUES = 11;

    private final String family;
    private long handle;

    /**
     * @param family "tag36h11" or "tag16h5"
     * @param maxHamming payload bits it may correct, 0 to 3
     */
    public NapaDetector(String family, int maxHamming) {
        this.family = family;
        handle = VioJNI.createNapa(family, maxHamming);
    }

    /**
     * The tags in an image, with corners in the AprilTag library's order but OpenCV's pixel
     * convention: pixel centers at integers.
     *
     * @param grayMat the address of an 8-bit grayscale OpenCV Mat ({@code getNativeObjAddr()})
     */
    public List<AprilTagDetection> detect(long grayMat) {
        if (handle == 0) throw new IllegalStateException("The detector is closed");
        double[] v = VioJNI.detectNapa(handle, grayMat);
        var tags = new ArrayList<AprilTagDetection>(v.length / VALUES);
        for (int i = 0; i < v.length; i += VALUES) {
            var corners = new double[8];
            System.arraycopy(v, i + 3, corners, 0, 8);
            double[] h = homography(corners);
            tags.add(
                    new AprilTagDetection(
                            family, (int) v[i], (int) v[i + 1], (float) v[i + 2], h, h[2], h[5], corners));
        }
        return tags;
    }

    /**
     * The row-major homography that takes the tag's own corners, (-1, 1), (1, 1), (1, -1) and (-1,
     * -1), to these pixels, as the AprilTag library defines it. Its last element is 1, so the tag's
     * center is at elements 2 and 5.
     */
    static double[] homography(double[] c) {
        // Heckbert's unit square to quadrilateral, (0, 0), (1, 0), (1, 1), (0, 1) -> c, then the
        // square's coordinates from the tag's: u = (x + 1) / 2, v = (1 - y) / 2
        double dx1 = c[2] - c[4], dx2 = c[6] - c[4], sx = c[0] - c[2] + c[4] - c[6];
        double dy1 = c[3] - c[5], dy2 = c[7] - c[5], sy = c[1] - c[3] + c[5] - c[7];
        double det = dx1 * dy2 - dx2 * dy1;
        double g = (sx * dy2 - dx2 * sy) / det, k = (dx1 * sy - sx * dy1) / det;
        double[][] rows = {
            {c[2] - c[0] + g * c[2], c[6] - c[0] + k * c[6], c[0]},
            {c[3] - c[1] + g * c[3], c[7] - c[1] + k * c[7], c[1]},
            {g, k, 1}
        };
        var h = new double[9];
        for (int r = 0; r < 3; r++) {
            h[3 * r] = rows[r][0] / 2;
            h[3 * r + 1] = -rows[r][1] / 2;
            h[3 * r + 2] = rows[r][0] / 2 + rows[r][1] / 2 + rows[r][2];
        }
        double w = h[8];
        for (int i = 0; i < 9; i++) h[i] /= w;
        return h;
    }

    @Override
    public void close() {
        VioJNI.destroyNapa(handle);
        handle = 0;
    }
}
