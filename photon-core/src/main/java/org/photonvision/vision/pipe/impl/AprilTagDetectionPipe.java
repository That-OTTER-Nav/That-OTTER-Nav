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

package org.photonvision.vision.pipe.impl;

import edu.wpi.first.apriltag.AprilTagDetection;
import edu.wpi.first.apriltag.AprilTagDetector;
import java.util.ArrayList;
import java.util.List;
import org.photonvision.vision.apriltag.AprilTagFamily;
import org.photonvision.vision.opencv.CVMat;
import org.photonvision.vision.opencv.Releasable;
import org.photonvision.vision.pipe.CVPipe;

public class AprilTagDetectionPipe
        extends CVPipe<
                CVMat, List<AprilTagDetection>, AprilTagDetectionPipe.AprilTagDetectionPipeParams>
        implements Releasable {
    private AprilTagDetector m_detector = new AprilTagDetector();

    public AprilTagDetectionPipe() {
        super();

        m_detector.addFamily("tag16h5");
        m_detector.addFamily("tag36h11");
    }

    @Override
    protected List<AprilTagDetection> process(CVMat in) {
        if (in.getMat().empty()) {
            return List.of();
        }

        if (m_detector == null) {
            throw new RuntimeException("Apriltag detector was released!");
        }

        var ret = m_detector.detect(in.getMat());

        if (ret == null) {
            return List.of();
        }

        var out = new ArrayList<AprilTagDetection>(ret.length);
        for (var det : ret) {
            out.add(toOpenCvPixelConvention(det));
        }
        return out;
    }

    /**
     * The AprilTag library places pixel centers at half-integer coordinates (the first pixel spans
     * [0, 1) and its center is at 0.5). OpenCV, camera calibration and every downstream consumer
     * (solvePnP, the homography pose estimator, the published target corners) place pixel centers at
     * integer coordinates. Left as is, every corner is biased by half a pixel down and to the right,
     * which shows up as a small, consistent angular bias in every pose estimate.
     */
    static final double PIXEL_CENTER_OFFSET = 0.5;

    /**
     * Returns a copy of the detection with its corners, center and homography moved from the AprilTag
     * library's pixel convention into OpenCV's (subtract 0.5 px in x and y).
     */
    static AprilTagDetection toOpenCvPixelConvention(AprilTagDetection det) {
        double[] corners = det.getCorners().clone();
        for (int i = 0; i < corners.length; i++) {
            corners[i] -= PIXEL_CENTER_OFFSET;
        }
        // Row-major 3x3 homography H mapping ideal tag coordinates to pixels. Translating the
        // pixel frame by -0.5 px is H' = T * H with T = [[1, 0, -0.5], [0, 1, -0.5], [0, 0, 1]].
        double[] h = det.getHomography().clone();
        for (int col = 0; col < 3; col++) {
            h[col] -= PIXEL_CENTER_OFFSET * h[6 + col];
            h[3 + col] -= PIXEL_CENTER_OFFSET * h[6 + col];
        }
        return new AprilTagDetection(
                det.getFamily(),
                det.getId(),
                det.getHamming(),
                det.getDecisionMargin(),
                h,
                det.getCenterX() - PIXEL_CENTER_OFFSET,
                det.getCenterY() - PIXEL_CENTER_OFFSET,
                corners);
    }

    @Override
    public void setParams(AprilTagDetectionPipeParams newParams) {
        if (this.params == null || !this.params.equals(newParams)) {
            m_detector.setConfig(newParams.detectorParams());
            m_detector.setQuadThresholdParameters(newParams.quadParams());

            m_detector.clearFamilies();
            m_detector.addFamily(newParams.family().getNativeName());
        }

        super.setParams(newParams);
    }

    @Override
    public void release() {
        m_detector.close();
        m_detector = null;
    }

    public static record AprilTagDetectionPipeParams(
            AprilTagFamily family,
            AprilTagDetector.Config detectorParams,
            AprilTagDetector.QuadThresholdParameters quadParams) {}
}
