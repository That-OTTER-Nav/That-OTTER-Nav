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

import edu.wpi.first.math.Pair;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.imgproc.Imgproc;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe;
import org.photonvision.vision.pipe.impl.FindBoardCornersPipe.FindCornersPipeParams;

/** Finds a calibration board in one camera's images. */
class BoardFinder {
    private final FindCornersPipeParams params;
    private final FindBoardCornersPipe pipe = new FindBoardCornersPipe();

    BoardFinder(FindCornersPipeParams params) {
        this.params = params;
        pipe.setParams(params);
    }

    /** The board's inner corners, row by row; null where one is not seen. */
    Point[] find(Mat gray) {
        var out = new Point[(params.boardWidth() - 1) * (params.boardHeight() - 1)];
        var in = new Mat();
        var drawn = new Mat();
        // The pipe takes color and draws on its output
        Imgproc.cvtColor(gray, in, Imgproc.COLOR_GRAY2BGR);
        in.copyTo(drawn);
        var result = pipe.run(Pair.of(in, drawn)).output;
        if (result != null) {
            var points = result.imagePoints.toArray();
            var levels = result.levels.toArray();
            for (int i = 0; i < out.length && i < points.length; i++) {
                if (levels[i] >= 0) out[i] = points[i];
            }
            result.release();
        }
        in.release();
        drawn.release();
        return out;
    }
}
