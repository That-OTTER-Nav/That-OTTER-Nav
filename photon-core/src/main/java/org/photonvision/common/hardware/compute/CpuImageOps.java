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

package org.photonvision.common.hardware.compute;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

/** OpenCV on the CPU: exactly the calls upstream PhotonVision makes. */
public final class CpuImageOps implements ImageOps {
    public static final CpuImageOps INSTANCE = new CpuImageOps();

    private CpuImageOps() {}

    @Override
    public String name() {
        return "cpu";
    }

    @Override
    public void resize(Mat src, Mat dst, Size size, int interpolation) {
        Imgproc.resize(src, dst, size, 0, 0, interpolation);
    }

    @Override
    public void cvtColor(Mat src, Mat dst, int code, int dstChannels) {
        Imgproc.cvtColor(src, dst, code, dstChannels);
    }

    @Override
    public void rotate(Mat src, Mat dst, int rotateCode) {
        Core.rotate(src, dst, rotateCode);
    }
}
