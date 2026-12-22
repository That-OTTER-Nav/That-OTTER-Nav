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

import org.opencv.core.Mat;
import org.opencv.core.Size;

/**
 * Image operations that a 2D accelerator (Rockchip RGA) can do. Pipes call these instead of OpenCV
 * directly so a hardware backend can be dropped in while x86, emulation and the board share one
 * code path. Arguments follow the OpenCV calls they replace.
 */
public interface ImageOps {
    String name();

    /** Imgproc.resize. */
    void resize(Mat src, Mat dst, Size size, int interpolation);

    /** Imgproc.cvtColor. */
    void cvtColor(Mat src, Mat dst, int code, int dstChannels);

    /** Core.rotate. */
    void rotate(Mat src, Mat dst, int rotateCode);

    /** The backend selected by the compute config. */
    static ImageOps get() {
        return ComputeManager.getInstance().imageOps();
    }
}
