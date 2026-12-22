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

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.photonvision.common.LoadJNI;

/** The CPU backend must give exactly what the OpenCV calls it replaced gave. */
public class ImageOpsTest {
    static Mat src;

    @BeforeAll
    public static void init() {
        LoadJNI.loadLibraries();
        src = new Mat(97, 131, CvType.CV_8UC3);
        Core.randu(src, 0, 256);
    }

    static void assertSameMat(Mat expected, Mat actual) {
        assertEquals(expected.size(), actual.size());
        assertEquals(expected.type(), actual.type());
        var diff = new Mat();
        Core.absdiff(expected, actual, diff);
        assertEquals(
                0.0,
                Core.sumElems(diff).val[0]
                        + Core.sumElems(diff).val[1]
                        + Core.sumElems(diff).val[2]
                        + Core.sumElems(diff).val[3]);
    }

    @Test
    public void resizeMatchesOpenCv() {
        var ops = CpuImageOps.INSTANCE;
        for (int interp : new int[] {Imgproc.INTER_LINEAR, Imgproc.INTER_NEAREST, Imgproc.INTER_AREA}) {
            var a = new Mat();
            var b = new Mat();
            Imgproc.resize(src, a, new Size(65, 48), 0, 0, interp);
            ops.resize(src, b, new Size(65, 48), interp);
            assertSameMat(a, b);
        }
        // In place, as ResizeImagePipe does; INTER_LINEAR is Imgproc.resize's default.
        var a = src.clone();
        var b = src.clone();
        Imgproc.resize(a, a, new Size(43, 32));
        ops.resize(b, b, new Size(43, 32), Imgproc.INTER_LINEAR);
        assertSameMat(a, b);
    }

    @Test
    public void cvtColorMatchesOpenCv() {
        for (int code : new int[] {Imgproc.COLOR_BGR2GRAY, Imgproc.COLOR_BGR2HSV}) {
            var a = new Mat();
            var b = new Mat();
            Imgproc.cvtColor(src, a, code, 3);
            CpuImageOps.INSTANCE.cvtColor(src, b, code, 3);
            assertSameMat(a, b);
        }
    }

    @Test
    public void rotateMatchesOpenCv() {
        for (int code :
                new int[] {Core.ROTATE_90_CLOCKWISE, Core.ROTATE_180, Core.ROTATE_90_COUNTERCLOCKWISE}) {
            var a = new Mat();
            var b = new Mat();
            Core.rotate(src, a, code);
            CpuImageOps.INSTANCE.rotate(src, b, code);
            assertSameMat(a, b);
        }
    }

    @Test
    public void defaultBackendIsCpu() {
        assertSame(CpuImageOps.INSTANCE, ImageOps.get());
        assertEquals("cpu", ImageOps.get().name());
    }
}
