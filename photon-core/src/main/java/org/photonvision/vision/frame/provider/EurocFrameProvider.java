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

package org.photonvision.vision.frame.provider;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import org.opencv.core.Mat;
import org.opencv.imgcodecs.Imgcodecs;
import org.photonvision.common.util.math.MathUtils;
import org.photonvision.vision.calibration.CameraCalibrationCoefficients;
import org.photonvision.vision.frame.FrameStaticProperties;
import org.photonvision.vision.opencv.CVMat;
import org.photonvision.vision.stereo.TimestampedFrame;
import org.photonvision.vision.vio.EurocPlayback;

/**
 * Plays one camera of a recording in the EuRoC layout as if it were live: at its own pace, over and
 * over, skipping images when the pipeline is slower. For test mode.
 */
public class EurocFrameProvider extends CpuImageProcessor {
    private final Path folder;
    private final List<TimestampedFrame<Path>> images;
    private final EurocPlayback playback;
    private final FrameStaticProperties properties;
    private int next = 0;
    private long lap = 0;

    /**
     * @param folder the camera's folder, holding data.csv and data/
     */
    public EurocFrameProvider(Path folder, double fov, CameraCalibrationCoefficients calibration) {
        this.folder = folder;
        try {
            playback = EurocPlayback.of(folder.getParent());
            images = playback.images(folder.getFileName().toString());
        } catch (IOException e) {
            throw new RuntimeException("Cannot read the recording " + folder, e);
        }
        if (images.isEmpty()) throw new RuntimeException("No images in " + folder);
        var first = Imgcodecs.imread(images.get(0).payload().toString());
        if (first.empty()) throw new RuntimeException("Cannot read " + images.get(0).payload());
        properties = new FrameStaticProperties(first.width(), first.height(), fov, calibration);
        first.release();
    }

    @Override
    CapturedFrame getInputMat() {
        long now = MathUtils.wpiNanoTime();
        // The newest image taken by now, or else the next one to come
        while (due(next + 1, lap) <= now) advance();
        long taken = due(next, lap);
        if (taken > now) {
            try {
                Thread.sleep((taken - now) / 1_000_000, (int) ((taken - now) % 1_000_000));
            } catch (InterruptedException e) {
                // VisionRunner stops on the flag
                Thread.currentThread().interrupt();
            }
        }
        Mat image = Imgcodecs.imread(images.get(next).payload().toString());
        advance();
        return new CapturedFrame(new CVMat(image), properties, taken);
    }

    private long due(int index, long inLap) {
        return index < images.size()
                ? playback.toLocal(images.get(index).captureNanos(), inLap)
                : playback.toLocal(images.get(0).captureNanos(), inLap + 1);
    }

    private void advance() {
        if (++next >= images.size()) {
            next = 0;
            lap++;
        }
    }

    @Override
    public String getName() {
        return "EurocFrameProvider - " + folder;
    }

    @Override
    public void release() {}

    @Override
    public boolean checkCameraConnected() {
        return true;
    }

    @Override
    public boolean isConnected() {
        return true;
    }

    @Override
    public boolean hasConnected() {
        return true;
    }
}
