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

import com.fasterxml.jackson.annotation.JsonIgnoreProperties;

/**
 * Compute settings, read from {@code photonvision_config/compute.json} when that file exists. The
 * defaults leave everything as upstream PhotonVision does: no thread pinning, OpenCV's own thread
 * count, CPU image operations.
 *
 * <p>Core selections are "default" (don't pin), "big", "little", "all", or an explicit list such as
 * "4-7" or "0,2". On a machine without LITTLE cores, "little" falls back to all cores.
 *
 * <p>Example for an Orange Pi 5B, vision on the A76 cores and housekeeping on the A55 cores:
 *
 * <pre>{"visionCores": "big", "vioCores": "big", "backgroundCores": "little"}</pre>
 */
@JsonIgnoreProperties(ignoreUnknown = true)
public class ComputeConfig {
    public String visionCores = "default";
    public String vioCores = "default";
    public String backgroundCores = "default";

    /** OpenCV's worker thread count (cv::setNumThreads); -1 leaves OpenCV's default. */
    public int opencvThreads = -1;

    /** Backend for resize, color conversion and rotation. */
    public ImageOpsBackend imageOps = ImageOpsBackend.CPU;

    public String coresFor(ThreadRole role) {
        return switch (role) {
            case VISION -> visionCores;
            case VIO -> vioCores;
            case BACKGROUND -> backgroundCores;
        };
    }
}
