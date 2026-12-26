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

package org.photonvision.vision.camera;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.configuration.CameraConfiguration;
import org.photonvision.common.util.TestUtils;

public class FileVisionSourceTest {
    @BeforeAll
    public static void load() {
        assertTrue(LoadJNI.loadLibraries());
    }

    /** As starting a calibration does. */
    @Test
    public void selectsItsVideoMode() {
        String path =
                TestUtils.getWPIImagePath(TestUtils.WPI2019Image.kCargoStraightDark72in, false).toString();
        var source =
                new FileVisionSource(new CameraConfiguration(PVCameraInfo.fromFileInfo(path, "file")));
        var settables = source.getSettables();
        assertEquals(1, settables.getAllVideoModes().size());
        settables.setVideoModeIndex(0);
        assertEquals(settables.getAllVideoModes().get(0), settables.getCurrentVideoMode());
        source.release();
    }
}
