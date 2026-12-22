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

package org.photonvision.vision.pipeline;

import com.fasterxml.jackson.annotation.JsonTypeName;
import java.util.Objects;
import org.photonvision.common.util.numbers.DoubleCouple;
import org.photonvision.vision.processes.PipelineManager;

@JsonTypeName("DriverModePipelineSettings")
public class DriverModePipelineSettings extends CVPipelineSettings {
    public DoubleCouple offsetPoint = new DoubleCouple();
    public boolean crosshair = true;

    public DriverModePipelineSettings() {
        super();
        pipelineNickname = "Driver Mode";
        pipelineIndex = PipelineManager.DRIVERMODE_INDEX;
        pipelineType = PipelineType.DriverMode;
        inputShouldShow = true;
        cameraAutoExposure = true;
    }

    // photonvision-vio: equals/hashCode cover every persisted field (see
    // PipelineSettingsRoundTripTest).
    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (!super.equals(o)) return false;
        DriverModePipelineSettings that = (DriverModePipelineSettings) o;
        return Objects.equals(offsetPoint, that.offsetPoint)
                && Objects.equals(crosshair, that.crosshair);
    }

    @Override
    public int hashCode() {
        return Objects.hash(super.hashCode(), offsetPoint, crosshair);
    }
}
