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

/** Which implementation of {@link ImageOps} to use. */
public enum ImageOpsBackend {
    /** OpenCV on the CPU. Available everywhere; upstream behavior. */
    CPU,
    /**
     * Rockchip RGA 2D accelerator (RK3588). Not implemented yet: selecting it falls back to CPU with
     * a warning, so x86 and emulation run the same code path as the board.
     */
    RGA,
    /** The best available backend for this platform; today always CPU. */
    AUTO
}
