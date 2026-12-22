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

import java.util.Optional;

/** Pins the calling thread to a set of CPUs. */
public interface ThreadAffinity {
    /** Whether pinning works on this platform. */
    boolean isSupported();

    /** Restricts the calling thread to these CPUs. Returns false if that failed. */
    boolean setForCurrentThread(CpuSet cpus);

    /** The CPUs the calling thread may run on, if that can be read. */
    Optional<CpuSet> getForCurrentThread();

    /** The implementation for this platform: Linux sched_setaffinity, otherwise a no-op. */
    static ThreadAffinity forCurrentPlatform() {
        if (System.getProperty("os.name", "").toLowerCase().contains("linux")) {
            var linux = LinuxThreadAffinity.create();
            if (linux.isPresent()) return linux.get();
        }
        return NoopThreadAffinity.INSTANCE;
    }
}
