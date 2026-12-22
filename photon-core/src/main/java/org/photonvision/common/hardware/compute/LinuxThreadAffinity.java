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

import com.sun.jna.LastErrorException;
import com.sun.jna.Library;
import com.sun.jna.Native;
import com.sun.jna.NativeLong;
import java.util.Optional;
import java.util.TreeSet;

/**
 * Thread pinning through glibc's {@code sched_setaffinity}, called via JNA (already on the
 * classpath through OSHI). With pid 0 the call applies to the calling thread only.
 */
public final class LinuxThreadAffinity implements ThreadAffinity {
    /** Bytes in glibc's cpu_set_t (CPU_SETSIZE 1024 bits). */
    static final int CPU_SET_BYTES = 128;

    interface CLib extends Library {
        int sched_setaffinity(int pid, NativeLong cpusetsize, byte[] mask) throws LastErrorException;

        int sched_getaffinity(int pid, NativeLong cpusetsize, byte[] mask) throws LastErrorException;
    }

    private final CLib libc;

    private LinuxThreadAffinity(CLib libc) {
        this.libc = libc;
    }

    /** Empty if libc or JNA can't be loaded. */
    static Optional<ThreadAffinity> create() {
        try {
            return Optional.of(new LinuxThreadAffinity(Native.load("c", CLib.class)));
        } catch (Throwable t) {
            return Optional.empty();
        }
    }

    static byte[] toMask(CpuSet cpus) {
        byte[] mask = new byte[CPU_SET_BYTES];
        for (int c : cpus.cpus()) {
            if (c >= CPU_SET_BYTES * 8) throw new IllegalArgumentException("CPU index too large: " + c);
            mask[c / 8] |= (byte) (1 << (c % 8));
        }
        return mask;
    }

    static CpuSet fromMask(byte[] mask) {
        var s = new TreeSet<Integer>();
        for (int i = 0; i < mask.length * 8; i++) {
            if ((mask[i / 8] & (1 << (i % 8))) != 0) s.add(i);
        }
        return CpuSet.of(s);
    }

    @Override
    public boolean isSupported() {
        return true;
    }

    @Override
    public boolean setForCurrentThread(CpuSet cpus) {
        if (cpus.isEmpty()) return false;
        try {
            return libc.sched_setaffinity(0, new NativeLong(CPU_SET_BYTES), toMask(cpus)) == 0;
        } catch (LastErrorException | IllegalArgumentException e) {
            return false;
        }
    }

    @Override
    public Optional<CpuSet> getForCurrentThread() {
        byte[] mask = new byte[CPU_SET_BYTES];
        try {
            if (libc.sched_getaffinity(0, new NativeLong(CPU_SET_BYTES), mask) != 0)
                return Optional.empty();
        } catch (LastErrorException e) {
            return Optional.empty();
        }
        return Optional.of(fromMask(mask));
    }
}
