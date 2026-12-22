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
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;

public class LinuxThreadAffinityTest {
    @Test
    public void maskEncoding() {
        var set = CpuSet.parse("0,3-4,9,1023");
        byte[] mask = LinuxThreadAffinity.toMask(set);
        assertEquals(LinuxThreadAffinity.CPU_SET_BYTES, mask.length);
        assertEquals(0b00011001, mask[0]);
        assertEquals(0b00000010, mask[1]);
        assertEquals((byte) 0x80, mask[127]);
        assertEquals(set, LinuxThreadAffinity.fromMask(mask));
        assertThrows(IllegalArgumentException.class, () -> LinuxThreadAffinity.toMask(CpuSet.of(1024)));
    }

    @Test
    public void nonLinuxIsNoOp() {
        assumeTrue(!System.getProperty("os.name").toLowerCase().contains("linux"));
        var a = ThreadAffinity.forCurrentPlatform();
        assertFalse(a.isSupported());
        assertFalse(a.setForCurrentThread(CpuSet.of(0)));
    }

    /** Pins a fresh thread for real; runs on Linux only (the container test jobs). */
    @Test
    public void pinsAThreadOnLinux() throws Exception {
        assumeTrue(System.getProperty("os.name").toLowerCase().contains("linux"));
        var a = ThreadAffinity.forCurrentPlatform();
        assertTrue(a.isSupported());
        var before = a.getForCurrentThread().orElseThrow();
        int target = before.cpus().last();

        var seen = new AtomicReference<CpuSet>();
        var ok = new AtomicReference<Boolean>();
        var t =
                new Thread(
                        () -> {
                            ok.set(a.setForCurrentThread(CpuSet.of(target)));
                            seen.set(a.getForCurrentThread().orElse(null));
                        });
        t.start();
        t.join();
        assertTrue(ok.get());
        assertEquals(CpuSet.of(target), seen.get());
        // Only that thread was pinned.
        assertEquals(before, a.getForCurrentThread().orElseThrow());
        assertFalse(a.setForCurrentThread(CpuSet.of()), "empty set is rejected");
    }
}
