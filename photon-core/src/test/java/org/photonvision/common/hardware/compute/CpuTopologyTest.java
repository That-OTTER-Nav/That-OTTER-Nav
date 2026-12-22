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

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Topology from fixture sysfs trees, so no particular machine is needed. */
public class CpuTopologyTest {
    @TempDir Path tmp;

    /** Writes a fake /sys/devices/system/cpu. capacity or freq may be null to omit that file. */
    private Path sysfs(String present, long[] capacity, long[] freq) throws IOException {
        Path cpu = tmp.resolve("cpu");
        Files.createDirectories(cpu);
        Files.writeString(cpu.resolve("present"), present + "\n");
        for (int i : CpuSet.parse(present).cpus()) {
            Path c = cpu.resolve("cpu" + i);
            Files.createDirectories(c.resolve("cpufreq"));
            if (capacity != null) Files.writeString(c.resolve("cpu_capacity"), capacity[i] + "\n");
            if (freq != null) Files.writeString(c.resolve("cpufreq/cpuinfo_max_freq"), freq[i] + "\n");
        }
        return cpu;
    }

    private Path cpuinfo(String... parts) throws IOException {
        var sb = new StringBuilder();
        for (int i = 0; i < parts.length; i++) {
            sb.append("processor\t: ")
                    .append(i)
                    .append("\nBogoMIPS\t: 48.00\nCPU part\t: ")
                    .append(parts[i])
                    .append("\n\n");
        }
        Path p = tmp.resolve("cpuinfo");
        Files.writeString(p, sb.toString());
        return p;
    }

    @Test
    public void rk3588sBigLittle() throws IOException {
        // Orange Pi 5B: 4x Cortex-A55 @1.8 GHz (cpu0-3), 4x Cortex-A76 @2.4 GHz in two clusters.
        Path cpu =
                sysfs(
                        "0-7",
                        new long[] {414, 414, 414, 414, 1024, 1024, 1024, 1024},
                        new long[] {1800000, 1800000, 1800000, 1800000, 2352000, 2352000, 2352000, 2352000});
        var t =
                CpuTopology.fromSysfs(
                        cpu, cpuinfo("0xd05", "0xd05", "0xd05", "0xd05", "0xd0b", "0xd0b", "0xd0b", "0xd0b"));
        assertEquals(CpuSet.parse("4-7"), t.big());
        assertEquals(CpuSet.parse("0-3"), t.little());
        assertEquals(CpuSet.parse("0-7"), t.all());
        assertTrue(t.isHeterogeneous());
        assertEquals("Cortex-A55", t.cores().get(0).partName().orElseThrow());
        assertEquals("Cortex-A76", t.cores().get(7).partName().orElseThrow());
    }

    @Test
    public void binnedBigClustersStayTogether() throws IOException {
        Path cpu = sysfs("0-7", new long[] {414, 414, 414, 414, 1020, 1020, 1024, 1024}, null);
        var t = CpuTopology.fromSysfs(cpu, tmp.resolve("none"));
        assertEquals(CpuSet.parse("4-7"), t.big());
        assertEquals(CpuSet.parse("0-3"), t.little());
    }

    @Test
    public void frequencyUsedWithoutCapacity() throws IOException {
        Path cpu =
                sysfs("0-5", null, new long[] {1400000, 1400000, 1400000, 1400000, 2000000, 2000000});
        var t = CpuTopology.fromSysfs(cpu, tmp.resolve("none"));
        assertEquals(CpuSet.parse("4-5"), t.big());
        assertEquals(CpuSet.parse("0-3"), t.little());
    }

    @Test
    public void uniformCoresAreAllBig() throws IOException {
        // Raspberry Pi 5: 4x Cortex-A76, same capacity.
        Path cpu = sysfs("0-3", new long[] {1024, 1024, 1024, 1024}, null);
        var t = CpuTopology.fromSysfs(cpu, tmp.resolve("none"));
        assertEquals(CpuSet.parse("0-3"), t.big());
        assertTrue(t.little().isEmpty());
        assertFalse(t.isHeterogeneous());
    }

    @Test
    public void nothingReadableFallsBackToUniform() throws IOException {
        // x86 container: present exists, no capacity or frequency files.
        Path cpu = sysfs("0-3", null, null);
        var t = CpuTopology.fromSysfs(cpu, tmp.resolve("none"));
        assertEquals(CpuSet.parse("0-3"), t.big());
        assertFalse(t.isHeterogeneous());

        // No sysfs at all (Windows, macOS): one core per available processor.
        var none = CpuTopology.fromSysfs(tmp.resolve("missing"), tmp.resolve("none"));
        assertEquals(Runtime.getRuntime().availableProcessors(), none.all().size());
        assertFalse(none.isHeterogeneous());
    }

    @Test
    public void detectWorksOnThisMachine() {
        var t = CpuTopology.detect();
        assertFalse(t.all().isEmpty());
        assertFalse(t.big().isEmpty());
    }
}
