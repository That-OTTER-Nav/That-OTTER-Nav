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

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

public class ComputeManagerTest {
    static final CpuTopology RK3588 =
            new CpuTopology(
                    List.of(
                            new CpuTopology.Core(0, 414, Optional.empty()),
                            new CpuTopology.Core(1, 414, Optional.empty()),
                            new CpuTopology.Core(2, 414, Optional.empty()),
                            new CpuTopology.Core(3, 414, Optional.empty()),
                            new CpuTopology.Core(4, 1024, Optional.empty()),
                            new CpuTopology.Core(5, 1024, Optional.empty()),
                            new CpuTopology.Core(6, 1024, Optional.empty()),
                            new CpuTopology.Core(7, 1024, Optional.empty())));
    static final CpuTopology UNIFORM4 =
            new CpuTopology(
                    List.of(
                            new CpuTopology.Core(0, 0, Optional.empty()),
                            new CpuTopology.Core(1, 0, Optional.empty()),
                            new CpuTopology.Core(2, 0, Optional.empty()),
                            new CpuTopology.Core(3, 0, Optional.empty())));

    /** Records pin requests instead of making them. */
    static class FakeAffinity implements ThreadAffinity {
        final boolean supported;
        final List<CpuSet> calls = new ArrayList<>();

        final Optional<CpuSet> allowed;

        FakeAffinity(boolean supported) {
            this(supported, Optional.empty());
        }

        FakeAffinity(boolean supported, Optional<CpuSet> allowed) {
            this.supported = supported;
            this.allowed = allowed;
        }

        public boolean isSupported() {
            return supported;
        }

        public boolean setForCurrentThread(CpuSet cpus) {
            calls.add(cpus);
            return supported;
        }

        public Optional<CpuSet> getForCurrentThread() {
            return allowed;
        }
    }

    @AfterEach
    public void reset() {
        ComputeManager.setInstance(null);
    }

    private static ComputeConfig cfg(String vision, String vio, String bg) {
        var c = new ComputeConfig();
        c.visionCores = vision;
        c.vioCores = vio;
        c.backgroundCores = bg;
        return c;
    }

    @Test
    public void defaultsPinNothing() {
        var aff = new FakeAffinity(true);
        var m = new ComputeManager(new ComputeConfig(), RK3588, aff);
        for (var role : ThreadRole.values()) {
            assertTrue(m.resolve(role).isEmpty(), role.name());
            assertTrue(m.applyToCurrentThread(role).isEmpty());
        }
        assertTrue(aff.calls.isEmpty(), "default config must not touch affinity (upstream behavior)");
        assertSame(CpuImageOps.INSTANCE, m.imageOps());
    }

    @Test
    public void namedSelectionsOnBigLittle() {
        var aff = new FakeAffinity(true);
        var m = new ComputeManager(cfg("big", "all", "little"), RK3588, aff);
        assertEquals(Optional.of(CpuSet.parse("4-7")), m.applyToCurrentThread(ThreadRole.VISION));
        assertEquals(Optional.of(CpuSet.parse("0-7")), m.applyToCurrentThread(ThreadRole.VIO));
        assertEquals(Optional.of(CpuSet.parse("0-3")), m.applyToCurrentThread(ThreadRole.BACKGROUND));
        assertEquals(List.of(CpuSet.parse("4-7"), CpuSet.parse("0-7"), CpuSet.parse("0-3")), aff.calls);
    }

    /** The stock Orange Pi image's service runs with AllowedCPUs=4-7 (the A76 cores). */
    @Test
    public void selectionsStayWithinTheProcessAllowedCpus() {
        var aff = new FakeAffinity(true, Optional.of(CpuSet.parse("4-7")));
        var m = new ComputeManager(cfg("big", "2-5", "little"), RK3588, aff);
        assertEquals(Optional.of(CpuSet.parse("4-7")), m.allowedCpus());
        assertEquals(Optional.of(CpuSet.parse("4-7")), m.applyToCurrentThread(ThreadRole.VISION));
        // Partly allowed: limited to the allowed part.
        assertEquals(Optional.of(CpuSet.parse("4-5")), m.applyToCurrentThread(ThreadRole.VIO));
        // Entirely outside (the A55s): left unpinned rather than failing in sched_setaffinity.
        assertEquals(Optional.empty(), m.applyToCurrentThread(ThreadRole.BACKGROUND));
        assertEquals(List.of(CpuSet.parse("4-7"), CpuSet.parse("4-5")), aff.calls);
        assertTrue(m.describe().contains("process allowed CPUs 4-7"), m.describe());
    }

    @Test
    public void littleFallsBackToAllOnUniformMachines() {
        var m = new ComputeManager(cfg("big", "default", "little"), UNIFORM4, new FakeAffinity(true));
        assertEquals(Optional.of(CpuSet.parse("0-3")), m.resolve(ThreadRole.VISION));
        assertEquals(Optional.of(CpuSet.parse("0-3")), m.resolve(ThreadRole.BACKGROUND));
    }

    @Test
    public void explicitListsAreClippedToPresentCpus() {
        var m = new ComputeManager(cfg("6-7", "2,9", "12-15"), RK3588, new FakeAffinity(true));
        assertEquals(Optional.of(CpuSet.parse("6-7")), m.resolve(ThreadRole.VISION));
        assertEquals(Optional.of(CpuSet.parse("2")), m.resolve(ThreadRole.VIO));
        assertTrue(m.resolve(ThreadRole.BACKGROUND).isEmpty(), "no present CPUs: don't pin");
    }

    @Test
    public void badSelectionsAreIgnored() {
        var aff = new FakeAffinity(true);
        var m = new ComputeManager(cfg("fast", " BIG ", null), RK3588, aff);
        assertTrue(m.resolve(ThreadRole.VISION).isEmpty());
        assertEquals(
                Optional.of(CpuSet.parse("4-7")), m.resolve(ThreadRole.VIO), "case and whitespace ignored");
        assertTrue(m.resolve(ThreadRole.BACKGROUND).isEmpty());
    }

    @Test
    public void unsupportedPinningIsANoOp() {
        var aff = new FakeAffinity(false);
        var m = new ComputeManager(cfg("big", "big", "big"), RK3588, aff);
        assertTrue(m.applyToCurrentThread(ThreadRole.VISION).isEmpty());
        assertTrue(aff.calls.isEmpty());
        assertTrue(m.describe().contains("pinning unsupported"));
    }

    @Test
    public void rgaFallsBackToCpu() {
        var c = new ComputeConfig();
        c.imageOps = ImageOpsBackend.RGA;
        assertSame(
                CpuImageOps.INSTANCE, new ComputeManager(c, RK3588, new FakeAffinity(true)).imageOps());
        c.imageOps = ImageOpsBackend.AUTO;
        assertSame(
                CpuImageOps.INSTANCE, new ComputeManager(c, RK3588, new FakeAffinity(true)).imageOps());
    }

    @Test
    public void initializeReadsConfigFile(@TempDir Path dir) throws Exception {
        assertEquals(
                "default", ComputeManager.initialize(dir).config().visionCores, "no file: defaults");
        Files.writeString(
                dir.resolve(ComputeManager.CONFIG_FILE),
                "{\"visionCores\": \"big\", \"backgroundCores\": \"0-1\", \"imageOps\": \"RGA\", \"futureKey\": 1}");
        var m = ComputeManager.initialize(dir);
        assertEquals("big", m.config().visionCores);
        assertEquals("0-1", m.config().backgroundCores);
        assertEquals(ImageOpsBackend.RGA, m.config().imageOps);
        assertSame(m, ComputeManager.getInstance());

        Files.writeString(dir.resolve(ComputeManager.CONFIG_FILE), "{not json");
        assertEquals(
                "default", ComputeManager.initialize(dir).config().visionCores, "unreadable: defaults");
    }
}
