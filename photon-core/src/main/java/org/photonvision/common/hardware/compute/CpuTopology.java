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

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.TreeSet;

/**
 * The CPU cores of this machine and which are "big" (fast) or "LITTLE" (efficient), read from Linux
 * sysfs. On the RK3588/RK3588S, CPUs 0-3 are Cortex-A55 and 4-7 are Cortex-A76.
 *
 * <p>Cores are ranked by {@code cpu_capacity} when the kernel provides it (arm64 big.LITTLE), else
 * by {@code cpufreq/cpuinfo_max_freq}. Cores at or above the midpoint between the slowest and
 * fastest rank are big. If every core ranks the same, or nothing can be read (x86, Windows, macOS,
 * containers without sysfs), the topology is uniform: every core is "big" and the LITTLE set is
 * empty.
 */
public final class CpuTopology {
    /** One CPU core. A rank of 0 means unknown. */
    public record Core(int id, long rank, Optional<String> partName) {}

    private final List<Core> cores;
    private final CpuSet big;
    private final CpuSet little;

    CpuTopology(List<Core> cores) {
        this.cores = List.copyOf(cores);
        long max = cores.stream().mapToLong(Core::rank).max().orElse(0);
        long min = cores.stream().mapToLong(Core::rank).min().orElse(0);
        // Split at the midpoint, so clusters of the same core type with slightly different
        // capacities (binning, e.g. 1024 vs 1020 on some RK3588 boards) stay together.
        double split = (min + max) / 2.0;
        var b = new TreeSet<Integer>();
        var l = new TreeSet<Integer>();
        for (var c : cores) {
            if (max == min || c.rank() >= split) b.add(c.id());
            else l.add(c.id());
        }
        this.big = CpuSet.of(b);
        this.little = CpuSet.of(l);
    }

    /** The topology of this machine. */
    public static CpuTopology detect() {
        return fromSysfs(Path.of("/sys/devices/system/cpu"), Path.of("/proc/cpuinfo"));
    }

    /**
     * Reads a sysfs CPU directory ({@code /sys/devices/system/cpu}) and optionally a cpuinfo file for
     * core names. Missing files are tolerated; tests pass fixture directories.
     */
    public static CpuTopology fromSysfs(Path cpuDir, Path cpuinfo) {
        CpuSet ids =
                readCpuList(cpuDir.resolve("present"))
                        .or(() -> readCpuList(cpuDir.resolve("possible")))
                        .orElseGet(CpuTopology::fallbackIds);
        List<String> parts = readParts(cpuinfo);
        var cores = new ArrayList<Core>();
        boolean anyCapacity = false;
        for (int id : ids.cpus()) {
            if (readLong(cpuDir.resolve("cpu" + id).resolve("cpu_capacity")).isPresent()) {
                anyCapacity = true;
            }
        }
        for (int id : ids.cpus()) {
            Path c = cpuDir.resolve("cpu" + id);
            long rank =
                    anyCapacity
                            ? readLong(c.resolve("cpu_capacity")).orElse(0L)
                            : readLong(c.resolve("cpufreq").resolve("cpuinfo_max_freq")).orElse(0L);
            Optional<String> part =
                    id < parts.size() ? Optional.ofNullable(parts.get(id)) : Optional.empty();
            cores.add(new Core(id, rank, part));
        }
        return new CpuTopology(cores);
    }

    private static CpuSet fallbackIds() {
        int n = Runtime.getRuntime().availableProcessors();
        var s = new TreeSet<Integer>();
        for (int i = 0; i < n; i++) s.add(i);
        return CpuSet.of(s);
    }

    private static Optional<CpuSet> readCpuList(Path p) {
        try {
            return Optional.of(CpuSet.parse(Files.readString(p))).filter(s -> !s.isEmpty());
        } catch (IOException | IllegalArgumentException e) {
            return Optional.empty();
        }
    }

    private static Optional<Long> readLong(Path p) {
        try {
            return Optional.of(Long.parseLong(Files.readString(p).strip()));
        } catch (IOException | NumberFormatException e) {
            return Optional.empty();
        }
    }

    /** ARM "CPU part" values per processor from /proc/cpuinfo, named where known. */
    private static List<String> readParts(Path cpuinfo) {
        var out = new ArrayList<String>();
        List<String> lines;
        try {
            lines = Files.readAllLines(cpuinfo);
        } catch (IOException e) {
            return out;
        }
        int current = -1;
        for (String line : lines) {
            int colon = line.indexOf(':');
            if (colon < 0) continue;
            String key = line.substring(0, colon).strip();
            String value = line.substring(colon + 1).strip();
            if (key.equals("processor")) {
                try {
                    current = Integer.parseInt(value);
                } catch (NumberFormatException e) {
                    current = -1;
                }
            } else if (key.equals("CPU part") && current >= 0) {
                while (out.size() <= current) out.add(null);
                out.set(current, armPartName(value));
            }
        }
        return out;
    }

    static String armPartName(String part) {
        return switch (part.toLowerCase()) {
            case "0xd03" -> "Cortex-A53";
            case "0xd05" -> "Cortex-A55";
            case "0xd08" -> "Cortex-A72";
            case "0xd0b" -> "Cortex-A76";
            case "0xd0d" -> "Cortex-A77";
            case "0xd41" -> "Cortex-A78";
            default -> part;
        };
    }

    public List<Core> cores() {
        return cores;
    }

    /** All cores. */
    public CpuSet all() {
        var s = new TreeSet<Integer>();
        for (var c : cores) s.add(c.id());
        return CpuSet.of(s);
    }

    /** The fastest cores; every core on a uniform machine. */
    public CpuSet big() {
        return big;
    }

    /** The slower cores; empty on a uniform machine. */
    public CpuSet little() {
        return little;
    }

    public boolean isHeterogeneous() {
        return !little.isEmpty();
    }

    @Override
    public String toString() {
        return "CpuTopology[big=" + big + ", little=" + little + "]";
    }
}
