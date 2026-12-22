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

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Optional;
import org.opencv.core.Core;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;
import org.photonvision.common.util.file.JacksonUtils;

/**
 * Applies the {@link ComputeConfig}: pins threads by role, sets OpenCV's thread count and picks the
 * {@link ImageOps} backend. With no config file every call is a no-op, matching upstream.
 */
public class ComputeManager {
    private static final Logger logger = new Logger(ComputeManager.class, LogGroup.General);
    public static final String CONFIG_FILE = "compute.json";

    private static ComputeManager instance;

    private final ComputeConfig config;
    private final CpuTopology topology;
    private final ThreadAffinity affinity;
    private final ImageOps imageOps;

    /**
     * CPUs the process may use, read once at construction (before any pinning), or empty if unknown.
     * A systemd {@code AllowedCPUs=} or {@code taskset} limits these; the stock Orange Pi image's
     * service allows only the A76 cores (4-7).
     */
    private final Optional<CpuSet> allowed;

    ComputeManager(ComputeConfig config, CpuTopology topology, ThreadAffinity affinity) {
        this.config = config;
        this.topology = topology;
        this.affinity = affinity;
        this.imageOps = selectImageOps(config.imageOps);
        this.allowed = affinity.isSupported() ? affinity.getForCurrentThread() : Optional.empty();
    }

    public static synchronized ComputeManager getInstance() {
        if (instance == null) {
            instance =
                    new ComputeManager(
                            new ComputeConfig(), CpuTopology.detect(), ThreadAffinity.forCurrentPlatform());
        }
        return instance;
    }

    /**
     * Loads {@code compute.json} from the config folder (defaults if absent or unreadable), applies
     * the OpenCV thread count and logs the result. Call once at startup, before cameras start.
     */
    public static synchronized ComputeManager initialize(Path configFolder) {
        ComputeConfig cfg = new ComputeConfig();
        Path file = configFolder.resolve(CONFIG_FILE);
        if (Files.exists(file)) {
            try {
                cfg = JacksonUtils.deserialize(file, ComputeConfig.class);
            } catch (Exception e) {
                logger.error("Couldn't read " + file + ", using defaults", e);
            }
        }
        instance = new ComputeManager(cfg, CpuTopology.detect(), ThreadAffinity.forCurrentPlatform());
        instance.applyOpenCvThreads();
        logger.info(instance.describe());
        return instance;
    }

    /** For tests: replace the singleton. */
    static synchronized void setInstance(ComputeManager m) {
        instance = m;
    }

    public ComputeConfig config() {
        return config;
    }

    public CpuTopology topology() {
        return topology;
    }

    public ImageOps imageOps() {
        return imageOps;
    }

    /**
     * The CPUs a role should run on, or empty for "don't pin". Unknown selections are logged and
     * treated as "default".
     */
    public Optional<CpuSet> resolve(ThreadRole role) {
        String sel = Optional.ofNullable(config.coresFor(role)).orElse("default").strip().toLowerCase();
        CpuSet set;
        switch (sel) {
            case "", "default" -> {
                return Optional.empty();
            }
            case "all" -> set = topology.all();
            case "big" -> set = topology.big();
            case "little" -> set = topology.isHeterogeneous() ? topology.little() : topology.all();
            default -> {
                try {
                    set = CpuSet.parse(sel);
                } catch (IllegalArgumentException e) {
                    logger.warn("Ignoring bad core selection '" + sel + "' for " + role);
                    return Optional.empty();
                }
                var present = topology.all().cpus();
                var keep = new java.util.TreeSet<>(set.cpus());
                keep.retainAll(present);
                if (keep.size() != set.size()) {
                    logger.warn(
                            "Core selection "
                                    + set
                                    + " for "
                                    + role
                                    + " includes CPUs not present ("
                                    + topology.all()
                                    + ")");
                }
                set = CpuSet.of(keep);
            }
        }
        if (allowed.isPresent() && !set.isEmpty()) {
            var keep = new java.util.TreeSet<>(set.cpus());
            keep.retainAll(allowed.get().cpus());
            if (keep.isEmpty()) {
                logger.warn(
                        "Core selection "
                                + set
                                + " for "
                                + role
                                + " is outside the CPUs this process may use ("
                                + allowed.get()
                                + ", e.g. from the service's AllowedCPUs); "
                                + role
                                + " not pinned");
                return Optional.empty();
            }
            if (keep.size() != set.size()) {
                logger.warn(
                        "Core selection "
                                + set
                                + " for "
                                + role
                                + " limited to the CPUs this process may use: "
                                + CpuSet.of(keep));
            }
            set = CpuSet.of(keep);
        }
        return set.isEmpty() ? Optional.empty() : Optional.of(set);
    }

    /** The CPUs this process may use, if known. */
    public Optional<CpuSet> allowedCpus() {
        return allowed;
    }

    /**
     * Pins the calling thread for its role. Returns the CPUs it was pinned to, or empty if the role
     * isn't pinned or pinning isn't supported.
     */
    public Optional<CpuSet> applyToCurrentThread(ThreadRole role) {
        var cpus = resolve(role);
        if (cpus.isEmpty()) return Optional.empty();
        if (!affinity.isSupported()) {
            logger.debug("Thread pinning not supported here; " + role + " not pinned");
            return Optional.empty();
        }
        if (affinity.setForCurrentThread(cpus.get())) {
            logger.debug(
                    "Pinned " + Thread.currentThread().getName() + " (" + role + ") to CPUs " + cpus.get());
            return cpus;
        }
        logger.warn("Couldn't pin " + Thread.currentThread().getName() + " to CPUs " + cpus.get());
        return Optional.empty();
    }

    void applyOpenCvThreads() {
        if (config.opencvThreads >= 0) {
            try {
                Core.setNumThreads(config.opencvThreads);
            } catch (Throwable t) {
                logger.warn("Couldn't set OpenCV thread count: " + t.getMessage());
            }
        }
    }

    static ImageOps selectImageOps(ImageOpsBackend backend) {
        if (backend == ImageOpsBackend.RGA) {
            logger.warn("RGA image operations aren't implemented yet; using the CPU");
        }
        return CpuImageOps.INSTANCE;
    }

    public String describe() {
        var sb = new StringBuilder("Compute: ").append(topology);
        for (var role : ThreadRole.values()) {
            sb.append(", ")
                    .append(role.name().toLowerCase())
                    .append('=')
                    .append(resolve(role).map(CpuSet::toString).orElse("unpinned"));
        }
        sb.append(", opencvThreads=")
                .append(config.opencvThreads < 0 ? "default" : config.opencvThreads);
        sb.append(", imageOps=").append(imageOps.name());
        sb.append(", pinning ").append(affinity.isSupported() ? "supported" : "unsupported");
        allowed.ifPresent(a -> sb.append(", process allowed CPUs ").append(a));
        return sb.toString();
    }
}
