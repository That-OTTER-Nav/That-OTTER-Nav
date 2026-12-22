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

package org.photonvision.vision.stereo;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Replays a stereo dataset in the EuRoC/ASL layout, the common format for VIO datasets (EuRoC,
 * TUM-VI; the Phase 4 datasets are converted to it):
 *
 * <pre>
 * root/cam0/data.csv     "#timestamp [ns],filename" then one line per frame
 * root/cam0/data/&lt;file&gt;
 * root/cam1/...           same for the right camera
 * </pre>
 *
 * Frames are returned as image paths with their (optionally perturbed) timestamps; decoding is left
 * to the caller so tests of sync logic don't need images. {@code root} may also be a {@code mav0}
 * folder.
 */
public final class EurocStereoReplay {
    private final List<TimestampedFrame<Path>> left;
    private final List<TimestampedFrame<Path>> right;

    private EurocStereoReplay(List<TimestampedFrame<Path>> left, List<TimestampedFrame<Path>> right) {
        this.left = List.copyOf(left);
        this.right = List.copyOf(right);
    }

    public static EurocStereoReplay load(Path root, TimingPerturbation faults) throws IOException {
        if (!Files.isDirectory(root.resolve("cam0")) && Files.isDirectory(root.resolve("mav0"))) {
            root = root.resolve("mav0");
        }
        Random rng = faults.newRandom();
        var l = readCamera(root.resolve("cam0"), 0, faults, rng);
        var r = readCamera(root.resolve("cam1"), faults.rightSkewNanos(), faults, rng);
        return new EurocStereoReplay(l, r);
    }

    private static List<TimestampedFrame<Path>> readCamera(
            Path cam, long skew, TimingPerturbation faults, Random rng) throws IOException {
        var out = new ArrayList<TimestampedFrame<Path>>();
        long seq = 0;
        for (String line : Files.readAllLines(cam.resolve("data.csv"))) {
            String s = line.strip();
            if (s.isEmpty() || s.startsWith("#")) continue;
            String[] parts = s.split(",", 2);
            if (parts.length != 2)
                throw new IOException("bad line in " + cam.resolve("data.csv") + ": " + line);
            long t;
            try {
                t = Long.parseLong(parts[0].strip());
            } catch (NumberFormatException e) {
                throw new IOException("bad timestamp in " + cam.resolve("data.csv") + ": " + line, e);
            }
            long thisSeq = seq++;
            // Draw both random numbers for every frame, so a frame's faults don't depend on drops.
            double drop = rng.nextDouble();
            double noise = rng.nextGaussian();
            if (drop < faults.dropProbability()) continue;
            long jitter = Math.round(noise * faults.jitterSigmaNanos());
            out.add(
                    new TimestampedFrame<>(
                            cam.resolve("data").resolve(parts[1].strip()), t + skew + jitter, thisSeq));
        }
        return out;
    }

    public List<TimestampedFrame<Path>> left() {
        return left;
    }

    public List<TimestampedFrame<Path>> right() {
        return right;
    }

    /**
     * Feeds both streams to a synchronizer in host arrival order (merged by timestamp; jitter can
     * reorder a side's frames, which the synchronizer counts as out of order) and returns the pairs.
     */
    public List<StereoPair<Path>> replayInto(StereoSynchronizer<Path> sync) {
        var pairs = new ArrayList<StereoPair<Path>>();
        int i = 0, j = 0;
        while (i < left.size() || j < right.size()) {
            boolean takeLeft =
                    j >= right.size()
                            || (i < left.size() && left.get(i).captureNanos() <= right.get(j).captureNanos());
            if (takeLeft) pairs.addAll(sync.offer(StereoSide.LEFT, left.get(i++)));
            else pairs.addAll(sync.offer(StereoSide.RIGHT, right.get(j++)));
        }
        return pairs;
    }

    /** Writes a synthetic EuRoC-layout stereo stream (timestamps only, empty image files). */
    public static void writeSynthetic(
            Path root, int frames, double fps, long startNanos, long rightOffsetNanos)
            throws IOException {
        long period = Math.round(1e9 / fps);
        for (String cam : new String[] {"cam0", "cam1"}) {
            Files.createDirectories(root.resolve(cam).resolve("data"));
            var sb = new StringBuilder("#timestamp [ns],filename\n");
            for (int k = 0; k < frames; k++) {
                long t = startNanos + k * period + (cam.equals("cam1") ? rightOffsetNanos : 0);
                sb.append(t).append(',').append(t).append(".png\n");
            }
            Files.writeString(root.resolve(cam).resolve("data.csv"), sb.toString());
        }
    }
}
