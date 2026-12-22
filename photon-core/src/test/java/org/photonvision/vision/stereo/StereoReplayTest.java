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

import static org.junit.jupiter.api.Assertions.*;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Sync behavior on replayed streams with injected timing faults: jitter, constant skew, drops and
 * reordering. Every case checks that no pair exceeds the tolerance and that every frame is either
 * paired or counted as dropped.
 */
public class StereoReplayTest {
    static final long US = 1_000, MS = 1_000_000;
    static final int N = 600; // 10 s at 60 FPS
    @TempDir Path root;

    private EurocStereoReplay replay(double fps, long rightOffset, TimingPerturbation faults)
            throws IOException {
        EurocStereoReplay.writeSynthetic(root, N, fps, 1_000_000_000L, rightOffset);
        return EurocStereoReplay.load(root, faults);
    }

    private static StereoSyncStats check(
            EurocStereoReplay r, List<StereoPair<Path>> pairs, StereoSynchronizer<Path> s) {
        s.flush();
        var st = s.stats();
        for (var p : pairs) {
            assertTrue(
                    Math.abs(p.skewNanos()) <= s.config().toleranceNanos(),
                    "pair over tolerance: " + p.skewNanos());
        }
        assertEquals(pairs.size(), st.pairs());
        assertEquals(r.left().size(), st.pairs() + st.droppedLeft(), "every left frame accounted for");
        assertEquals(
                r.right().size(), st.pairs() + st.droppedRight(), "every right frame accounted for");
        // Pairs come out in time order.
        for (int i = 1; i < pairs.size(); i++) {
            assertTrue(pairs.get(i).captureNanos() > pairs.get(i - 1).captureNanos());
        }
        return st;
    }

    @Test
    public void triggeredCamerasWithSmallJitterAllPair() throws IOException {
        var r = replay(60, 0, new TimingPerturbation(150 * US, 0, 0, 1));
        var s =
                new StereoSynchronizer<Path>(
                        StereoSyncConfig.forFrameRate(60, StereoSyncConfig.TriggerMode.HARDWARE_TRIGGER));
        var st = check(r, r.replayInto(s), s);
        assertEquals(N, st.pairs());
        assertTrue(st.maxAbsSkewNanos() < MS, "max skew " + st.maxAbsSkewNanos());
        // Difference of two N(0, 150 us) is N(0, 212 us).
        assertEquals(212 * US, st.rmsSkewNanos(), 30 * US);
    }

    @Test
    public void constantSkewBeyondTriggerToleranceIsRejected() throws IOException {
        // A 3 ms offset means the trigger isn't working: nothing should pair at 1 ms tolerance.
        var r = replay(60, 0, new TimingPerturbation(0, 3 * MS, 0, 2));
        var s =
                new StereoSynchronizer<Path>(
                        StereoSyncConfig.forFrameRate(60, StereoSyncConfig.TriggerMode.HARDWARE_TRIGGER));
        assertEquals(0, check(r, r.replayInto(s), s).pairs());
    }

    @Test
    public void freeRunningCamerasPairWithTheirOffset() throws IOException {
        // Free-running 30 FPS cameras 7 ms apart pair up, and the stats report the offset.
        var r = replay(30, 7 * MS, new TimingPerturbation(200 * US, 0, 0, 3));
        var s =
                new StereoSynchronizer<Path>(
                        StereoSyncConfig.forFrameRate(30, StereoSyncConfig.TriggerMode.FREE_RUN));
        var st = check(r, r.replayInto(s), s);
        assertEquals(N, st.pairs());
        assertEquals(7 * MS, st.meanAbsSkewNanos(), 100 * US);
    }

    @Test
    public void droppedFramesLoseOnlyTheirPairs() throws IOException {
        double p = 0.1;
        var r = replay(60, 0, new TimingPerturbation(100 * US, 0, p, 4));
        var s =
                new StereoSynchronizer<Path>(
                        StereoSyncConfig.forFrameRate(60, StereoSyncConfig.TriggerMode.HARDWARE_TRIGGER));
        var st = check(r, r.replayInto(s), s);
        // A pair survives if neither frame was dropped: about N (1-p)^2 = 486.
        assertEquals(N * (1 - p) * (1 - p), st.pairs(), 25);
        assertTrue(r.left().size() < N && r.right().size() < N);
    }

    @Test
    public void heavyJitterReordersFramesAndIsCounted() throws IOException {
        // 8 ms jitter at 60 FPS (16.7 ms period) reorders some frames within a side.
        var r = replay(60, 0, new TimingPerturbation(8 * MS, 0, 0, 5));
        var s =
                new StereoSynchronizer<Path>(
                        StereoSyncConfig.forFrameRate(60, StereoSyncConfig.TriggerMode.HARDWARE_TRIGGER));
        var st = check(r, r.replayInto(s), s);
        assertTrue(st.outOfOrderLeft() + st.outOfOrderRight() > 0);
        assertTrue(st.pairs() < N / 4, "1 ms tolerance pairs few frames at 8 ms jitter: " + st.pairs());
    }

    @Test
    public void sameSeedSameFaults() throws IOException {
        var faults = new TimingPerturbation(500 * US, 0, 0.05, 42);
        EurocStereoReplay.writeSynthetic(root, 100, 60, 0, 0);
        var a = EurocStereoReplay.load(root, faults);
        var b = EurocStereoReplay.load(root, faults);
        assertEquals(a.left(), b.left());
        assertEquals(a.right(), b.right());
    }

    @Test
    public void readsEurocLayout() throws IOException {
        Path mav = root.resolve("mav0");
        for (String cam : new String[] {"cam0", "cam1"}) {
            Files.createDirectories(mav.resolve(cam).resolve("data"));
            Files.writeString(
                    mav.resolve(cam).resolve("data.csv"),
                    "#timestamp [ns],filename\r\n1403636579763555584,1403636579763555584.png\r\n\r\n1403636579813555456,1403636579813555456.png\r\n");
        }
        var r = EurocStereoReplay.load(root, TimingPerturbation.NONE);
        assertEquals(2, r.left().size());
        assertEquals(1403636579763555584L, r.left().get(0).captureNanos());
        assertEquals(mav.resolve("cam1/data/1403636579813555456.png"), r.right().get(1).payload());
        assertEquals(1, r.right().get(1).sequence());

        Files.writeString(mav.resolve("cam0/data.csv"), "#h\nnot-a-number,x.png\n");
        assertThrows(IOException.class, () -> EurocStereoReplay.load(root, TimingPerturbation.NONE));
    }
}
