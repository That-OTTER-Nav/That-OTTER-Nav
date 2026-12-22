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

import java.util.Random;
import org.junit.jupiter.api.Test;

public class ClockDomainMapperTest {
    static final long MS = 1_000_000;

    @Test
    public void estimatesOffsetUnderLatencyJitter() {
        var m = new ClockDomainMapper(120);
        var rng = new Random(7);
        long offset = 5_000 * MS; // device clock is 5 s behind the host
        for (int i = 0; i < 300; i++) {
            long device = i * 16 * MS;
            long latency = 2 * MS + (long) (Math.abs(rng.nextGaussian()) * 3 * MS);
            m.observe(device, device + offset + latency);
        }
        // Minimum latency in the window is close to the 2 ms floor.
        long est = m.offsetNanos();
        assertTrue(
                est >= offset + 2 * MS && est < offset + 2 * MS + 300_000, "offset " + (est - offset));
        assertEquals(1_000 * MS + est, m.toHost(1_000 * MS));
    }

    @Test
    public void followsDriftWithinTheWindow() {
        var m = new ClockDomainMapper(30);
        // Device clock runs 100 ppm slow: offset grows 1.6 us per 16 ms frame.
        for (int i = 0; i < 1000; i++) {
            long host = i * 16 * MS;
            long device = Math.round(host * (1 - 100e-6));
            m.observe(device, host + MS);
        }
        long trueOffsetNow = 999 * 16 * MS - Math.round(999 * 16 * MS * (1 - 100e-6)) + MS;
        // Window min lags by at most the window (30 frames x 1.6 us).
        assertEquals(trueOffsetNow, m.offsetNanos(), 50_000);
    }

    @Test
    public void needsAnObservation() {
        var m = new ClockDomainMapper(5);
        assertFalse(m.hasEstimate());
        assertThrows(IllegalStateException.class, m::offsetNanos);
        assertThrows(IllegalArgumentException.class, () -> new ClockDomainMapper(0));
    }
}
