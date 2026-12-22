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

import java.util.Set;
import org.junit.jupiter.api.Test;

public class CpuSetTest {
    @Test
    public void parsesLinuxListFormat() {
        assertEquals(Set.of(0, 1, 2, 3, 6), CpuSet.parse("0-3,6").cpus());
        assertEquals(Set.of(4, 5, 6, 7), CpuSet.parse(" 4 - 7 \n").cpus());
        assertEquals(Set.of(0), CpuSet.parse("0").cpus());
        assertTrue(CpuSet.parse("").isEmpty());
        assertTrue(CpuSet.parse("\n").isEmpty());
    }

    @Test
    public void formatsWithRunsCollapsed() {
        assertEquals("0-3,6", CpuSet.of(6, 0, 1, 2, 3).toString());
        assertEquals("1,3,5", CpuSet.of(1, 3, 5).toString());
        assertEquals("", CpuSet.of().toString());
        for (String s : new String[] {"0-7", "0,2-3,9-11", "5"}) {
            assertEquals(s, CpuSet.parse(s).toString());
        }
    }

    @Test
    public void rejectsBadInput() {
        for (String bad : new String[] {"a", "3-1", "1,,x", "-1", "1-"}) {
            assertThrows(IllegalArgumentException.class, () -> CpuSet.parse(bad), bad);
        }
        assertThrows(IllegalArgumentException.class, () -> CpuSet.of(Set.of(-2)));
    }

    @Test
    public void valueEquality() {
        assertEquals(CpuSet.parse("0-2"), CpuSet.of(2, 1, 0));
        assertEquals(CpuSet.parse("0-2").hashCode(), CpuSet.of(0, 1, 2).hashCode());
        assertNotEquals(CpuSet.parse("0-2"), CpuSet.parse("0-3"));
    }
}
