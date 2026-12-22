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

import java.util.Collections;
import java.util.Set;
import java.util.SortedSet;
import java.util.TreeSet;

/**
 * An immutable set of CPU indices, written in the Linux list format used by sysfs and taskset
 * ("0-3,6").
 */
public final class CpuSet {
    private final SortedSet<Integer> cpus;

    private CpuSet(SortedSet<Integer> cpus) {
        this.cpus = Collections.unmodifiableSortedSet(cpus);
    }

    public static CpuSet of(Integer... cpus) {
        return new CpuSet(new TreeSet<>(Set.of(cpus)));
    }

    public static CpuSet of(Set<Integer> cpus) {
        for (int c : cpus) {
            if (c < 0) throw new IllegalArgumentException("negative CPU index " + c);
        }
        return new CpuSet(new TreeSet<>(cpus));
    }

    /** Parses "0-3,6"; whitespace is ignored. Throws IllegalArgumentException on bad input. */
    public static CpuSet parse(String list) {
        var out = new TreeSet<Integer>();
        String s = list.strip();
        if (s.isEmpty()) return new CpuSet(out);
        for (String part : s.split(",")) {
            String p = part.strip();
            try {
                int dash = p.indexOf('-');
                if (dash < 0) {
                    out.add(nonNegative(Integer.parseInt(p)));
                } else {
                    int lo = nonNegative(Integer.parseInt(p.substring(0, dash).strip()));
                    int hi = nonNegative(Integer.parseInt(p.substring(dash + 1).strip()));
                    if (hi < lo) throw new IllegalArgumentException("bad CPU range '" + p + "'");
                    for (int i = lo; i <= hi; i++) out.add(i);
                }
            } catch (NumberFormatException e) {
                throw new IllegalArgumentException("bad CPU list '" + list + "'", e);
            }
        }
        return new CpuSet(out);
    }

    private static int nonNegative(int v) {
        if (v < 0) throw new IllegalArgumentException("negative CPU index " + v);
        return v;
    }

    public SortedSet<Integer> cpus() {
        return cpus;
    }

    public boolean isEmpty() {
        return cpus.isEmpty();
    }

    public int size() {
        return cpus.size();
    }

    /** The Linux list format, with runs collapsed: {0,1,2,3,6} -> "0-3,6". */
    @Override
    public String toString() {
        var sb = new StringBuilder();
        Integer start = null, prev = null;
        for (int c : cpus) {
            if (start == null) {
                start = prev = c;
            } else if (c == prev + 1) {
                prev = c;
            } else {
                append(sb, start, prev);
                start = prev = c;
            }
        }
        if (start != null) append(sb, start, prev);
        return sb.toString();
    }

    private static void append(StringBuilder sb, int a, int b) {
        if (sb.length() > 0) sb.append(',');
        sb.append(a);
        if (b != a) sb.append('-').append(b);
    }

    @Override
    public boolean equals(Object o) {
        return o instanceof CpuSet other && cpus.equals(other.cpus);
    }

    @Override
    public int hashCode() {
        return cpus.hashCode();
    }
}
