import { describe, expect, it } from "vitest";
import {
  appendToPath,
  formatBytes,
  formatDuration,
  mergeServerChanges,
  numbersComplete,
  quaternionYawDeg
} from "@/lib/VioUtils";

describe("VioUtils", () => {
  it("reads the heading off a quaternion", () => {
    expect(quaternionYawDeg([1, 0, 0, 0])).toBeCloseTo(0);
    expect(quaternionYawDeg([Math.SQRT1_2, 0, 0, Math.SQRT1_2])).toBeCloseTo(90);
    expect(quaternionYawDeg([Math.cos(-Math.PI / 6), 0, 0, Math.sin(-Math.PI / 6)])).toBeCloseTo(-60);
  });

  it("keeps the user's edits when something else changes on the server", () => {
    const before = { size: 1, mount: { yaw: 0 }, name: "a" };
    const draft = { size: 2, mount: { yaw: 0 }, name: "a" };
    const now = { size: 1, mount: { yaw: 5 }, name: "a" };
    expect(mergeServerChanges(draft, before, now)).toEqual({ size: 2, mount: { yaw: 5 }, name: "a" });
  });

  it("notices an empty number field", () => {
    expect(numbersComplete({ a: 1, b: { c: 0 }, d: null, e: "x" })).toBe(true);
    expect(numbersComplete({ a: 1, b: { c: NaN } })).toBe(false);
  });

  it("bounds the path and skips standing still", () => {
    let path: [number, number][] = [];
    for (let i = 0; i < 5000; i++) path = appendToPath(path, i, 0, 100);
    expect(path.length).toBeLessThanOrEqual(101);
    expect(path[0]).toEqual([0, 0]);
    expect(path[path.length - 1]).toEqual([4999, 0]);
    expect(appendToPath(path, 4999.001, 0)).toBe(path);
  });
});

describe("sizes and times", () => {
  it("reads like a person would write them", () => {
    expect(formatBytes(512.4e6)).toBe("512 MB");
    expect(formatBytes(999.9e6)).toBe("1.0 GB");
    expect(formatBytes(3.44e9)).toBe("3.4 GB");
    expect(formatDuration(125.9)).toBe("2:05");
    expect(formatDuration(0)).toBe("0:00");
  });
});
