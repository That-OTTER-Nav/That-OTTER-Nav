import { describe, expect, it } from "vitest";
import {
  appendToPath,
  degreesFromAxis,
  formatBytes,
  formatDuration,
  mergeServerChanges,
  numbersComplete,
  quaternionYawDeg,
  trackingSizes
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

describe("trackingSizes", () => {
  const camera = { width: 1280, height: 800 };

  it("offers smaller sizes in the camera's proportions", () => {
    expect(trackingSizes(camera, 0).map((s) => s.name)).toEqual([
      "1280x800 (full size)",
      "960x600",
      "800x500",
      "640x400",
      "480x300",
      "320x200"
    ]);
    expect(trackingSizes(camera, 0)[0].value).toBe(0);
    expect(trackingSizes({ width: 640, height: 480 }, 0).map((s) => s.value)).toEqual([0, 480, 320]);
  });

  it("shows a saved width the cameras do not exceed as full size", () => {
    expect(trackingSizes({ width: 640, height: 480 }, 640)).toEqual([
      { name: "640x480 (full size)", value: 640 },
      { name: "480x360", value: 480 },
      { name: "320x240", value: 320 }
    ]);
    expect(trackingSizes({ width: 320, height: 240 }, 640)).toEqual([{ name: "320x240 (full size)", value: 640 }]);
  });

  it("keeps a saved size that is not in the list", () => {
    expect(trackingSizes(camera, 700).map((s) => s.name)).toContain("700x438");
    expect(trackingSizes(undefined, 640).map((s) => s.name)).toContain("640 wide");
  });
});

describe("degreesFromAxis", () => {
  it("is 0 for an IMU mounted square, whichever way round", () => {
    expect(degreesFromAxis([0, 0, 1])).toBeCloseTo(0);
    expect(degreesFromAxis([0, -1, 0])).toBeCloseTo(0);
  });
  it("shows the slope that a robot stood on", () => {
    const slope = (14.6 * Math.PI) / 180;
    expect(degreesFromAxis([Math.sin(slope), 0, Math.cos(slope)])).toBeCloseTo(14.6);
    expect(degreesFromAxis([-Math.cos(slope), Math.sin(slope), 0])).toBeCloseTo(14.6);
  });
});
