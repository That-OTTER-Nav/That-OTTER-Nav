import { describe, expect, it } from "vitest";
import { parseProgramFileName, versionYear } from "@/lib/UpdateUtils";

describe("parseProgramFileName", () => {
  it("reads our releases and development builds", () => {
    expect(parseProgramFileName("that-otter-nav-2026-R303-linuxarm64.jar")).toEqual({
      version: "2026-R303",
      arch: "linuxarm64"
    });
    expect(parseProgramFileName("that-otter-nav-2027.1.0-beta-1-winx64.jar")).toEqual({
      version: "2027.1.0-beta-1",
      arch: "winx64"
    });
    expect(parseProgramFileName("that-otter-nav-dev-2026-R303-3-gf922466d-linuxx64.jar")).toEqual({
      version: "dev-2026-R303-3-gf922466d",
      arch: "linuxx64"
    });
  });

  it("reads PhotonVision's, to go back to it", () => {
    expect(parseProgramFileName("photonvision-v2026.3.4-linuxarm64.jar")).toEqual({
      version: "v2026.3.4",
      arch: "linuxarm64"
    });
  });

  it("refuses other files", () => {
    for (const name of [
      "photonlib-2026-R303.zip",
      "that-otter-nav-2026-R303-linuxarm64_orangepi5.img.xz",
      "that-otter-nav-2026-R303.jar",
      "robot-2026-R303-linuxarm64.jar"
    ]) {
      expect(parseProgramFileName(name)).toBeNull();
    }
  });
});

describe("versionYear", () => {
  it("finds the year in every kind of version", () => {
    expect(versionYear("2026-R303")).toBe("2026");
    expect(versionYear("dev-2026-R303-3-gf922466d")).toBe("2026");
    expect(versionYear("v2026.3.4")).toBe("2026");
    expect(versionYear("2027.1.0-beta-1")).toBe("2027");
  });

  it("finds none where there is none", () => {
    expect(versionYear("dev-Unknown")).toBeUndefined();
    expect(versionYear(undefined)).toBeUndefined();
  });
});
