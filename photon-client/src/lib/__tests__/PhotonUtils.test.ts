import { describe, expect, it, vi } from "vitest";

// PhotonUtils imports the Pinia state store and axios for its network helpers; only the pure
// helpers are tested here.
vi.mock("@/stores/StateStore", () => ({ useStateStore: () => ({ showSnackbarMessage: vi.fn() }) }));
vi.mock("axios", () => ({ default: { get: vi.fn(), post: vi.fn() } }));

const { getResolutionString, resolutionsAreEqual } = await import("@/lib/PhotonUtils");

describe("PhotonUtils", () => {
  it("compares resolutions by width and height", () => {
    expect(resolutionsAreEqual({ width: 1280, height: 800 }, { width: 1280, height: 800 })).toBe(true);
    expect(resolutionsAreEqual({ width: 1280, height: 800 }, { width: 800, height: 1280 })).toBe(false);
  });

  it("formats a resolution as WxH", () => {
    expect(getResolutionString({ width: 1600, height: 1200 })).toBe("1600x1200");
  });
});
