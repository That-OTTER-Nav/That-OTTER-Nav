import { describe, expect, it } from "vitest";
import { ColorPicker, type HSV } from "@/lib/ColorPicker";

// The backend thresholds in OpenCV's 8-bit HSV (H 0-180, S and V 0-255), so the picker must
// produce the same values OpenCV's cvtColor(COLOR_RGB2HSV) gives for these colors.
const OPENCV_HSV: [number[], HSV][] = [
  [
    [255, 0, 0],
    [0, 255, 255]
  ], // red
  [
    [0, 255, 0],
    [60, 255, 255]
  ], // green
  [
    [0, 0, 255],
    [120, 255, 255]
  ], // blue
  [
    [255, 255, 0],
    [30, 255, 255]
  ], // yellow
  [
    [0, 255, 255],
    [90, 255, 255]
  ], // cyan
  [
    [255, 0, 255],
    [150, 255, 255]
  ], // magenta
  [
    [255, 128, 0],
    [15, 255, 255]
  ], // orange
  [
    [255, 255, 255],
    [0, 0, 255]
  ], // white
  [
    [128, 128, 128],
    [0, 0, 128]
  ], // gray
  [
    [0, 0, 0],
    [0, 0, 0]
  ] // black
];

describe("ColorPicker", () => {
  it.each(OPENCV_HSV)("RGB %j -> OpenCV HSV %j", (rgb, hsv) => {
    expect(new ColorPicker([rgb[0], rgb[1], rgb[2], 255]).hsvData).toEqual(hsv);
  });

  it("selected range is the color widened by 10, clamped (H to 180, S/V to 255)", () => {
    expect(new ColorPicker([0, 255, 0, 255]).selectedColorRange()).toEqual([
      [50, 245, 245],
      [70, 255, 255]
    ]);
    expect(new ColorPicker([255, 0, 0, 255]).selectedColorRange()).toEqual([
      [0, 245, 245],
      [10, 255, 255]
    ]);
    expect(new ColorPicker([255, 0, 255, 255]).selectedColorRange()[1][0]).toBe(160);
  });

  it("expanding a range includes the new color", () => {
    const green = new ColorPicker([0, 255, 0, 255]);
    const range = green.selectedColorRange();
    const yellow = new ColorPicker([255, 255, 0, 255]);
    const expanded = yellow.expandColorRange(range);
    expect(expanded[0][0]).toBe(20); // yellow H 30 - 10
    expect(expanded[1][0]).toBe(70); // green H 60 + 10
  });

  it("shrinking moves the nearer edge in by 10 and never inverts the range", () => {
    const range: [HSV, HSV] = [
      [20, 100, 100],
      [80, 255, 255]
    ];
    // A color near the lower hue edge shrinks the range from below.
    const near = new ColorPicker([255, 255, 0, 255]); // H 30 -> widened [20, 40]
    const shrunk = near.shrinkColorRange(range);
    expect(shrunk[0][0]).toBeGreaterThan(20);
    for (let i = 0; i < 3; i++) expect(shrunk[0][i]).toBeLessThanOrEqual(shrunk[1][i]);
  });
});
