import { describe, expect, it } from "vitest";
import { angleModulus, mean, toDeg, toRad } from "@/lib/MathUtils";

describe("MathUtils", () => {
  it("mean of values, undefined for an empty list", () => {
    expect(mean([1, 2, 3, 4])).toBe(2.5);
    expect(mean([-5])).toBe(-5);
    expect(mean([])).toBeUndefined();
  });

  it("angleModulus wraps into [-pi, pi]", () => {
    expect(angleModulus(0)).toBe(0);
    expect(angleModulus(3 * Math.PI)).toBeCloseTo(Math.PI, 12);
    expect(angleModulus(-3 * Math.PI)).toBeCloseTo(-Math.PI, 12);
    expect(angleModulus(Math.PI / 2 + 4 * Math.PI)).toBeCloseTo(Math.PI / 2, 12);
    for (let a = -20; a <= 20; a += 0.37) {
      const w = angleModulus(a);
      expect(w).toBeGreaterThanOrEqual(-Math.PI);
      expect(w).toBeLessThanOrEqual(Math.PI);
      expect(Math.cos(w)).toBeCloseTo(Math.cos(a), 9);
      expect(Math.sin(w)).toBeCloseTo(Math.sin(a), 9);
    }
  });

  it("degree/radian conversion round trips", () => {
    expect(toDeg(Math.PI)).toBeCloseTo(180, 12);
    expect(toRad(90)).toBeCloseTo(Math.PI / 2, 12);
    expect(toDeg(toRad(37.5))).toBeCloseTo(37.5, 12);
  });
});
