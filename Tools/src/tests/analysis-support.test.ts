import { describe, expect, it } from "vitest";
import { buildSupportPolygon, isInsideSupportPolygon, writeSupportHull } from "../core/analysis/support";

describe("support polygon", () => {
  it("builds a triangle hull and measures its area", () => {
    const polygon = buildSupportPolygon(new Float32Array([0, 0, 1, 0, 0, 1]));
    expect(polygon.degenerate).toBe(false);
    expect(polygon.pointCount).toBe(3);
    expect(polygon.areaM2).toBeCloseTo(0.5, 8);
    expect(isInsideSupportPolygon(polygon, 0.2, 0.2)).toBe(true);
    expect(isInsideSupportPolygon(polygon, 1, 1)).toBe(false);
  });

  it("drops duplicate and interior points from the hull", () => {
    const points = new Float32Array([
      0, 0, 1, 0, 1, 1, 0, 1, 0, 0, 0.5, 0.5,
    ]);
    const polygon = buildSupportPolygon(points);
    expect(polygon.degenerate).toBe(false);
    expect(polygon.pointCount).toBe(4);
    expect(polygon.areaM2).toBeCloseTo(1, 8);
    expect(isInsideSupportPolygon(polygon, 0.5, 0.5)).toBe(true);
  });

  it("marks collinear points as degenerate", () => {
    const polygon = buildSupportPolygon(new Float32Array([0, 0, 1, 0, 2, 0]));
    expect(polygon.degenerate).toBe(true);
    expect(polygon.areaM2).toBe(0);
    expect(isInsideSupportPolygon(polygon, 1, 0)).toBe(false);
  });

  it("marks one point, two points, and empty input as degenerate", () => {
    const single = buildSupportPolygon(new Float32Array([0.5, 0.5]));
    expect(single.degenerate).toBe(true);
    expect(single.pointCount).toBe(1);
    const pair = buildSupportPolygon(new Float32Array([0, 0, 1, 1]));
    expect(pair.degenerate).toBe(true);
    expect(pair.pointCount).toBe(2);
    const empty = buildSupportPolygon(new Float32Array(0));
    expect(empty.degenerate).toBe(true);
    expect(empty.pointCount).toBe(0);
  });

  it("writes a triangle into the fixed hull slots with zero padding", () => {
    const polygon = buildSupportPolygon(new Float32Array([0, 0, 1, 0, 0, 1]));
    const capacity = 4;
    const target = new Float32Array(capacity * 3);
    const counts = new Uint8Array(1);
    writeSupportHull(target, counts, 0, polygon, capacity);
    expect(counts[0]).toBe(3);
    expect(Array.from(target.subarray(0, 3))).toEqual([0, 0, 0]);
    expect(Array.from(target.subarray(9, 12))).toEqual([0, 0, 0]);
    expect(target.every((value) => Number.isFinite(value))).toBe(true);
  });

  it("subsamples a hull larger than the slot capacity", () => {
    const points = new Float32Array(12);
    for (let index = 0; index < 6; index += 1) {
      const angle = (index / 6) * Math.PI * 2;
      points[index * 2] = Math.cos(angle);
      points[index * 2 + 1] = Math.sin(angle);
    }
    const polygon = buildSupportPolygon(points);
    expect(polygon.pointCount).toBe(6);
    const capacity = 3;
    const target = new Float32Array(capacity * 3);
    const counts = new Uint8Array(1);
    writeSupportHull(target, counts, 0, polygon, capacity);
    expect(counts[0]).toBe(3);
    expect(target[0]).not.toBe(0);
  });
});
