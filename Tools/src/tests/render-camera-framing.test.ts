import { describe, expect, it } from "vitest";
import {
  axisViewFraming,
  groundExtent,
  perspectiveDistanceForHalfHeight,
  type ModelBounds,
} from "../core/render/cameraFraming";

const BOUNDS: ModelBounds = {
  min: [-0.3, -0.2, 0],
  max: [0.3, 0.2, 1.8],
  size: [0.6, 0.4, 1.8],
  center: [0, 0, 0.9],
};

describe("Z-up camera framing", () => {
  it("puts the front camera on +X and keeps the target at the bounds centre", () => {
    const framing = axisViewFraming(BOUNDS, "front", 1.6);
    expect(framing.position[0]).toBeGreaterThan(0);
    expect(framing.position[1]).toBeCloseTo(0);
    expect(framing.target).toEqual([0, 0, 0.9]);
    expect(framing.up).toEqual([0, 0, 1]);
    expect(framing.halfHeight).toBeGreaterThan(0.9);
  });

  it("puts the left camera on -Y and the top camera above +Z", () => {
    const left = axisViewFraming(BOUNDS, "left", 1.6);
    expect(left.position[1]).toBeLessThan(0);
    const top = axisViewFraming(BOUNDS, "top", 1.6);
    expect(top.position[2]).toBeGreaterThan(1.8);
    expect(top.up).toEqual([0, 0, 1]);
  });

  it("grows the orthographic height for a narrow viewport", () => {
    const wideBounds: ModelBounds = { ...BOUNDS, size: [0.6, 3, 1.8] };
    const wide = axisViewFraming(wideBounds, "front", 2);
    const narrow = axisViewFraming(wideBounds, "front", 0.5);
    expect(narrow.halfHeight).toBeGreaterThan(wide.halfHeight);
  });

  it("keeps front and left at the same scale", () => {
    const front = axisViewFraming(BOUNDS, "front", 0.4);
    const left = axisViewFraming(BOUNDS, "left", 0.4);
    expect(front.halfHeight).toBeCloseTo(left.halfHeight, 10);
  });

  it("maps an orthographic half-height to the matching perspective distance", () => {
    const distance = perspectiveDistanceForHalfHeight(1, 50);
    expect(distance).toBeCloseTo(1 / Math.tan((25 * Math.PI) / 180), 6);
    expect(perspectiveDistanceForHalfHeight(2, 50)).toBeGreaterThan(distance);
    expect(perspectiveDistanceForHalfHeight(0, 50)).toBeGreaterThan(0);
  });

  it("measures the ground from the XY footprint", () => {
    expect(groundExtent(BOUNDS)).toBe(12);
    expect(groundExtent({ ...BOUNDS, size: [10, 4, 2] })).toBe(60);
  });
});
