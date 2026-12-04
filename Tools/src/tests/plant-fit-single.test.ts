import { describe, expect, it } from "vitest";
import {
  shapeCumulative,
  shapeNetShare,
  shapePeakFactor,
  shapeTickShare,
  validateShape,
} from "../core/profile/shape";

describe("signed delivery shape", () => {
  it("runs from zero through a reverse lobe to its net share", () => {
    const shape = [-0.5, -0.25, 0.05, 0.5];
    expect(shapeCumulative(shape, 0)).toBeCloseTo(0, 10);
    expect(shapeCumulative(shape, 0.25)).toBeCloseTo(-0.5, 10);
    expect(shapeCumulative(shape, 0.5)).toBeCloseTo(-0.25, 10);
    expect(shapeCumulative(shape, 0.75)).toBeCloseTo(0.05, 10);
    expect(shapeCumulative(shape, 1)).toBeCloseTo(0.5, 10);
    expect(shapeTickShare(shape, 0, 1)).toBeCloseTo(0.5, 10);
    expect(shapePeakFactor(shape)).toBeCloseTo(1.8, 10);
  });

  it("keeps the constant delivery at a net of one", () => {
    const shape = [1];
    expect(shapeCumulative(shape, 0)).toBeCloseTo(0, 10);
    expect(shapeCumulative(shape, 0.5)).toBeCloseTo(0.5, 10);
    expect(shapeCumulative(shape, 1)).toBeCloseTo(1, 10);
    expect(shapeNetShare(shape)).toBeCloseTo(1, 10);
    expect(shapePeakFactor(shape)).toBeCloseTo(1, 10);
  });

  it("normalizes relative samples so the positive increments sum to one", () => {
    const shape = [-0.5, 0.5, 1];
    expect(shapeCumulative(shape, 1 / 3)).toBeCloseTo(-1 / 3, 10);
    expect(shapeNetShare(shape)).toBeCloseTo(2 / 3, 10);
  });

  it("validates the sample count, range, and end point", () => {
    expect(validateShape([1])).toBeNull();
    expect(validateShape([-0.2, 0.4, 1])).toBeNull();
    // A flat tail and a negative tail are both legal signed curves now.
    expect(validateShape([0.5, 0.5])).toBeNull();
    expect(validateShape([1, 0.5])).toBeNull();
    expect(validateShape([0.5, 0])).not.toBeNull();
    expect(validateShape([1.2])).not.toBeNull();
    expect(validateShape([0.2])).toBeNull();
    expect(validateShape([0.2], true)).toBeNull();
    expect(validateShape([-0.2, 0.4, 1], true)).not.toBeNull();
  });
});
