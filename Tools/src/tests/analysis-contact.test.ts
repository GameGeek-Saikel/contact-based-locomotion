import { describe, expect, it } from "vitest";
import {
  doubleSupportStarts,
  flightStarts,
  judgeFootContact,
  summarizeContactFlags,
} from "../core/analysis/contact";

const CONFIG = {
  enterHeightM: 0.05,
  exitFactor: 2,
  minFrames: 2,
};

describe("contact hysteresis", () => {
  it("enters after the required number of qualifying frames and exits on the confirmed exit run", () => {
    const heights = new Float32Array([0.2, 0.02, 0.02, 0.02, 0.2, 0.2, 0.2]);
    const detection = judgeFootContact(heights, CONFIG);
    expect(detection.ranges).toEqual([{ startIndex: 1, endIndex: 3 }]);
    // The frames of the confirmed exit run are not contact samples.
    expect(Array.from(detection.flags)).toEqual([0, 1, 1, 1, 0, 0, 0]);
  });

  it("ignores a single qualifying frame", () => {
    const heights = new Float32Array([0.01, 0.2, 0.2, 0.01, 0.2, 0.2]);
    expect(judgeFootContact(heights, CONFIG).ranges).toEqual([]);
  });

  it("keeps contact between the entry and exit thresholds as long as the exit run is not confirmed", () => {
    const heights = new Float32Array([0.02, 0.02, 0.08, 0.08, 0.12, 0.02, 0.02]);
    const detection = judgeFootContact(heights, CONFIG);
    expect(detection.ranges).toEqual([{ startIndex: 0, endIndex: 6 }]);
  });

  it("ends contact at the last frame before a confirmed exit run", () => {
    const heights = new Float32Array([0.02, 0.02, 0.15, 0.15, 0.15, 0.15]);
    const detection = judgeFootContact(heights, CONFIG);
    expect(detection.ranges).toEqual([{ startIndex: 0, endIndex: 1 }]);
  });

  it("accepts a caller-provided threshold offset", () => {
    const heights = new Float32Array([0.045, 0.045, 0.045]);
    const tight = judgeFootContact(heights, { ...CONFIG, enterHeightM: 0.03 });
    const offset = judgeFootContact(heights, { ...CONFIG, enterHeightM: 0.03 + 0.02 });
    expect(tight.ranges).toEqual([]);
    expect(offset.ranges).toEqual([{ startIndex: 0, endIndex: 2 }]);
  });

  it("closes an open contact at the end of the clip", () => {
    const heights = new Float32Array([0.02, 0.02, 0.02]);
    expect(judgeFootContact(heights, CONFIG).ranges).toEqual([{ startIndex: 0, endIndex: 2 }]);
  });
});

describe("contact summaries", () => {
  it("splits double support and flight time by samples", () => {
    const left = new Uint8Array([1, 1, 0, 0]);
    const right = new Uint8Array([0, 1, 1, 0]);
    const summary = summarizeContactFlags(left, right, 0.01);
    expect(summary.doubleSupportS).toBeCloseTo(0.01, 8);
    expect(summary.flightS).toBeCloseTo(0.01, 8);
    expect(summary.groundedRatio).toBeCloseTo(0.75, 8);
    expect(summary.leftGroundedS).toBeCloseTo(0.02, 8);
    expect(summary.rightGroundedS).toBeCloseTo(0.02, 8);
  });

  it("finds the starts of double-support and flight runs", () => {
    const left = new Uint8Array([1, 1, 0, 0, 1]);
    const right = new Uint8Array([0, 1, 1, 0, 0]);
    expect(doubleSupportStarts(left, right)).toEqual([1]);
    expect(flightStarts(left, right)).toEqual([3]);
  });
});
