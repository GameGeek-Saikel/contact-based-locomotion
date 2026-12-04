import { describe, expect, it } from "vitest";
import { computeGait } from "../core/analysis/gait";
import type { ContactInterval } from "../types/analysis";
import { makeInterval } from "./analysis-fixtures";

function timesFor(duration: number, dt: number): Float32Array {
  const count = Math.round(duration / dt) + 1;
  const times = new Float32Array(count);
  for (let index = 0; index < count; index += 1) times[index] = index * dt;
  return times;
}

function rootPath(times: Float32Array, speedMps: number): Float32Array {
  const positions = new Float32Array(times.length * 3);
  for (let index = 0; index < times.length; index += 1) positions[index * 3] = (times[index] ?? 0) * speedMps;
  return positions;
}

function plantedFoot(times: Float32Array, plantPositions: Float32Array): Float32Array {
  const positions = new Float32Array(times.length * 3);
  positions.set(plantPositions.subarray(0, times.length * 3));
  return positions;
}

const DT = 0.1;
const DURATION = 2;

describe("gait metrics in root-motion mode", () => {
  it("measures step frequency, stride, and step length from contact starts", () => {
    const times = timesFor(DURATION, DT);
    const intervals: ContactInterval[] = [
      makeInterval("left", 0, 0.4, 0, 4),
      makeInterval("right", 0.5, 0.9, 5, 9),
      makeInterval("left", 1.0, 1.4, 10, 14),
      makeInterval("right", 1.5, 1.9, 15, 19),
    ];
    const gait = computeGait({
      durationS: DURATION,
      rootPosition: rootPath(times, 1),
      footPosition: { left: plantedFoot(times, new Float32Array(times.length * 3)), right: plantedFoot(times, new Float32Array(times.length * 3)) },
      intervals,
      mode: "root-motion",
      groundVelocity: null,
    });
    expect(gait.stepFrequencySpm).toBeCloseTo(120, 6);
    expect(gait.cycleFrequencyCpm).toBeCloseTo(60, 6);
    expect(gait.strideLengthM).toBeCloseTo(1, 6);
    expect(gait.stepLengthM).toBeCloseTo(0.5, 6);
    expect(gait.strideSource).toBe("root-motion");
    expect(gait.stanceRatio).toBeCloseTo(0.4, 6);
    expect(gait.stanceDurationDeltaS).toBeCloseTo(0, 8);
    expect(gait.stepLengthDeltaM).toBeCloseTo(0, 8);
    expect(gait.phaseOffset).toBeCloseTo(0.5, 6);
  });

  it("reports left/right symmetry differences", () => {
    const times = timesFor(DURATION, DT);
    const intervals: ContactInterval[] = [
      makeInterval("left", 0, 0.4, 0, 4),
      makeInterval("right", 0.3, 0.7, 3, 7),
      makeInterval("left", 1.0, 1.4, 10, 14),
      makeInterval("right", 1.1, 1.5, 11, 15),
    ];
    const gait = computeGait({
      durationS: DURATION,
      rootPosition: rootPath(times, 1),
      footPosition: { left: new Float32Array(times.length * 3), right: new Float32Array(times.length * 3) },
      intervals,
      mode: "root-motion",
      groundVelocity: null,
    });
    expect(gait.strideLengthM).toBeCloseTo(0.9, 6);
    expect(gait.stepLengthM).toBeCloseTo(0.45, 6);
    expect(gait.stepLengthDeltaM).toBeCloseTo(0.1, 6);
    expect(gait.stanceDurationDeltaS).toBeCloseTo(0, 8);
  });
});

describe("gait metrics in in-place mode", () => {
  function inPlaceFoot(times: Float32Array, stanceStarts: readonly number[]): Float32Array {
    const positions = new Float32Array(times.length * 3);
    for (let index = 0; index < times.length; index += 1) {
      const time = times[index] ?? 0;
      let x = 0.3;
      for (const start of stanceStarts) {
        if (time >= start && time <= start + 0.4) x = 0.3 - (time - start);
      }
      positions[index * 3] = x;
    }
    return positions;
  }

  it("estimates the stride on a moving virtual ground", () => {
    const times = timesFor(DURATION, DT);
    const intervals: ContactInterval[] = [
      makeInterval("left", 0, 0.4, 0, 4),
      makeInterval("right", 0.5, 0.9, 5, 9),
      makeInterval("left", 1.0, 1.4, 10, 14),
      makeInterval("right", 1.5, 1.9, 15, 19),
    ];
    const gait = computeGait({
      durationS: DURATION,
      rootPosition: new Float32Array(times.length * 3),
      footPosition: {
        left: inPlaceFoot(times, [0, 1]),
        right: inPlaceFoot(times, [0.5, 1.5]),
      },
      intervals,
      mode: "in-place",
      groundVelocity: { x: -1, y: 0 },
    });
    expect(gait.strideLengthM).toBeCloseTo(1, 6);
    expect(gait.stepLengthM).toBeCloseTo(0.5, 6);
    expect(gait.strideSource).toBe("in-place-estimate");
    expect(gait.stepFrequencySpm).toBeCloseTo(120, 6);
  });

  it("returns N/A when the virtual ground speed is unknown", () => {
    const times = timesFor(DURATION, DT);
    const intervals: ContactInterval[] = [makeInterval("left", 0, 0.4, 0, 4)];
    const gait = computeGait({
      durationS: DURATION,
      rootPosition: new Float32Array(times.length * 3),
      footPosition: { left: new Float32Array(times.length * 3), right: new Float32Array(times.length * 3) },
      intervals,
      mode: "in-place",
      groundVelocity: null,
    });
    expect(gait.strideLengthM).toBeNull();
    expect(gait.stepLengthM).toBeNull();
    expect(gait.strideSource).toBe("unavailable");
    expect(gait.stepFrequencySpm).toBeNull();
  });
});

describe("single-cycle stride fallback", () => {
  it("estimates the stride from root travel when no same-foot pair exists", () => {
    const times = timesFor(0.8, 0.1);
    const intervals: ContactInterval[] = [
      makeInterval("left", 0, 0.4, 0, 4),
      makeInterval("right", 0.4, 0.8, 4, 8),
    ];
    const rootPosition = rootPath(times, 2.2);
    const gait = computeGait({
      durationS: 0.8,
      rootPosition,
      footPosition: { left: new Float32Array(times.length * 3), right: new Float32Array(times.length * 3) },
      intervals,
      mode: "root-motion",
      groundVelocity: null,
    });
    expect(gait.strideSource).toBe("root-motion");
    expect(gait.strideLengthM).toBeCloseTo(1.76, 6);
    expect(gait.stepLengthM).toBeCloseTo(0.88, 6);
  });
});

describe("circular gait statistics for a loop segment", () => {
  it("merges a stance wrapped around the clip boundary", () => {
    const times = timesFor(1.2, 0.1);
    const rootPosition = rootPath(times, 0.9);
    const intervals: ContactInterval[] = [
      makeInterval("left", 0, 0.6, 0, 6),
      makeInterval("right", 0, 0.04, 0, 0),
      makeInterval("right", 0.6, 1.2, 6, 12),
    ];
    const gait = computeGait({
      durationS: 1.2,
      rootPosition,
      footPosition: { left: new Float32Array(times.length * 3), right: new Float32Array(times.length * 3) },
      intervals,
      mode: "root-motion",
      groundVelocity: null,
      circular: true,
    });
    expect(gait.stepFrequencySpm).toBeCloseTo(100, 6);
    expect(gait.cycleFrequencyCpm).toBeCloseTo(50, 6);
    expect(gait.strideLengthM).toBeCloseTo(1.08, 6);
    expect(gait.stepLengthM).toBeCloseTo(0.54, 6);
    expect(gait.strideSource).toBe("root-motion");
    expect(gait.stanceRatio ?? 0).toBeGreaterThan(0.4);
    expect(gait.phaseOffset ?? 0).toBeGreaterThan(0.4);
    expect(gait.phaseOffset ?? 0).toBeLessThan(0.6);
  });
});

describe("empty gait input", () => {
  it("reports every metric as unavailable", () => {
    const times = timesFor(1, DT);
    const gait = computeGait({
      durationS: 1,
      rootPosition: new Float32Array(times.length * 3),
      footPosition: { left: new Float32Array(times.length * 3), right: new Float32Array(times.length * 3) },
      intervals: [],
      mode: "root-motion",
      groundVelocity: null,
    });
    expect(gait.stepFrequencySpm).toBeNull();
    expect(gait.cycleFrequencyCpm).toBeNull();
    expect(gait.strideLengthM).toBeNull();
    expect(gait.stanceRatio).toBeNull();
    expect(gait.phaseOffset).toBeNull();
    expect(gait.strideSource).toBe("unavailable");
  });
});
