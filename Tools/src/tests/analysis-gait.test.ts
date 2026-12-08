// Merged Studio tests: analysis-gait, analysis-inplace, analysis-loop, analysis-readouts, analysis-series.

import { describe, expect, it } from "vitest";
import { computeGait } from "../core/analysis/gait";
import type { AnalysisResult, ContactInterval, MetricReadout } from "../types/analysis";
import { makeInterval, makeLoopClassification, makeMetrics, makeSeries } from "./analysis-fixtures";
import { estimateGroundVelocity, refineGroundVelocityWithSolePoints } from "../core/analysis/slip";
import { runPostprocess, type PostprocessOptions, type RawSampledClip } from "../core/analysis/postprocess";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import * as THREE from "three";
import { classifyClipLoop, logicalContacts, type ClipTrackLike } from "../core/analysis/loop";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { buildTimelineModel } from "../core/timeline/timelineMath";
import { createDefaultSoleReport } from "../state/defaults";
import { buildReadouts, type ReadoutContext } from "../core/analysis/readouts";
import { clampIndex, contactAt, contactingFeet, indexAtTime, interpolateScalar, interpolateVec3, isFootInContact, maxVectorMagnitude, readScalar, readVec3, timeAt } from "../core/analysis/series";

// ---- analysis-gait ----
{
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
}

// ---- analysis-inplace ----
{
type Point = [number, number, number];
type FootPlan = (time: number) => Point[];

interface RawOptions {
  durationS?: number;
  sampleRateHz?: number;
  rootX?: (time: number) => number;
  comX?: (time: number) => number;
  left?: FootPlan;
  right?: FootPlan;
}

function buildRaw(options: RawOptions = {}): RawSampledClip {
  const durationS = options.durationS ?? 2;
  const sampleRateHz = options.sampleRateHz ?? 60;
  const sampleCount = Math.max(2, Math.round(durationS * sampleRateHz) + 1);
  const effectiveSampleRateHz = (sampleCount - 1) / durationS;
  const times = new Float32Array(sampleCount);
  const rootPosition = new Float32Array(sampleCount * 3);
  const comPosition = new Float32Array(sampleCount * 3);
  const rootYaw = new Float32Array(sampleCount);
  const leftPlan = options.left ?? (() => [[0, 0, 0]] as Point[]);
  const rightPlan = options.right ?? (() => [[0, 0, 0]] as Point[]);
  const leftSamples: Point[][] = [];
  const rightSamples: Point[][] = [];
  for (let index = 0; index < sampleCount; index += 1) {
    const time = index / effectiveSampleRateHz;
    times[index] = time;
    rootPosition[index * 3] = options.rootX === undefined ? 0 : options.rootX(time);
    rootPosition[index * 3 + 2] = 1;
    comPosition[index * 3] = options.comX === undefined ? rootPosition[index * 3] ?? 0 : options.comX(time);
    comPosition[index * 3 + 2] = 1;
    leftSamples.push(leftPlan(time));
    rightSamples.push(rightPlan(time));
  }
  const pointCount = 1;
  const pack = (samples: Point[][]): Float32Array => {
    const packed = new Float32Array(sampleCount * pointCount * 3);
    for (let index = 0; index < sampleCount; index += 1) {
      // Fixture tuples are [forward, height, right]; pack them as studio [X, Y, Z].
      const point = samples[index]?.[0] ?? [0, 0, 0];
      const base = index * pointCount * 3;
      packed[base] = point[0];
      packed[base + 1] = point[2];
      packed[base + 2] = point[1];
    }
    return packed;
  };
  return {
    durationS,
    requestedSampleRateHz: sampleRateHz,
    effectiveSampleRateHz,
    sampleCount,
    times,
    rootPosition,
    rootYaw,
    comPosition,
    feet: {
      left: {
        solePoints: pack(leftSamples),
        pointCount,
        heelProbe: pack(leftSamples),
        toeProbe: pack(leftSamples),
        toeTipProbe: pack(leftSamples),
        toePosition: null,
      },
      right: {
        solePoints: pack(rightSamples),
        pointCount,
        heelProbe: pack(rightSamples),
        toeProbe: pack(rightSamples),
        toeTipProbe: pack(rightSamples),
        toePosition: null,
      },
    },
    soleMethod: { left: "bone-offset", right: "bone-offset" },
    solePointCount: { left: pointCount, right: pointCount },
    soleOffsetM: { left: 0, right: 0 },
    bindLowestHeightM: { left: null, right: null },
    soleNote: { left: "test", right: "test" },
    missingBones: [],
    hipsAvailable: true,
    comBoneCount: 5,
  };
}

function makeOptions(): PostprocessOptions {
  return {
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    mass: 80,
    contactOffsets: { left: 0, right: 0 },
    unitScale: 1,
    clipLoop: true,
  };
}

const CYCLE_S = 1;
const STANCE_S = 0.5;
const PLANT_X = 0.3;
const LIFT_M = 0.08;

/** In-place walk: the planted sole travels backward at 1 m/s, the swing sole moves forward. */
function inPlaceFoot(time: number): Point[] {
  const phase = ((time % CYCLE_S) + CYCLE_S) % CYCLE_S;
  if (phase <= STANCE_S) return [[PLANT_X - phase, 0, 0]];
  const progress = (phase - STANCE_S) / (CYCLE_S - STANCE_S);
  return [[PLANT_X - STANCE_S + progress * STANCE_S, Math.sin(Math.PI * progress) * LIFT_M, 0]];
}

function rightInPlace(time: number): Point[] {
  return inPlaceFoot(time + STANCE_S);
}

/** Root-motion walk: plant positions advance by 1 m per cycle, soles are static during stance. */
function rootWalkFoot(time: number, offset: number): Point[] {
  const shifted = time + offset;
  const cycle = Math.floor(shifted);
  const phase = shifted - cycle;
  if (phase <= STANCE_S) return [[cycle - offset, 0, 0]];
  const progress = (phase - STANCE_S) / (CYCLE_S - STANCE_S);
  return [[cycle - offset + progress, Math.sin(Math.PI * progress) * LIFT_M, 0]];
}

describe("virtual ground velocity estimate", () => {
  it("recovers a constant support-phase velocity", () => {
    const sampleCount = 120;
    const positions = { left: new Float32Array(sampleCount * 3), right: new Float32Array(sampleCount * 3) };
    const heights = { left: new Float32Array(sampleCount), right: new Float32Array(sampleCount) };
    const velocities = { left: new Float32Array(sampleCount * 3), right: new Float32Array(sampleCount * 3) };
    heights.right.fill(0.3);
    for (let index = 0; index < sampleCount; index += 1) velocities.left[index * 3] = -1;
    const estimate = estimateGroundVelocity({ positions, heights, velocities, sampleCount, sampleRateHz: 60, supportHeightLimitM: 0.05 });
    expect(estimate.velocity).not.toBeNull();
    expect(estimate.velocity?.x ?? 0).toBeCloseTo(-1, 6);
    expect(estimate.residualMps ?? 1).toBeLessThan(0.01);
    expect(estimate.candidateFrames).toBeGreaterThan(10);
  });

  it("does not invent motion for a static clip", () => {
    const sampleCount = 120;
    const positions = { left: new Float32Array(sampleCount * 3), right: new Float32Array(sampleCount * 3) };
    const heights = { left: new Float32Array(sampleCount), right: new Float32Array(sampleCount) };
    const velocities = { left: new Float32Array(sampleCount * 3), right: new Float32Array(sampleCount * 3) };
    const estimate = estimateGroundVelocity({ positions, heights, velocities, sampleCount, sampleRateHz: 60, supportHeightLimitM: 0.05 });
    expect(estimate.velocity).not.toBeNull();
    expect(Math.hypot(estimate.velocity?.x ?? 0, estimate.velocity?.y ?? 0)).toBeLessThan(1e-6);
    expect(estimate.reason).toBeNull();
  });

  it("reports a reason when the support frames are too few", () => {
    const sampleCount = 5;
    const positions = { left: new Float32Array(sampleCount * 3), right: new Float32Array(sampleCount * 3) };
    const heights = { left: new Float32Array(sampleCount), right: new Float32Array(sampleCount) };
    const velocities = { left: new Float32Array(sampleCount * 3), right: new Float32Array(sampleCount * 3) };
    const estimate = estimateGroundVelocity({ positions, heights, velocities, sampleCount, sampleRateHz: 60, supportHeightLimitM: 0.05 });
    expect(estimate.velocity).toBeNull();
    expect(estimate.reason ?? "").toContain("support candidate");
  });
});

describe("sole-point ground refinement", () => {
  function packedVelocities(sampleCount: number, points: Array<[number, number]>): Float32Array {
    const packed = new Float32Array(sampleCount * points.length * 3);
    for (let index = 0; index < sampleCount; index += 1) {
      for (let point = 0; point < points.length; point += 1) {
        const base = (index * points.length + point) * 3;
        packed[base] = points[point]?.[0] ?? 0;
        packed[base + 1] = points[point]?.[1] ?? 0;
      }
    }
    return packed;
  }

  it("recovers a sideways ground from planted points that disagree with the lower probe", () => {
    const sampleCount = 20;
    const estimate = refineGroundVelocityWithSolePoints({
      pointVelocities: {
        left: packedVelocities(sampleCount, [[0, -0.61], [0.02, -0.6], [0.03, 2.4]]),
        right: new Float32Array(sampleCount * 3 * 3),
      },
      pointCount: { left: 3, right: 3 },
      contactFlags: {
        left: new Uint8Array(sampleCount).fill(1),
        right: new Uint8Array(sampleCount),
      },
      sampleCount,
    });
    expect(estimate.velocity?.x ?? 1).toBeCloseTo(0.01, 1);
    expect(estimate.velocity?.y ?? 0).toBeCloseTo(-0.61, 1);
  });

  it("rejects sole points that do not share one ground", () => {
    const sampleCount = 20;
    const estimate = refineGroundVelocityWithSolePoints({
      pointVelocities: {
        left: packedVelocities(sampleCount, [[2.5, 0], [-2.5, 0]]),
        right: new Float32Array(sampleCount * 2 * 3),
      },
      pointCount: { left: 2, right: 2 },
      contactFlags: {
        left: new Uint8Array(sampleCount).fill(1),
        right: new Uint8Array(sampleCount),
      },
      sampleCount,
    });
    expect(estimate.velocity).toBeNull();
  });
});

describe("in-place contact frame", () => {
  it("detects the virtual ground walk instead of rejecting every stance frame", () => {
    const result = runPostprocess(
      buildRaw({ durationS: 2, sampleRateHz: 60, left: inPlaceFoot, right: rightInPlace }),
      makeOptions(),
    );
    expect(result.rootMotionDetected).toBe("in-place");
    expect(result.metrics.contact.leftCount).toBeGreaterThanOrEqual(2);
    expect(result.metrics.contact.rightCount).toBeGreaterThanOrEqual(2);
    expect(result.metrics.contact.groundedRatio).toBeGreaterThan(0.9);
    expect(result.metrics.contact.leftStanceRatio ?? 0).toBeGreaterThanOrEqual(0.4);
    expect(result.metrics.contact.leftStanceRatio ?? 1).toBeLessThanOrEqual(0.6);
    expect(result.metrics.contact.rightStanceRatio ?? 0).toBeGreaterThanOrEqual(0.4);
    expect(result.metrics.contact.rightStanceRatio ?? 1).toBeLessThanOrEqual(0.6);
    expect(result.metrics.foot.maxSlipDistanceM).not.toBeNull();
    // The fixture lifts the foot immediately at the end of stance, so the last few contact
    // frames legitimately slide; the slip must stay below the project warning threshold.
    expect(result.metrics.foot.maxSlipDistanceM ?? 1).toBeLessThan(0.08);
    const stride = result.metrics.gait.strideLengthM ?? 0;
    expect(stride).toBeGreaterThan(0.8);
    expect(stride).toBeLessThan(1.2);
    expect(result.metrics.gait.strideSource).toBe("in-place-estimate");
    expect(result.metrics.gait.stepFrequencySpm ?? 0).toBeGreaterThan(100);
    expect(result.metrics.gait.stepFrequencySpm ?? 0).toBeLessThan(140);
    expect(result.warnings.some((warning) => warning.code === "no-stable-contact")).toBe(false);
    expect(result.warnings.some((warning) => warning.code === "contact-slip")).toBe(false);
  });

  it("keeps root-motion clips in the world frame", () => {
    const raw = buildRaw({
      durationS: 2,
      sampleRateHz: 60,
      rootX: (time) => time,
      comX: (time) => time,
      left: (time) => rootWalkFoot(time, 0),
      right: (time) => rootWalkFoot(time, 0.5),
    });
    const result = runPostprocess(raw, makeOptions());
    expect(result.rootMotionDetected).toBe("root-motion");
    expect(result.metrics.contact.leftCount).toBeGreaterThanOrEqual(2);
    expect(result.metrics.contact.rightCount).toBeGreaterThanOrEqual(2);
    expect(result.metrics.foot.maxSlipDistanceM).not.toBeNull();
    expect(result.metrics.foot.maxSlipDistanceM ?? 1).toBeLessThan(0.08);
    expect(result.metrics.gait.strideSource).toBe("root-motion");
    expect(result.metrics.gait.strideLengthM ?? 0).toBeCloseTo(1, 1);
    expect(result.warnings.some((warning) => warning.code === "contact-slip")).toBe(false);
  });

  it("does not create contacts for a static clip held above the world ground", () => {
    const raw = buildRaw({ left: () => [[0, 0.2, 0]], right: () => [[0, 0.2, 0]] });
    const options = makeOptions();
    options.settings.contactHeightToleranceM = 0.03;
    const result = runPostprocess(raw, options);
    expect(result.contacts.length).toBe(0);
    expect(result.warnings.some((warning) => warning.code === "no-stable-contact")).toBe(true);
    // No support frame lies near the ground, so the virtual ground velocity is unavailable.
    expect(result.metrics.foot.maxSlipDistanceM).toBeNull();
    const slip = result.readouts.find((row) => row.id === "foot.maxSlip");
    expect(slip?.display).toBe("N/A");
    expect(slip?.note ?? "").toContain("In-place");
  });
});
}

// ---- analysis-loop ----
{
type Point = [number, number, number];

/** Quaternion track values for a rotation about Z, degrees. */
function quaternionKeys(degrees: readonly number[]): number[] {
  const values: number[] = [];
  for (const degree of degrees) {
    const half = (degree * Math.PI) / 360;
    values.push(0, 0, Math.sin(half), Math.cos(half));
  }
  return values;
}

function poseTrack(degrees: readonly number[]): ClipTrackLike {
  const times = degrees.map((_, index) => index / (degrees.length - 1));
  return new THREE.QuaternionKeyframeTrack("hip.quaternion", times, quaternionKeys(degrees));
}

function feetFor(heights: readonly ((time: number) => number)[], sampleCount: number): {
  left: { height: Float32Array; position: Float32Array };
  right: { height: Float32Array; position: Float32Array };
} {
  const left = new Float32Array(sampleCount);
  const right = new Float32Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    const time = index / (sampleCount - 1);
    left[index] = (heights[0] ?? (() => 0))(time);
    right[index] = (heights[1] ?? (() => 0))(time);
  }
  return {
    left: { height: left, position: new Float32Array(sampleCount * 3) },
    right: { height: right, position: new Float32Array(sampleCount * 3) },
  };
}

/** A clip that returns to its start pose, keeps its heading, and repeats twice. */
function loopMotion(sampleCount = 101): {
  tracks: ClipTrackLike[];
  rootPosition: Float32Array;
  rootYaw: Float32Array;
  feet: ReturnType<typeof feetFor>;
} {
  const rootPosition = new Float32Array(sampleCount * 3);
  const rootYaw = new Float32Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    const time = index / (sampleCount - 1);
    rootPosition[index * 3] = time;
  }
  return {
    tracks: [poseTrack([0, 30, 60, 30, 0])],
    rootPosition,
    rootYaw,
    feet: feetFor([
      (time) => 0.1 * (1 - Math.cos(4 * Math.PI * time)),
      (time) => 0.1 * (1 - Math.cos(4 * Math.PI * time + Math.PI)),
    ], sampleCount),
  };
}

/** A transition that starts and ends in different poses and headings. */
function onceMotion(sampleCount = 101): {
  tracks: ClipTrackLike[];
  rootPosition: Float32Array;
  rootYaw: Float32Array;
  feet: ReturnType<typeof feetFor>;
} {
  const rootPosition = new Float32Array(sampleCount * 3);
  const rootYaw = new Float32Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    const time = index / (sampleCount - 1);
    rootPosition[index * 3] = time * time;
    rootYaw[index] = (Math.PI / 2) * time;
  }
  return {
    tracks: [poseTrack([0, 30, 60, 90, 120])],
    rootPosition,
    rootYaw,
    feet: feetFor([
      (time) => time * 0.4,
      () => 0.2,
    ], sampleCount),
  };
}

function classify(name: string, motion: ReturnType<typeof loopMotion>, override: "loop" | "once" | null = null) {
  return classifyClipLoop({
    clipName: name,
    durationS: 1,
    tracks: motion.tracks,
    rootPosition: motion.rootPosition,
    rootYaw: motion.rootYaw,
    feet: motion.feet,
    sampleCount: motion.feet.left.height.length,
    rootBoneName: "root",
    groundToleranceM: 0.01,
    metadataHint: null,
    override,
  });
}

describe("loop classifier", () => {
  it("uses motion evidence to call a seamless clip a loop without a name hint", () => {
    const result = classify("CustomClip", loopMotion());
    expect(result.mode).toBe("loop");
    expect(result.source).toBe("auto");
    expect(result.features.poseRangeRatio ?? 1).toBeLessThan(0.1);
    expect(result.features.cycles ?? 0).toBeGreaterThanOrEqual(1.5);
    expect(result.evidence.length).toBeGreaterThan(1);
  });

  it("calls a pose-changing transition one-shot without a name hint", () => {
    const result = classify("CustomClip", onceMotion());
    expect(result.mode).toBe("once");
    expect(result.features.poseRangeRatio ?? 0).toBeGreaterThan(0.5);
    expect(result.features.rootYawDeltaDeg ?? 0).toBeGreaterThan(60);
  });

  it("does not let tiny bone translations drag the pose seam to zero", () => {
    const motion = onceMotion();
    const tiny = Array.from({ length: 8 }, (_, index) =>
      new THREE.VectorKeyframeTrack(`finger_${index}.position`, [0, 1], [0, 0, 0, 0.01, 0, 0]),
    );
    const result = classifyClipLoop({
      clipName: "CustomClip",
      durationS: 1,
      tracks: [...motion.tracks, ...tiny],
      rootPosition: motion.rootPosition,
      rootYaw: motion.rootYaw,
      feet: motion.feet,
      sampleCount: motion.feet.left.height.length,
      rootBoneName: "root",
      groundToleranceM: 0.01,
      metadataHint: null,
    });
    expect(result.features.poseRangeRatio ?? 0).toBeGreaterThan(0.15);
    expect(result.mode).toBe("once");
  });

  it("overrides a loop name when the motion is a transition", () => {
    const result = classify("Walk_Fwd_Loop", onceMotion());
    expect(result.features.nameHint).toBe("loop");
    expect(result.mode).toBe("once");
  });

  it("overrides an Enter name when the motion is a seamless loop", () => {
    const result = classify("Jog_Fwd_Enter", loopMotion());
    expect(result.features.nameHint).toBe("once");
    expect(result.mode).toBe("loop");
  });

  it("keeps the automatic mode when a manual correction is applied", () => {
    const result = classify("CustomClip", onceMotion(), "loop");
    expect(result.mode).toBe("loop");
    expect(result.autoMode).toBe("once");
    expect(result.source).toBe("manual");
    expect(result.confidence).toBe("high");
    expect(result.reason).toContain("Manually");
  });

  it("groups the two fragments of a wrapped contact into one logical stance", () => {
    const head = makeInterval("left", 0, 0.2, 0, 20, { loopWrapGroup: "loop-left", loopWrapContinuation: true });
    const tail = makeInterval("left", 0.8, 1, 80, 100, { loopWrapGroup: "loop-left" });
    const groups = logicalContacts([head, tail]);
    expect(groups).toHaveLength(1);
    expect(groups[0]?.wrapped).toBe(true);
    expect(groups[0]?.anchor).toBe(tail);
    expect(groups[0]?.durationS).toBeCloseTo(0.4, 6);
  });
});

type FootPlan = (time: number) => Point[];

function buildRaw(plans: { left: FootPlan; right: FootPlan }, durationS = 1, sampleRateHz = 100): RawSampledClip {
  const sampleCount = Math.max(2, Math.round(durationS * sampleRateHz) + 1);
  const effectiveSampleRateHz = (sampleCount - 1) / durationS;
  const times = new Float32Array(sampleCount);
  const rootPosition = new Float32Array(sampleCount * 3);
  const comPosition = new Float32Array(sampleCount * 3);
  const rootYaw = new Float32Array(sampleCount);
  const left: Point[][] = [];
  const right: Point[][] = [];
  for (let index = 0; index < sampleCount; index += 1) {
    const time = index / effectiveSampleRateHz;
    times[index] = time;
    comPosition[index * 3 + 2] = 1;
    left.push(plans.left(time));
    right.push(plans.right(time));
  }
  const pack = (samples: Point[][]): Float32Array => {
    const packed = new Float32Array(sampleCount * 3);
    for (let index = 0; index < sampleCount; index += 1) {
      const point = samples[index]?.[0] ?? [0, 0, 0];
      packed[index * 3] = point[0];
      packed[index * 3 + 1] = point[1];
      packed[index * 3 + 2] = point[2];
    }
    return packed;
  };
  const leftPoints = pack(left);
  const rightPoints = pack(right);
  return {
    durationS,
    requestedSampleRateHz: sampleRateHz,
    effectiveSampleRateHz,
    sampleCount,
    times,
    rootPosition,
    rootYaw,
    comPosition,
    feet: {
      left: { solePoints: leftPoints, pointCount: 1, heelProbe: leftPoints, toeProbe: leftPoints, toeTipProbe: leftPoints, toePosition: null },
      right: { solePoints: rightPoints, pointCount: 1, heelProbe: rightPoints, toeProbe: rightPoints, toeTipProbe: rightPoints, toePosition: null },
    },
    soleMethod: { left: "bone-offset", right: "bone-offset" },
    solePointCount: { left: 1, right: 1 },
    soleOffsetM: { left: 0, right: 0 },
    bindLowestHeightM: { left: null, right: null },
    soleNote: { left: "test", right: "test" },
    missingBones: [],
    hipsAvailable: true,
    comBoneCount: 5,
  };
}

function options(clipLoop: boolean): PostprocessOptions {
  return {
    settings: { ...createDefaultAnalysisSettings(), contactHeightToleranceM: 0.005 },
    tuning: createDefaultTuningSettings(),
    mass: 80,
    contactOffsets: { left: 0, right: 0 },
    unitScale: 1,
    clipLoop,
  };
}

/** Left stance crosses the clip boundary; right stance sits in the middle. */
function boundaryWalk(): RawSampledClip {
  return buildRaw({
    left: (time) => [[0, 0, time <= 0.2 || time >= 0.8 ? 0 : 0.1]],
    right: (time) => [[0, 0, time > 0.3 && time < 0.7 ? 0 : 0.1]],
  });
}

describe("loop boundary contacts", () => {
  it("joins the first and last contact of a loop clip and counts it once", () => {
    const result = runPostprocess(boundaryWalk(), options(true));
    const left = result.contacts.filter((contact) => contact.foot === "left");
    expect(left).toHaveLength(2);
    expect(left.every((contact) => contact.loopWrapGroup === "loop-left")).toBe(true);
    expect(left.filter((contact) => contact.loopWrapContinuation === true)).toHaveLength(1);
    expect(result.metrics.contact.leftCount).toBe(1);
    expect(result.metrics.contact.rightCount).toBe(1);
    // The synthetic contact event keeps the real touchdown but drops the boundary duplicate.
    const leftStarts = result.events.filter((event) => event.kind === "contact-start" && event.foot === "left");
    expect(leftStarts).toHaveLength(1);
    expect(leftStarts[0]?.time).toBeCloseTo(0.8, 2);
  });

  it("keeps the two edge contacts separate for a one-shot transition", () => {
    const result = runPostprocess(boundaryWalk(), options(false));
    const left = result.contacts.filter((contact) => contact.foot === "left");
    expect(left).toHaveLength(2);
    expect(left.every((contact) => contact.loopWrapGroup === undefined)).toBe(true);
    expect(result.metrics.contact.leftCount).toBe(2);
  });

  it("writes one generated row per logical stance", () => {
    const head = makeInterval("left", 0, 0.2, 0, 20, { loopWrapGroup: "loop-left", loopWrapContinuation: true });
    const tail = makeInterval("left", 0.8, 1, 80, 100, { loopWrapGroup: "loop-left" });
    const right = makeInterval("right", 0.3, 0.7, 30, 70);
    const analysis: AnalysisResult = {
      clipName: "CustomClip",
      clipRole: "walk",
      loop: makeLoopClassification(),
      status: "ok",
      metrics: makeMetrics({ durationS: 1, sampleCount: 101, effectiveSampleRateHz: 100 }),
      readouts: [],
      series: makeSeries(101, 100),
      contacts: [head, tail, right],
      events: [],
      warnings: [],
      confidence: { level: "high", reasons: [] },
      missingBones: [],
      sole: createDefaultSoleReport(),
      rootMotionDetected: "in-place",
      groundVelocity: null,
      timings: { samplingMs: 0, processingMs: 0, totalMs: 0, sampledFrames: 101, usedWorker: false },
      algorithmVersion: "test",
      settingsHash: "test",
    };
    const generated = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: { patternRegime: "walk", strideM: 1.4, cadenceMaxHz: 1.35, stanceWindowS: 0.62, solePointCount: 4, contactIndices: { left: [], right: [] } },
      direction: [1, 0],
    });
    expect(generated.contacts).toHaveLength(2);
    expect(generated.contacts.map((contact) => contact.part)).toEqual(["left", "right"]);
    expect(generated.binding.contactIndices).toEqual({ left: [0], right: [0] });
  });

  it("draws both edge bands but reports one contact in the timeline", () => {
    const head = makeInterval("left", 0, 0.2, 0, 20, { loopWrapGroup: "loop-left", loopWrapContinuation: true });
    const tail = makeInterval("left", 0.8, 1, 80, 100, { loopWrapGroup: "loop-left" });
    const contacts: ContactInterval[] = [head, tail];
    const result = { clipName: "clip", contacts, events: [] } as unknown as AnalysisResult;
    const model = buildTimelineModel({
      result,
      status: "ready",
      clipName: "clip",
      duration: 1,
      error: null,
      hasClips: true,
    });
    expect(model.bands).toHaveLength(2);
    expect(model.counts).toEqual({ leftContacts: 1, rightContacts: 0 });
  });
});
}

// ---- analysis-readouts ----
{
const GROUP_ORDER: readonly MetricReadout["group"][] = [
  "Root motion",
  "Contact",
  "Gait",
  "Foot",
  "Center of mass",
  "Force estimate",
  "Jump",
];

function context(overrides: Partial<ReadoutContext> = {}): ReadoutContext {
  return {
    metrics: makeMetrics(),
    strideNote: null,
    slipNote: null,
    supportNote: null,
    jumpNote: "No jump detected.",
    strideIsEstimate: false,
    forceNote: "Note: estimate.",
    ...overrides,
  };
}

describe("metric readouts", () => {
  it("has stable ids, readable labels, and definitions", () => {
    const rows = buildReadouts(context());
    const ids = new Set<string>();
    for (const row of rows) {
      expect(row.id.length).toBeGreaterThan(0);
      expect(ids.has(row.id)).toBe(false);
      ids.add(row.id);
      expect(row.label.length).toBeGreaterThan(0);
      expect(row.definition.length).toBeGreaterThan(8);
      expect(GROUP_ORDER).toContain(row.group);
    }
    expect(ids.size).toBeGreaterThan(30);
  });

  it("keeps the display order grouped from root motion to jump", () => {
    const rows = buildReadouts(context());
    let previous = 0;
    for (const row of rows) {
      const index = GROUP_ORDER.indexOf(row.group);
      expect(index).toBeGreaterThanOrEqual(previous);
      previous = index;
    }
    expect(rows[0]?.id).toBe("root.duration");
    expect(rows[rows.length - 1]?.id).toBe("jump.takeoffSpeed");
  });

  it("shows N/A for null metrics and carries the reason in the note", () => {
    const configured = context({
      strideNote: "stride reason",
      slipNote: "slip reason",
      supportNote: "support reason",
      jumpNote: "jump reason",
    });
    const rows = buildReadouts(configured);
    const byId = new Map(rows.map((row) => [row.id, row]));
    for (const row of rows) {
      if (row.value === null) expect(row.display).toBe("N/A");
      else expect(row.display).not.toBe("N/A");
    }
    expect(byId.get("gait.strideLength")?.note).toBe("stride reason");
    expect(byId.get("foot.maxSlip")?.note).toBe("slip reason");
    expect(byId.get("com.outsideSupport")?.note).toBe("support reason");
    expect(byId.get("jump.height")?.note).toBe("jump reason");
    expect(byId.get("jump.detected")?.display).toBe("Not detected");
    expect(byId.get("jump.detected")?.value).toBe(0);
  });

  it("formats ratios as percentages and keeps the raw value for sorting", () => {
    const rows = buildReadouts(
      context({ metrics: makeMetrics({ contact: { leftStanceRatio: 0.5, groundedRatio: 0.75 } }) }),
    );
    const stance = rows.find((row) => row.id === "contact.leftStanceRatio");
    expect(stance?.display).toBe("50.0%");
    expect(stance?.value).toBeCloseTo(0.5, 8);
    expect(rows.find((row) => row.id === "contact.groundedRatio")?.display).toBe("75.0%");
  });

  it("labels force rows as estimates", () => {
    const rows = buildReadouts(
      context({ metrics: makeMetrics({ force: { maxVerticalGrfN: 800, meanVerticalGrfN: 760.5 } }) }),
    );
    const vertical = rows.find((row) => row.id === "force.maxVerticalGrf");
    expect(vertical?.display).toBe("800.0 N");
    expect(vertical?.note ?? "").toContain("estimate");
    expect(vertical?.definition).toContain("estimate");
  });

  it("marks an in-place stride as an estimate", () => {
    const rows = buildReadouts(
      context({
        metrics: makeMetrics({ gait: { strideLengthM: 1.2, stepLengthM: 0.6, strideSource: "in-place-estimate" } }),
        strideIsEstimate: true,
      }),
    );
    const stride = rows.find((row) => row.id === "gait.strideLength");
    expect(stride?.display).toBe("1.200 m");
    expect(stride?.note ?? "").toContain("estimate");
  });

  it("reports a detected jump with times, height, and speed", () => {
    const rows = buildReadouts(
      context({
        metrics: makeMetrics({
          jump: {
            detected: true,
            takeoffTimeS: 0.2,
            landTimeS: 0.5,
            flightTimeS: 0.3,
            peakComHeightM: 1.3,
            jumpHeightM: 0.3,
            takeoffSpeedMps: 1.4715,
          },
        }),
      }),
    );
    const byId = new Map(rows.map((row) => [row.id, row]));
    expect(byId.get("jump.detected")?.display).toBe("Detected");
    expect(byId.get("jump.flightTime")?.display).toBe("0.300 s");
    expect(byId.get("jump.height")?.value).toBeCloseTo(0.3, 8);
    expect(byId.get("jump.takeoffSpeed")?.note ?? "").toContain("Estimate");
  });
});
}

// ---- analysis-series ----
{
describe("series interpolation", () => {
  it("clamps sample indices into the series range", () => {
    const series = makeSeries(11, 10);
    expect(clampIndex(series, -3)).toBe(0);
    expect(clampIndex(series, 99)).toBe(10);
    expect(clampIndex(series, 4.9)).toBe(4);
  });

  it("maps times to the nearest sample and back", () => {
    const series = makeSeries(11, 10);
    expect(indexAtTime(series, 0.35)).toBe(4);
    expect(indexAtTime(series, 0.34)).toBe(3);
    expect(timeAt(series, 4)).toBeCloseTo(0.4, 8);
    expect(indexAtTime(series, 10)).toBe(10);
  });

  it("linearly interpolates packed vectors", () => {
    const series = makeSeries(11, 10);
    for (let index = 0; index < series.sampleCount; index += 1) {
      series.rootPosition[index * 3] = index * 2;
    }
    expect(interpolateVec3(series.rootPosition, series, 0.05)[0]).toBeCloseTo(1, 6);
    expect(interpolateVec3(series.rootPosition, series, 0.1)[0]).toBeCloseTo(2, 6);
    expect(interpolateVec3(series.rootPosition, series, 1.0)[0]).toBeCloseTo(20, 6);
  });

  it("linearly interpolates scalars", () => {
    const series = makeSeries(11, 10);
    for (let index = 0; index < series.sampleCount; index += 1) series.rootYaw[index] = index * 0.5;
    expect(interpolateScalar(series.rootYaw, series, 0.25)).toBeCloseTo(1.25, 6);
  });

  it("reads packed array values safely", () => {
    const array = new Float32Array([1, 2, 3, 4, 5, 6]);
    expect(readVec3(array, 1)).toEqual([4, 5, 6]);
    expect(readScalar(array, 5)).toBe(6);
    expect(readScalar(array, 99)).toBe(0);
  });

  it("measures the largest vector magnitude", () => {
    expect(maxVectorMagnitude(new Float32Array([3, 4, 0, 1, 0, 0]))).toBe(5);
  });
});

describe("contact lookups", () => {
  it("reports contact flags and intervals at a time", () => {
    const series = makeSeries(11, 10);
    series.feet.left.contact[2] = 1;
    series.feet.left.contact[3] = 1;
    const interval = makeInterval("left", 0.2, 0.3, 2, 3);
    const result: AnalysisResult = {
      clipName: "test",
      clipRole: "walk",
      loop: makeLoopClassification(),
      status: "ok",
      metrics: { durationS: 1, sampleCount: 11, effectiveSampleRateHz: 10 } as AnalysisResult["metrics"],
      readouts: [],
      series,
      contacts: [interval],
      events: [],
      warnings: [],
      confidence: { level: "medium", reasons: [] },
      missingBones: [],
      sole: {} as AnalysisResult["sole"],
      rootMotionDetected: "root-motion",
      groundVelocity: [0, 0],
      timings: { samplingMs: 0, processingMs: 0, totalMs: 0, sampledFrames: 11, usedWorker: false },
      algorithmVersion: "test",
      settingsHash: "test",
    };
    expect(isFootInContact(result, "left", 0.2)).toBe(true);
    expect(isFootInContact(result, "right", 0.2)).toBe(false);
    expect(contactingFeet(result, 0.25)).toEqual(["left"]);
    expect(contactAt(result, "left", 0.25)?.startIndex).toBe(2);
    expect(contactAt(result, "left", 0.9)).toBeNull();
  });
});
}
