import { describe, expect, it } from "vitest";
import { estimateGroundVelocity, refineGroundVelocityWithSolePoints } from "../core/analysis/slip";
import { runPostprocess, type PostprocessOptions, type RawSampledClip } from "../core/analysis/postprocess";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";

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
