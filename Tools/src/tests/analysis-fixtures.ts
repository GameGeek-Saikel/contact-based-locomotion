/** Shared builders for the analysis unit tests. */

import type {
  AnalysisMetrics,
  AnalysisSeries,
  ClipLoopClassification,
  ComMetrics,
  ContactInterval,
  ContactMetrics,
  FootMetrics,
  FootSeries,
  ForceMetrics,
  GaitMetrics,
  JumpMetrics,
  RootMetrics,
} from "../types/analysis";
import type { Foot } from "../types/common";

export function makeRootMetrics(overrides: Partial<RootMetrics> = {}): RootMetrics {
  return {
    horizontalDisplacementM: null,
    forwardDisplacementM: null,
    meanSpeedMps: null,
    medianSpeedMps: null,
    p95SpeedMps: null,
    maxSpeedMps: null,
    maxAccelerationMps2: null,
    maxDecelerationMps2: null,
    meanAccelerationMps2: null,
    maxYawRateRadS: null,
    meanYawRateRadS: null,
    travelDirection: null,
    ...overrides,
  };
}

export function makeContactMetrics(overrides: Partial<ContactMetrics> = {}): ContactMetrics {
  return {
    leftCount: 0,
    rightCount: 0,
    leftContactTimeS: 0,
    rightContactTimeS: 0,
    leftStanceRatio: null,
    rightStanceRatio: null,
    doubleSupportS: 0,
    flightS: 0,
    groundedRatio: 0,
    ...overrides,
  };
}

export function makeGaitMetrics(overrides: Partial<GaitMetrics> = {}): GaitMetrics {
  return {
    stepFrequencySpm: null,
    cycleFrequencyCpm: null,
    strideLengthM: null,
    stepLengthM: null,
    strideSource: "unavailable",
    stanceRatio: null,
    stanceDurationDeltaS: null,
    stepLengthDeltaM: null,
    phaseOffset: null,
    ...overrides,
  };
}

export function makeFootMetrics(overrides: Partial<FootMetrics> = {}): FootMetrics {
  return {
    maxFootLiftM: null,
    contactHeightMeanM: null,
    contactHeightP95M: null,
    maxSlipDistanceM: null,
    maxContactYawDeg: null,
    maxContactYawRateDegS: null,
    totalSlipDistanceM: null,
    slipRatio: null,
    maxSlipSpeedMps: null,
    minClearanceM: null,
    ...overrides,
  };
}

export function makeComMetrics(overrides: Partial<ComMetrics> = {}): ComMetrics {
  return {
    heightMinM: null,
    heightMaxM: null,
    heightMeanM: null,
    maxAccelerationMps2: null,
    outsideSupportRatio: null,
    ...overrides,
  };
}

export function makeForceMetrics(overrides: Partial<ForceMetrics> = {}): ForceMetrics {
  return {
    maxVerticalGrfN: null,
    meanVerticalGrfN: null,
    maxResultantGrfN: null,
    maxFrictionRequired: null,
    meanFrictionRequired: null,
    maxFrictionRequiredGrounded: null,
    ...overrides,
  };
}

export function makeJumpMetrics(overrides: Partial<JumpMetrics> = {}): JumpMetrics {
  return {
    detected: false,
    takeoffTimeS: null,
    landTimeS: null,
    flightTimeS: null,
    peakComHeightM: null,
    jumpHeightM: null,
    takeoffSpeedMps: null,
    ...overrides,
  };
}

/** Metrics with every value set to its N/A baseline. */
export function makeMetrics(
  input: {
    root?: Partial<RootMetrics>;
    contact?: Partial<ContactMetrics>;
    gait?: Partial<GaitMetrics>;
    foot?: Partial<FootMetrics>;
    com?: Partial<ComMetrics>;
    force?: Partial<ForceMetrics>;
    jump?: Partial<JumpMetrics>;
    durationS?: number;
    sampleCount?: number;
    effectiveSampleRateHz?: number;
  } = {},
): AnalysisMetrics {
  return {
    durationS: input.durationS ?? 1,
    sampleCount: input.sampleCount ?? 120,
    effectiveSampleRateHz: input.effectiveSampleRateHz ?? 120,
    root: makeRootMetrics(input.root),
    contact: makeContactMetrics(input.contact),
    gait: makeGaitMetrics(input.gait),
    foot: makeFootMetrics(input.foot),
    com: makeComMetrics(input.com),
    force: makeForceMetrics(input.force),
    jump: makeJumpMetrics(input.jump),
  };
}

export function makeFootSeries(sampleCount = 4): FootSeries {
  return {
    position: new Float32Array(sampleCount * 3),
    speed: new Float32Array(sampleCount),
    height: new Float32Array(sampleCount),
    contact: new Uint8Array(sampleCount),
    slipDistance: new Float32Array(sampleCount),
  };
}

/** Minimal analysis series with uniform sample times. */
export function makeSeries(sampleCount = 11, sampleRate = 10): AnalysisSeries {
  const times = new Float32Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) times[index] = index / sampleRate;
  const feet: Record<Foot, FootSeries> = { left: makeFootSeries(sampleCount), right: makeFootSeries(sampleCount) };
  return {
    sampleRate,
    sampleCount,
    times,
    rootPosition: new Float32Array(sampleCount * 3),
    rootVelocity: new Float32Array(sampleCount * 3),
    rootAcceleration: new Float32Array(sampleCount * 3),
    rootYaw: new Float32Array(sampleCount),
    rootYawRate: new Float32Array(sampleCount),
    comPosition: new Float32Array(sampleCount * 3),
    comVelocity: new Float32Array(sampleCount * 3),
    comAcceleration: new Float32Array(sampleCount * 3),
    feet,
    grf: new Float32Array(sampleCount * 3),
    frictionRequired: new Float32Array(sampleCount),
    supportArea: new Float32Array(sampleCount),
    supportHull: new Float32Array(sampleCount * 8 * 3),
    supportHullCount: new Uint8Array(sampleCount),
    comOutsideSupport: new Uint8Array(sampleCount),
  };
}

/** Loop classification with neutral features, for result fixtures that do not test the mode. */
export function makeLoopClassification(
  overrides: Partial<ClipLoopClassification> = {},
): ClipLoopClassification {
  return {
    mode: "loop",
    autoMode: "loop",
    source: "auto",
    confidence: "high",
    score: 0.6,
    reason: "循环：测试数据。",
    evidence: ["测试数据。"],
    features: {
      poseRangeRatio: 0,
      poseStepRatio: 0,
      rootYawDeltaDeg: 0,
      rootSpeedChangeRatio: 0,
      periodicity: 0.9,
      cycles: 2,
      completedContactRuns: 2,
      boundaryGrounded: "both",
      boundaryHeightRatio: 0,
      footMotionRangeM: 0.1,
      nameHint: "loop",
      durationS: 1,
    },
    ...overrides,
  };
}

export function makeInterval(
  foot: Foot,
  startTime: number,
  endTime: number,
  startIndex: number,
  endIndex: number,
  overrides: Partial<ContactInterval> = {},
): ContactInterval {
  return {
    foot,
    startTime,
    endTime,
    durationS: endTime - startTime,
    startIndex,
    endIndex,
    meanHeightM: 0,
    slipDistanceM: 0,
    maxSlipSpeedMps: 0,
    stable: true,
    ...overrides,
  };
}
