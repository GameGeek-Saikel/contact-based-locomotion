import { describe, expect, it } from "vitest";
import type { AnalysisResult, AnalysisSeries } from "../../types/analysis";
import { ALGORITHM_VERSION } from "../../types/analysis";
import type { SoleReport } from "../../types/rig";
import type { PreviewDriveTrack } from "../../core/simulation/drivePreview";
import { bodyTrackSeries, buildChartSeries, indexAtTime, niceAxisMax, seriesMax } from "./chartSeries";

const SOLE: SoleReport = {
  left: { method: "skinned-vertices", offsetM: 0, pointCount: 2, referenceBone: "LeftFoot", bindLowestHeightM: 0.02, note: "test" },
  right: { method: "skinned-vertices", offsetM: 0, pointCount: 2, referenceBone: "RightFoot", bindLowestHeightM: 0.02, note: "test" },
};

function makeSeries(): AnalysisSeries {
  const sampleCount = 5;
  const times = new Float32Array([0, 0.1, 0.2, 0.3, 0.4]);
  const rootVelocity = new Float32Array(sampleCount * 3);
  const rootAcceleration = new Float32Array(sampleCount * 3);
  for (let index = 0; index < sampleCount; index += 1) {
    rootVelocity[index * 3] = 1.5;
    rootVelocity[index * 3 + 1] = 0.8;
    // Vertical motion is not part of the horizontal speed magnitude.
    rootVelocity[index * 3 + 2] = 9;
    rootAcceleration[index * 3] = 0.5;
    rootAcceleration[index * 3 + 1] = 0.4;
    rootAcceleration[index * 3 + 2] = 9;
  }
  return {
    sampleRate: 10,
    sampleCount,
    times,
    rootPosition: new Float32Array(sampleCount * 3),
    rootVelocity,
    rootAcceleration,
    rootYaw: new Float32Array(sampleCount),
    rootYawRate: new Float32Array(sampleCount),
    comPosition: new Float32Array(sampleCount * 3),
    comVelocity: new Float32Array(sampleCount * 3),
    comAcceleration: new Float32Array(sampleCount * 3),
    feet: {
      left: {
        position: new Float32Array(sampleCount * 3),
        speed: new Float32Array(sampleCount),
        height: new Float32Array([0, 0.1, 0.2, 0.1, 0]),
        contact: new Uint8Array([1, 1, 0, 0, 0]),
        slipDistance: new Float32Array(sampleCount),
      },
      right: {
        position: new Float32Array(sampleCount * 3),
        speed: new Float32Array(sampleCount),
        height: new Float32Array([0.3, 0.3, 0.3, 0.3, 0.3]),
        contact: new Uint8Array([0, 0, 0, 1, 1]),
        slipDistance: new Float32Array(sampleCount),
      },
    },
    grf: new Float32Array(sampleCount * 3),
    frictionRequired: new Float32Array([0.1, Number.NaN, 0.2, 0.3, 0.4]),
    supportArea: new Float32Array(sampleCount),
    supportHull: new Float32Array(sampleCount * 8 * 3),
    supportHullCount: new Uint8Array(sampleCount),
    comOutsideSupport: new Uint8Array(sampleCount),
  };
}

function makeResult(): AnalysisResult {
  return {
    clipName: "walk",
    clipRole: "walk",
    loop: {
      mode: "loop",
      autoMode: "loop",
      source: "auto",
      confidence: "high",
      score: 0.6,
      reason: "Loop: test data.",
      evidence: ["Test data."],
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
        durationS: 0.4,
      },
    },
    status: "ok",
    metrics: {
      durationS: 0.4,
      sampleCount: 5,
      effectiveSampleRateHz: 10,
      root: {
        horizontalDisplacementM: 0.6,
        forwardDisplacementM: 0.6,
        meanSpeedMps: 1.5,
        medianSpeedMps: 1.5,
        p95SpeedMps: 1.5,
        maxSpeedMps: 1.5,
        maxAccelerationMps2: 0.64,
        maxDecelerationMps2: 0.1,
        meanAccelerationMps2: 0.3,
        maxYawRateRadS: 0.1,
        meanYawRateRadS: 0.05,
        travelDirection: [1, 0],
      },
      contact: { leftCount: 1, rightCount: 1, leftContactTimeS: 0.2, rightContactTimeS: 0.2, leftStanceRatio: 0.5, rightStanceRatio: 0.5, doubleSupportS: 0, flightS: 0, groundedRatio: 0.8 },
      gait: { stepFrequencySpm: 120, cycleFrequencyCpm: 60, strideLengthM: 1.5, stepLengthM: 0.75, strideSource: "root-motion", stanceRatio: 0.5, stanceDurationDeltaS: 0, stepLengthDeltaM: 0, phaseOffset: 0.5 },
      foot: { maxFootLiftM: 0.2, contactHeightMeanM: 0.01, contactHeightP95M: 0.02, maxSlipDistanceM: 0.01, totalSlipDistanceM: 0.02, slipRatio: 0.01, maxSlipSpeedMps: 0.1, minClearanceM: 0, maxContactYawDeg: null, maxContactYawRateDegS: null },
      com: { heightMinM: 0.9, heightMaxM: 0.95, heightMeanM: 0.92, maxAccelerationMps2: 0.6, outsideSupportRatio: 0 },
      force: { maxVerticalGrfN: 900, meanVerticalGrfN: 800, maxResultantGrfN: 950, maxFrictionRequired: 0.4, meanFrictionRequired: 0.2, maxFrictionRequiredGrounded: 0.4 },
      jump: { detected: false, takeoffTimeS: null, landTimeS: null, flightTimeS: null, peakComHeightM: null, jumpHeightM: null, takeoffSpeedMps: null },
    },
    readouts: [],
    series: makeSeries(),
    contacts: [],
    events: [],
    warnings: [],
    confidence: { level: "high", reasons: ["test"] },
    missingBones: [],
    sole: SOLE,
    rootMotionDetected: "root-motion",
    groundVelocity: [0, 0],
    timings: { samplingMs: 1, processingMs: 1, totalMs: 2, sampledFrames: 5, usedWorker: false },
    algorithmVersion: ALGORITHM_VERSION,
    settingsHash: "hash",
  };
}

describe("buildChartSeries", () => {
  it("reduces vectors to horizontal magnitudes", () => {
    const series = buildChartSeries(makeResult());
    expect(series.sampleCount).toBe(5);
    expect(series.rootSpeed[0]).toBeCloseTo(Math.hypot(1.5, 0.8));
    expect(series.rootAccel[0]).toBeCloseTo(Math.hypot(0.5, 0.4));
    expect(series.speedSource).toBe("root");
  });

  it("keeps foot heights per side", () => {
    const series = buildChartSeries(makeResult());
    expect(series.footHeight.left[2]).toBeCloseTo(0.2);
    expect(series.footHeight.right[0]).toBeCloseTo(0.3);
  });

  it("derives body speed and acceleration from a CBL replay track", () => {
    const track = {
      times: new Float32Array([0, 0.1, 0.2]),
      velocity: new Float32Array([1, 0, 2, 0, 3, 0]),
      sampleCount: 3,
    } as unknown as PreviewDriveTrack;
    const body = bodyTrackSeries(track);
    expect(body.speed[0]).toBeCloseTo(1);
    expect(body.speed[1]).toBeCloseTo(2);
    expect(body.speed[2]).toBeCloseTo(3);
    expect(body.accel[1]).toBeCloseTo(10);
  });
});

describe("seriesMax", () => {
  it("ignores non-finite samples", () => {
    expect(seriesMax(new Float32Array([0.1, Number.NaN, 0.4, 0.2]))).toBeCloseTo(0.4);
    expect(seriesMax(new Float32Array([]))).toBe(0);
  });
});

describe("niceAxisMax", () => {
  it("rounds up to a readable axis maximum", () => {
    expect(niceAxisMax(1.7, 1)).toBe(2);
    expect(niceAxisMax(2.3, 1)).toBe(5);
    expect(niceAxisMax(12, 1)).toBe(20);
    expect(niceAxisMax(0.001, 0.2)).toBe(0.2);
  });
});


describe("indexAtTime", () => {
  it("finds the nearest sample", () => {
    const times = new Float32Array([0, 0.1, 0.2, 0.3, 0.4]);
    expect(indexAtTime(times, 0.22)).toBe(2);
    expect(indexAtTime(times, 0.04)).toBe(0);
    expect(indexAtTime(times, 0.39)).toBe(4);
    expect(indexAtTime(times, 99)).toBe(4);
    expect(indexAtTime(new Float32Array([]), 1)).toBe(0);
  });
});
