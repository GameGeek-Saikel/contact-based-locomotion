import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { classifyClipLoop, logicalContacts, type ClipTrackLike } from "../core/analysis/loop";
import { runPostprocess, type PostprocessOptions, type RawSampledClip } from "../core/analysis/postprocess";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { buildTimelineModel } from "../core/timeline/timelineMath";
import type { AnalysisResult, ContactInterval } from "../types/analysis";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import { createDefaultSoleReport } from "../state/defaults";
import { makeInterval, makeLoopClassification, makeMetrics, makeSeries } from "./analysis-fixtures";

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
