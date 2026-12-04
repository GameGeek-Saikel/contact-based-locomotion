import { describe, expect, it } from "vitest";
import type { BoneSlot, SoleMethod } from "../types/rig";
import type { Foot } from "../types/common";
import {
  runPostprocess,
  stableHash,
  SUPPORT_HULL_CAPACITY,
  type PostprocessOptions,
  type RawSampledClip,
} from "../core/analysis/postprocess";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import { postprocessAsync } from "../core/analysis/worker";

type Point = [number, number, number];
type FootPlan = (time: number) => Point[];

interface RawOptions {
  durationS?: number;
  sampleRateHz?: number;
  rootX?: (time: number) => number;
  rootZ?: (time: number) => number;
  comX?: (time: number) => number;
  comZ?: (time: number) => number;
  left?: FootPlan;
  right?: FootPlan;
  toe?: Point | null;
  soleMethod?: SoleMethod;
  missingBones?: BoneSlot[];
  comBoneCount?: number;
}

function buildRaw(options: RawOptions = {}): RawSampledClip {
  const durationS = options.durationS ?? 2;
  const sampleRateHz = options.sampleRateHz ?? 100;
  const sampleCount = Math.max(2, Math.round(durationS * sampleRateHz) + 1);
  const effectiveSampleRateHz = (sampleCount - 1) / durationS;
  const times = new Float32Array(sampleCount);
  const rootPosition = new Float32Array(sampleCount * 3);
  const rootYaw = new Float32Array(sampleCount);
  const comPosition = new Float32Array(sampleCount * 3);
  const leftPlan = options.left ?? (() => [[0, 0, 0]] as Point[]);
  const rightPlan = options.right ?? (() => [[0, 0, 0]] as Point[]);
  const leftSamples: Point[][] = [];
  const rightSamples: Point[][] = [];
  for (let index = 0; index < sampleCount; index += 1) {
    const time = index / effectiveSampleRateHz;
    times[index] = time;
    rootPosition[index * 3] = options.rootX === undefined ? 0 : options.rootX(time);
    rootPosition[index * 3 + 2] = options.rootZ === undefined ? 1 : options.rootZ(time);
    comPosition[index * 3] = options.comX === undefined ? 0 : options.comX(time);
    comPosition[index * 3 + 2] = options.comZ === undefined ? 1 : options.comZ(time);
    leftSamples.push(leftPlan(time));
    rightSamples.push(rightPlan(time));
  }
  const pointCount = Math.max(...leftSamples.map((points) => points.length), ...rightSamples.map((points) => points.length), 1);
  function pack(samples: Point[][], pointCountValue: number): Float32Array {
    const packed = new Float32Array(sampleCount * pointCountValue * 3);
    for (let index = 0; index < sampleCount; index += 1) {
      const points = samples[index] ?? [];
      for (let point = 0; point < pointCountValue; point += 1) {
        // Fixture tuples are [forward, height, right]; pack them as studio [X, Y, Z].
        const source = points[point] ?? points[points.length - 1] ?? [0, 0, 0];
        const base = (index * pointCountValue + point) * 3;
        packed[base] = source[0];
        packed[base + 1] = source[2];
        packed[base + 2] = source[1];
      }
    }
    return packed;
  }
  const toePosition = options.toe === undefined || options.toe === null ? null : new Float32Array(sampleCount * 3);
  if (toePosition !== null && options.toe !== null && options.toe !== undefined) {
    for (let index = 0; index < sampleCount; index += 1) {
      toePosition[index * 3] = options.toe[0];
      toePosition[index * 3 + 1] = options.toe[2];
      toePosition[index * 3 + 2] = options.toe[1];
    }
  }
  const heelProbe = new Float32Array(sampleCount * 3);
  const toeProbe = new Float32Array(sampleCount * 3);
  const rightHeelProbe = new Float32Array(sampleCount * 3);
  const rightToeProbe = new Float32Array(sampleCount * 3);
  for (let index = 0; index < sampleCount; index += 1) {
    const leftPoints = leftSamples[index] ?? [];
    const rightPoints = rightSamples[index] ?? [];
    const leftHeel = leftPoints[0] ?? [0, 0, 0];
    const leftToe = leftPoints[leftPoints.length - 1] ?? leftHeel;
    const rightHeel = rightPoints[0] ?? [0, 0, 0];
    const rightToe = rightPoints[rightPoints.length - 1] ?? rightHeel;
    heelProbe[index * 3] = leftHeel[0];
    heelProbe[index * 3 + 1] = leftHeel[2];
    heelProbe[index * 3 + 2] = leftHeel[1];
    toeProbe[index * 3] = leftToe[0];
    toeProbe[index * 3 + 1] = leftToe[2];
    toeProbe[index * 3 + 2] = leftToe[1];
    rightHeelProbe[index * 3] = rightHeel[0];
    rightHeelProbe[index * 3 + 1] = rightHeel[2];
    rightHeelProbe[index * 3 + 2] = rightHeel[1];
    rightToeProbe[index * 3] = rightToe[0];
    rightToeProbe[index * 3 + 1] = rightToe[2];
    rightToeProbe[index * 3 + 2] = rightToe[1];
  }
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
      left: { solePoints: pack(leftSamples, pointCount), pointCount, heelProbe, toeProbe, toeTipProbe: toeProbe, toePosition },
      right: { solePoints: pack(rightSamples, pointCount), pointCount, heelProbe: rightHeelProbe, toeProbe: rightToeProbe, toeTipProbe: rightToeProbe, toePosition: null },
    },
    soleMethod: { left: options.soleMethod ?? "bone-offset", right: options.soleMethod ?? "bone-offset" },
    solePointCount: { left: pointCount, right: pointCount },
    soleOffsetM: { left: 0, right: 0 },
    bindLowestHeightM: { left: null, right: null },
    soleNote: { left: "test", right: "test" },
    missingBones: options.missingBones ?? [],
    hipsAvailable: true,
    comBoneCount: options.comBoneCount ?? 5,
  };
}

/** Keep the sole height, but place the rigid probes at the given height. */
function setProbeHeights(raw: RawSampledClip, foot: Foot, heelHeight: number, toeHeight: number): void {
  const samples = raw.feet[foot];
  for (let index = 0; index < raw.sampleCount; index += 1) {
    samples.heelProbe[index * 3 + 2] = heelHeight;
    samples.toeProbe[index * 3 + 2] = toeHeight;
    samples.toeTipProbe[index * 3 + 2] = toeHeight;
  }
}

function makeOptions(settings: Partial<ReturnType<typeof createDefaultAnalysisSettings>> = {}): PostprocessOptions {
  return {
    settings: { ...createDefaultAnalysisSettings(), ...settings },
    tuning: createDefaultTuningSettings(),
    mass: 80,
    contactOffsets: { left: 0, right: 0 },
    unitScale: 1,
    clipLoop: true,
  };
}

/** Walking at 1 m/s, stride 1 m, with a 0.12 m swing lift. */
function walkingRaw(): RawSampledClip {
  return buildRaw({
    rootX: (time) => time,
    comX: (time) => time,
    left: (time) => {
      if (time <= 0.5) return [[0, 0, 0]];
      if (time <= 1.0) {
        const progress = (time - 0.5) / 0.5;
        return [[progress, Math.sin(Math.PI * progress) * 0.12, 0]];
      }
      if (time <= 1.5) return [[1, 0, 0]];
      const progress = (time - 1.5) / 0.5;
      return [[1 + progress, Math.sin(Math.PI * progress) * 0.12, 0]];
    },
    right: (time) => {
      if (time <= 0.5) {
        const progress = time / 0.5;
        return [[-0.5 + progress, Math.sin(Math.PI * progress) * 0.12, 0]];
      }
      if (time <= 1.0) return [[0.5, 0, 0]];
      if (time <= 1.5) {
        const progress = (time - 1.0) / 0.5;
        return [[0.5 + progress, Math.sin(Math.PI * progress) * 0.12, 0]];
      }
      return [[1.5, 0, 0]];
    },
  });
}

describe("post-processing pipeline", () => {
  it("derives contacts, gait, ground, and estimated forces from a walking clip", () => {
    const result = runPostprocess(walkingRaw(), makeOptions());
    expect(result.rootMotionDetected).toBe("root-motion");
    // The world ground is fixed at Z = 0; the fixture places its soles exactly on it.
    expect(result.series.feet.left.height[0]).toBeCloseTo(0, 6);
    expect(result.contacts.length).toBeGreaterThanOrEqual(4);
    expect(result.metrics.contact.leftCount).toBeGreaterThanOrEqual(2);
    expect(result.metrics.contact.rightCount).toBeGreaterThanOrEqual(2);
    expect(result.metrics.gait.strideLengthM).toBeCloseTo(1, 1);
    expect(result.metrics.gait.strideSource).toBe("root-motion");
    expect(result.metrics.gait.stepFrequencySpm ?? 0).toBeGreaterThan(105);
    expect(result.metrics.gait.stepFrequencySpm ?? 0).toBeLessThan(135);
    expect(result.metrics.force.maxVerticalGrfN ?? 0).toBeGreaterThan(700);
    expect(result.metrics.force.maxVerticalGrfN ?? 0).toBeLessThan(900);
    expect(result.metrics.contact.groundedRatio).toBeGreaterThan(0.8);
    expect(result.metrics.contact.groundedRatio).toBeLessThanOrEqual(1);
    expect(result.warnings.some((warning) => warning.code === "no-stable-contact")).toBe(false);
    expect(result.warnings.some((warning) => warning.code === "contact-slip")).toBe(false);
    expect(result.confidence.level).toBe("high");
    expect(result.readouts.find((row) => row.id === "root.meanSpeed")?.display).not.toBe("N/A");
    expect(result.series.supportHullCount.every((count) => count === 0)).toBe(true);
    // The sole clears the default contact tolerance during swing, so the clearance is positive.
    expect(result.metrics.foot.minClearanceM).not.toBeNull();
    expect(result.metrics.foot.minClearanceM ?? 0).toBeGreaterThan(0);
    expect(result.metrics.foot.minClearanceM ?? 1).toBeLessThanOrEqual(result.metrics.foot.maxFootLiftM ?? 0);
  });

  it("is deterministic for repeated runs", () => {
    const raw = walkingRaw();
    const options = makeOptions();
    const first = runPostprocess(raw, options);
    const second = runPostprocess(raw, options);
    expect(second.metrics).toEqual(first.metrics);
    expect(second.contacts).toEqual(first.contacts);
    expect(second.events).toEqual(first.events);
    expect(second.warnings).toEqual(first.warnings);
    expect(second.confidence).toEqual(first.confidence);
    expect(second.readouts).toEqual(first.readouts);
    expect(Array.from(second.series.rootVelocity)).toEqual(Array.from(first.series.rootVelocity));
    expect(Array.from(second.series.grf)).toEqual(Array.from(first.series.grf));
  });

  it("measures in-place slip relative to the virtual ground with a single contact", () => {
    const raw = buildRaw({
      rootX: () => 0,
      left: (time) => (time <= 0.5 ? [[0.3 - time, 0, 0]] : [[0.3, 0.15, 0]]),
      right: () => [[0, 0.3, 0]],
    });
    const result = runPostprocess(raw, makeOptions());
    expect(result.rootMotionDetected).toBe("in-place");
    // The sole travels backward at 1 m/s; the estimate subtracts exactly that speed.
    expect(result.metrics.foot.maxSlipDistanceM).not.toBeNull();
    expect(result.metrics.foot.maxSlipDistanceM ?? 1).toBeLessThan(0.02);
    expect(result.metrics.gait.strideLengthM).toBeNull();
    expect(result.metrics.gait.strideSource).toBe("unavailable");
    expect(result.warnings.some((warning) => warning.code === "in-place-clip")).toBe(true);
    const slip = result.readouts.find((row) => row.id === "foot.maxSlip");
    expect(slip?.display).not.toBe("N/A");
    expect(slip?.value).not.toBeNull();
  });

  it("reacts to the contact tolerance setting", () => {
    const raw = buildRaw({ left: () => [[0, 0.2, 0]], right: () => [[0, 0.2, 0]] });
    const strict = runPostprocess(raw, makeOptions());
    expect(strict.contacts.length).toBe(0);
    expect(strict.warnings.some((warning) => warning.code === "no-stable-contact")).toBe(true);
    expect(strict.confidence.level).toBe("low");
    expect(strict.metrics.force.maxVerticalGrfN).toBeNull();
    const loose = runPostprocess(raw, makeOptions({ contactHeightToleranceM: 0.25 }));
    expect(loose.contacts.length).toBeGreaterThan(0);
    expect(loose.warnings.some((warning) => warning.code === "no-stable-contact")).toBe(false);
  });

  it("grounds the whole foot when either the heel or the toe probe touches", () => {
    const toeOnly = buildRaw({
      left: () => [[0, 0.1, 0], [0, 0, 0]],
      right: () => [[0, 0.1, 0], [0, 0.1, 0]],
    });
    const toeResult = runPostprocess(toeOnly, makeOptions());
    expect(toeResult.metrics.contact.leftCount).toBe(1);
    expect(toeResult.metrics.contact.rightCount).toBe(0);
    const heelOnly = buildRaw({
      left: () => [[0, 0, 0], [0, 0.1, 0]],
      right: () => [[0, 0.1, 0], [0, 0.1, 0]],
    });
    const heelResult = runPostprocess(heelOnly, makeOptions());
    expect(heelResult.metrics.contact.leftCount).toBe(1);
    expect(heelResult.metrics.contact.rightCount).toBe(0);
  });

  it("confirms a shallow probe hover from the visible sole in any mode", () => {
    const raw = buildRaw({ left: () => [[0, 0.002, 0]], right: () => [[0, 0.3, 0]] });
    setProbeHeights(raw, "left", 0.008, 0.008);
    const result = runPostprocess(raw, makeOptions());
    // The probes sit above the 5 mm tolerance; the 2 mm sole confirms the plant.
    expect(result.metrics.contact.leftCount).toBeGreaterThan(0);
    expect(result.metrics.contact.rightCount).toBe(0);
  });

  it("keeps both mode on the rigid probes", () => {
    const raw = buildRaw({ left: () => [[0, 0.002, 0]], right: () => [[0, 0.3, 0]] });
    setProbeHeights(raw, "left", 0.008, 0.008);
    const result = runPostprocess(raw, makeOptions({ contactMode: "both" }));
    expect(result.contacts.length).toBe(0);
  });

  it("does not let a deep swing sole open a plant", () => {
    const raw = buildRaw({
      left: (time) => [[0, time < 0.5 ? 0.002 : -0.05, 0]],
      right: () => [[0, 0.3, 0]],
    });
    setProbeHeights(raw, "left", 0.008, 0.008);
    const result = runPostprocess(raw, makeOptions());
    const leftContacts = result.contacts.filter((contact) => contact.foot === "left");
    expect(leftContacts.length).toBeGreaterThan(0);
    expect(leftContacts.every((contact) => contact.endTime < 0.55)).toBe(true);
  });

  it("reports soles below the world ground as penetration", () => {
    const raw = buildRaw({ left: () => [[0, -0.06, 0]], right: () => [[0, -0.06, 0]] });
    const result = runPostprocess(raw, makeOptions());
    expect(result.series.feet.left.height[0]).toBeCloseTo(-0.06, 6);
    expect(result.warnings.some((warning) => warning.code === "foot-penetration")).toBe(true);
  });

  it("builds a valid support polygon from both feet and detects COM inside", () => {
    const left: FootPlan = () => [[-0.2, 0, -0.1], [-0.2, 0, 0.1]];
    const right: FootPlan = () => [[0.2, 0, -0.1], [0.2, 0, 0.1]];
    const raw = buildRaw({ left, right });
    const result = runPostprocess(raw, makeOptions());
    expect(result.metrics.com.outsideSupportRatio).not.toBeNull();
    expect(result.metrics.com.outsideSupportRatio ?? 1).toBeCloseTo(0, 6);
    expect(result.series.supportArea[0]).toBeCloseTo(0.08, 5);
    expect(result.series.supportHullCount[0]).toBe(4);
    expect(result.series.supportHull[0]).not.toBe(0);
    const outside = result.readouts.find((row) => row.id === "com.outsideSupport");
    expect(outside?.display).toBe("0.0%");
    expect(SUPPORT_HULL_CAPACITY).toBe(8);
  });

  it("builds a non-degenerate support polygon from alternating near-ground feet", () => {
    const leftBase: Point[] = [[-0.15, 0, -0.1], [-0.15, 0, 0.1], [-0.05, 0, -0.1], [-0.05, 0, 0.1]];
    const rightBase: Point[] = [[0.05, 0, -0.1], [0.05, 0, 0.1], [0.15, 0, -0.1], [0.15, 0, 0.1]];
    const phaseOf = (time: number): number => ((time % 1) + 1) % 1;
    const left: FootPlan = (time) => {
      const height = phaseOf(time) < 0.55 ? 0 : 0.1;
      return leftBase.map(([x, , z]) => [x, height, z]);
    };
    const right: FootPlan = (time) => {
      const height = phaseOf(time) >= 0.45 ? 0 : 0.1;
      return rightBase.map(([x, , z]) => [x, height, z]);
    };
    const result = runPostprocess(buildRaw({ left, right }), makeOptions());
    expect(result.metrics.contact.leftCount).toBeGreaterThanOrEqual(1);
    expect(result.metrics.contact.rightCount).toBeGreaterThanOrEqual(1);
    expect(result.metrics.com.outsideSupportRatio).not.toBeNull();
    expect(Math.max(...result.series.supportHullCount)).toBeGreaterThanOrEqual(4);
    expect(Math.max(...result.series.supportHullCount)).toBeLessThanOrEqual(SUPPORT_HULL_CAPACITY);
    expect(Math.max(...result.series.supportArea)).toBeGreaterThan(0.01);
    // Support uses confirmed contact only: at frame 0 the right foot is 0.1 m up, so the hull
    // must contain left-foot points only. At 0.5 s both feet are down and the hull spans both.
    const hullX = (index: number): number[] => {
      const count = result.series.supportHullCount[index] ?? 0;
      const xs: number[] = [];
      for (let vertex = 0; vertex < count; vertex += 1) {
        xs.push(result.series.supportHull[(index * SUPPORT_HULL_CAPACITY + vertex) * 3] ?? 0);
      }
      return xs;
    };
    expect(hullX(0).every((x) => x <= -0.049)).toBe(true);
    expect(Math.max(...hullX(50))).toBeGreaterThan(0.14);
  });

  it("reports a degenerate support polygon as N/A instead of always outside", () => {
    const singlePoint = buildRaw({
      rootX: () => 0,
      left: () => [[0.2, 0, 0.2]],
      right: () => [[0, 0.3, 0]],
    });
    const result = runPostprocess(singlePoint, makeOptions());
    expect(result.metrics.contact.leftCount).toBeGreaterThanOrEqual(1);
    expect(result.metrics.com.outsideSupportRatio).toBeNull();
    expect(Array.from(result.series.supportHullCount).every((count) => count === 0)).toBe(true);
    expect(Array.from(result.series.supportArea).every((area) => area === 0)).toBe(true);
    expect(Array.from(result.series.comOutsideSupport).every((flag) => flag === 0)).toBe(true);
    expect(result.warnings.some((warning) => warning.code === "com-outside-support")).toBe(false);
    const outside = result.readouts.find((row) => row.id === "com.outsideSupport");
    expect(outside?.display).toBe("N/A");
  });

  it("honors a forced root-motion mode", () => {
    const forced = runPostprocess(walkingRaw(), makeOptions({ rootMotionMode: "in-place" }));
    expect(forced.rootMotionDetected).toBe("in-place");
  });

  it("applies the per-foot contact offsets to the height test", () => {
    const raw = buildRaw({ left: () => [[0, 0.04, 0]], right: () => [[0, 0.04, 0]] });
    const groundedOptions = makeOptions({ contactHeightToleranceM: 0.03 });
    expect(runPostprocess(raw, groundedOptions).contacts.length).toBe(0);
    const offsetOptions: PostprocessOptions = {
      ...groundedOptions,
      contactOffsets: { left: 0.03, right: 0.03 },
    };
    expect(runPostprocess(raw, offsetOptions).contacts.length).toBeGreaterThan(0);
  });

  it("falls back to the main thread consistently when the worker is unavailable", async () => {
    const raw = walkingRaw();
    const options = makeOptions();
    const direct = runPostprocess(raw, options);
    const run = await postprocessAsync(raw, options, new AbortController().signal);
    expect(run.result.metrics).toEqual(direct.metrics);
    expect(run.result.contacts).toEqual(direct.contacts);
    expect(Array.from(run.result.series.grf)).toEqual(Array.from(direct.series.grf));
    if (typeof Worker === "undefined") expect(run.usedWorker).toBe(false);
  });

  it("hashes inputs deterministically", () => {
    expect(stableHash(["a", 1, true])).toBe(stableHash(["a", 1, true]));
    expect(stableHash(["a", 1, true])).not.toBe(stableHash(["a", 2, true]));
    expect(stableHash(["a"])).toMatch(/^fnv1a32:[0-9a-f]{8}$/);
  });
});
