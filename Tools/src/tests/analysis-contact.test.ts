// Merged Studio tests: analysis-contact-patch, analysis-contact, analysis-force, analysis-jog-bwd-contact, analysis-jog-contact-boundary, analysis-jog-fwd-contact, analysis-jump, analysis-support, analysis-warnings.

import { describe, expect, it } from "vitest";
import { estimateContactPatchVelocity } from "../core/analysis/slip";
import { doubleSupportStarts, flightStarts, judgeFootContact, summarizeContactFlags } from "../core/analysis/contact";
import { computeComHeight, computeComKinematics, computeComSeries, weightedMeanPoint } from "../core/analysis/com";
import { computeForceMetrics, computeForceSeries, gravityVector, groundReactionForce, requiredFriction } from "../core/analysis/force";
import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { loadAssetFiles } from "../core/assets/loader";
import { disposeObject3D } from "../core/assets/dispose";
import { mergeDemoAssets } from "../core/assets/demoAssets";
import { collectBoneCatalog } from "../core/runtime/assetRuntime";
import { autoMapRig } from "../core/rig/autoMap";
import { estimateSoles } from "../core/rig/sole";
import { analyzeClip } from "../core/analysis/index";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import { inferClipRole } from "../core/animation/clipSelection";
import type { LoadedAsset } from "../types/asset";
import type { AnalysisResult, AnalysisWarningCode } from "../types/analysis";
import { logicalContacts } from "../core/analysis/loop";
import { MIN_AIRBORNE_S, MIN_COM_RISE_M, detectJump, noJumpMetrics } from "../core/analysis/jump";
import { buildSupportPolygon, isInsideSupportPolygon, writeSupportHull } from "../core/analysis/support";
import { buildWarnings, type WarningInput } from "../core/analysis/warnings";
import { makeInterval, makeMetrics } from "./analysis-fixtures";

// ---- analysis-contact-patch ----
{
/** Build packed sole points from a centroid path and a set of rotating local offsets. */
function packedSole(
  sampleCount: number,
  offsets: ReadonlyArray<readonly [number, number]>,
  centroid: (index: number) => readonly [number, number],
  angle: (index: number) => number,
): Float32Array {
  const packed = new Float32Array(sampleCount * offsets.length * 3);
  for (let index = 0; index < sampleCount; index += 1) {
    const [centerX, centerY] = centroid(index);
    const cos = Math.cos(angle(index));
    const sin = Math.sin(angle(index));
    for (let point = 0; point < offsets.length; point += 1) {
      const offset = offsets[point] as readonly [number, number];
      const base = (index * offsets.length + point) * 3;
      packed[base] = centerX + offset[0] * cos - offset[1] * sin;
      packed[base + 1] = centerY + offset[0] * sin + offset[1] * cos;
      packed[base + 2] = 0;
    }
  }
  return packed;
}

describe("contact patch velocity", () => {
  it("recovers the centroid translation while the sole rotates", () => {
    const dt = 0.1;
    const sampleCount = 11;
    const offsets = [[0.12, 0.03], [0.12, -0.03], [-0.08, 0.04], [-0.08, -0.04]] as const;
    const solePoints = packedSole(
      sampleCount,
      offsets,
      (index) => [1.2 - 1.2 * index * dt, -0.4 + 0.15 * index * dt],
      (index) => index * 0.2,
    );
    const estimate = estimateContactPatchVelocity({
      solePoints,
      pointCount: offsets.length,
      range: { startIndex: 0, endIndex: sampleCount - 1 },
      dt,
    });
    expect(estimate.velocity).not.toBeNull();
    expect(estimate.velocity?.x).toBeCloseTo(-1.2, 1);
    expect(estimate.velocity?.y).toBeCloseTo(0.15, 1);
    expect(estimate.residualMps ?? 1).toBeLessThan(0.2);
  });

  it("rejects a contact with too few frames", () => {
    const solePoints = new Float32Array(2 * 2 * 3);
    const estimate = estimateContactPatchVelocity({
      solePoints,
      pointCount: 2,
      range: { startIndex: 0, endIndex: 1 },
      dt: 0.1,
    });
    expect(estimate.velocity).toBeNull();
    expect(estimate.reason).not.toBeNull();
  });
});
}

// ---- analysis-contact ----
{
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
}

// ---- analysis-force ----
{
describe("center of mass", () => {
  it("weights and renormalizes the bone points", () => {
    const position = weightedMeanPoint(
      [
        { x: 0, y: 1, z: 0, weight: 0.2 },
        { x: 1, y: 3, z: 0, weight: 0.6 },
      ],
      [9, 9, 9],
    );
    expect(position[0]).toBeCloseTo(0.75, 8);
    expect(position[1]).toBeCloseTo(2.5, 8);
    expect(position[2]).toBeCloseTo(0, 8);
  });

  it("falls back when no weight is available", () => {
    expect(weightedMeanPoint([], [1, 2, 3])).toEqual([1, 2, 3]);
  });

  it("computes a weighted COM series", () => {
    const samples = 3;
    const first = new Float32Array([0, 0, 0, 1, 1, 1, 2, 2, 2]);
    const second = new Float32Array([2, 2, 2, 2, 2, 2, 2, 2, 2]);
    const com = computeComSeries([{ weight: 0.5, positions: first }, { weight: 0.5, positions: second }], samples);
    expect(Array.from(com)).toEqual([1, 1, 1, 1.5, 1.5, 1.5, 2, 2, 2]);
  });

  it("derives acceleration with a central difference for a quadratic path", () => {
    const samples = 21;
    const dt = 0.1;
    const positions = new Float32Array(samples * 3);
    for (let index = 0; index < samples; index += 1) {
      const time = index * dt;
      positions[index * 3] = time * time;
      positions[index * 3 + 1] = 1.5;
    }
    const kinematics = computeComKinematics(positions, dt, 1);
    expect(kinematics.velocity[10 * 3]).toBeCloseTo(2.0, 6);
    expect(kinematics.acceleration[10 * 3]).toBeCloseTo(2.0, 4);
  });

  it("reports the vertical COM range", () => {
    const positions = new Float32Array([0, 0, 1, 0, 0, 1.4, 0, 0, 1.2]);
    const height = computeComHeight(positions);
    expect(height.minM).toBeCloseTo(1, 8);
    expect(height.maxM).toBeCloseTo(1.4, 5);
    expect(height.meanM).toBeCloseTo(1.2, 5);
  });
});

describe("estimated ground reaction force", () => {
  it("uses m * (a - g) with a Z-up gravity vector", () => {
    expect(gravityVector(9.81)).toEqual([0, 0, -9.81]);
    const force = groundReactionForce([1, 0, 0], 80, 9.81);
    expect(force[0]).toBeCloseTo(80, 8);
    expect(force[1]).toBeCloseTo(0, 8);
    expect(force[2]).toBeCloseTo(784.8, 8);
  });

  it("derives the required friction coefficient on the CBL plant load", () => {
    expect(requiredFriction([80, 0, 784.8], 800)).toBeCloseTo(80 / 800, 8);
    expect(requiredFriction([0, 0, 784.8], 800)).toBe(0);
    // Double support halves each plant's load, so the same horizontal force doubles the demand.
    expect(requiredFriction([80, 0, 784.8], 400)).toBeCloseTo(80 / 400, 8);
  });

  it("keeps airborne samples at zero force", () => {
    const acceleration = new Float32Array([1, 0, 0, 5, 0, 0]);
    const grounded = new Uint8Array([1, 0]);
    const groundedFeet = new Uint8Array([1, 0]);
    const series = computeForceSeries(acceleration, 2, 80, 9.81, grounded, groundedFeet);
    expect(series.grf[0]).toBeCloseTo(80, 8);
    expect(series.grf[2]).toBeCloseTo(784.8, 2);
    expect(series.grf[3]).toBe(0);
    expect(series.frictionRequired[1]).toBe(0);
  });

  it("returns N/A force metrics when nothing is grounded", () => {
    const metrics = computeForceMetrics(new Float32Array(6), new Float32Array(2), new Uint8Array(2), 2);
    expect(metrics.maxVerticalGrfN).toBeNull();
    expect(metrics.meanVerticalGrfN).toBeNull();
    expect(metrics.maxFrictionRequiredGrounded).toBeNull();
  });
});
}

// ---- analysis-jog-bwd-contact ----
{
const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2);
const describeDemo = HAS_DEMO ? describe : describe.skip;

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function loadDemoBundle(): Promise<LoadedAsset> {
  const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [{ asset: ual2.asset, source: "UAL2" }]);
  disposeObject3D(ual2.asset.root);
  return merged;
}

function analyzeDemo(asset: LoadedAsset, clipName: string): Promise<AnalysisResult> {
  const catalog = collectBoneCatalog(asset.root);
  const mapping = autoMapRig(catalog);
  const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
  return analyzeClip({
    root: asset.root,
    clips: asset.clips,
    clipName,
    clipRole: inferClipRole(clipName),
    clipLoop: true,
    boneNames: {
      root: mapping.root.bone,
      hips: mapping.hips.bone,
      leftFoot: mapping.leftFoot.bone,
      rightFoot: mapping.rightFoot.bone,
      leftToe: mapping.leftToe.bone,
      rightToe: mapping.rightToe.bone,
    },
    sole,
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    mass: 80,
    contactOffsets: { left: 0, right: 0 },
    unitScale: asset.meta.appliedUnitScale,
    sourceUpAxis: asset.meta.sourceUpAxis,
    onProgress: () => undefined,
    signal: new AbortController().signal,
  });
}

/** Contact ranges in 30 fps source frames, in clip order. */
function contactFrames(result: AnalysisResult): Record<"left" | "right", Array<[number, number]>> {
  const frames = (contact: { startTime: number; endTime: number }): [number, number] => [
    Math.round(contact.startTime * 30),
    Math.round(contact.endTime * 30),
  ];
  return {
    left: result.contacts.filter((contact) => contact.foot === "left").map(frames),
    right: result.contacts.filter((contact) => contact.foot === "right").map(frames),
  };
}

describeDemo("landing skid boundary", () => {
  it("trims the backward landing skid without touching the forward plants", async () => {
    const asset = await loadDemoBundle();
    try {
      const bwd = await analyzeDemo(asset, "Jog_Bwd_Loop");
      // The leading backward frame lands with its slowest sole point at about 1.1 m/s while the
      // run travels at 5.0 m/s. It is still the swing, so the speed criterion trims it. The same
      // rule runs on every clip; there is no backward-only branch.
      expect(contactFrames(bwd)).toEqual({ left: [[9, 11]], right: [[23, 25]] });
      const fwd = await analyzeDemo(asset, "Jog_Fwd_Loop");
      // The forward plant already starts on its first true support frame; the skid criterion
      // has nothing to trim. The dedicated Jog_Fwd test pins this three-frame window too.
      expect(contactFrames(fwd)).toEqual({ left: [[3, 5]], right: [[17, 19]] });
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
}

// ---- analysis-jog-contact-boundary ----
{
const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2);
const describeDemo = HAS_DEMO ? describe : describe.skip;

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function loadDemoBundle(): Promise<LoadedAsset> {
  const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [{ asset: ual2.asset, source: "UAL2" }]);
  disposeObject3D(ual2.asset.root);
  return merged;
}

function analyzeDemo(asset: LoadedAsset, clipName: string): Promise<AnalysisResult> {
  const catalog = collectBoneCatalog(asset.root);
  const mapping = autoMapRig(catalog);
  const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
  return analyzeClip({
    root: asset.root,
    clips: asset.clips,
    clipName,
    clipRole: inferClipRole(clipName),
    clipLoop: true,
    boneNames: {
      root: mapping.root.bone,
      hips: mapping.hips.bone,
      leftFoot: mapping.leftFoot.bone,
      rightFoot: mapping.rightFoot.bone,
      leftToe: mapping.leftToe.bone,
      rightToe: mapping.rightToe.bone,
    },
    sole,
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    mass: 80,
    contactOffsets: { left: 0, right: 0 },
    unitScale: asset.meta.appliedUnitScale,
    sourceUpAxis: asset.meta.sourceUpAxis,
    onProgress: () => undefined,
    signal: new AbortController().signal,
  });
}

/** Contact ranges in 30 fps source frames, in clip order. */
function contactFrames(result: AnalysisResult): Record<"left" | "right", Array<[number, number]>> {
  const frames = (contact: { startTime: number; endTime: number }): [number, number] => [
    Math.round(contact.startTime * 30),
    Math.round(contact.endTime * 30),
  ];
  return {
    left: result.contacts.filter((contact) => contact.foot === "left").map(frames),
    right: result.contacts.filter((contact) => contact.foot === "right").map(frames),
  };
}

/** Logical stance start and end in source frames. */
function logicalFrames(result: AnalysisResult, foot: "left" | "right"): [number, number] | null {
  const stance = logicalContacts(result.contacts).find((contact) => contact.foot === foot);
  if (stance === undefined) return null;
  return [Math.round(stance.anchor.startTime * 30), Math.round(stance.endTime * 30)];
}

describeDemo("Jog contact boundary refinement", () => {
  it("keeps the mirrored Jog_Left plants on the Jog_Right stance windows", async () => {
    const asset = await loadDemoBundle();
    try {
      const right = await analyzeDemo(asset, "Jog_Right_Loop");
      const left = await analyzeDemo(asset, "Jog_Left_Loop");

      // The swing foot crosses the floor before it plants; the deepest frame is not the touchdown.
      // Jog_Left must start its left plant on the rebound at frame 27, not on the penetration at 26.
      expect(contactFrames(right)).toEqual({
        left: [[0, 7], [27, 28]],
        right: [[14, 20]],
      });
      expect(contactFrames(left)).toEqual({
        left: [[0, 6], [27, 28]],
        right: [[14, 20]],
      });
      expect(logicalFrames(right, "left")).toEqual([27, 7]);
      expect(logicalFrames(left, "left")).toEqual([27, 6]);
      expect(logicalFrames(right, "right")).toEqual([14, 20]);
      expect(logicalFrames(left, "right")).toEqual([14, 20]);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
}

// ---- analysis-jog-fwd-contact ----
{
const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2);
const describeDemo = HAS_DEMO ? describe : describe.skip;

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function loadDemoBundle(): Promise<LoadedAsset> {
  const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [{ asset: ual2.asset, source: "UAL2" }]);
  disposeObject3D(ual2.asset.root);
  return merged;
}

function analyzeDemo(asset: LoadedAsset, clipName: string): Promise<AnalysisResult> {
  const catalog = collectBoneCatalog(asset.root);
  const mapping = autoMapRig(catalog);
  const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
  return analyzeClip({
    root: asset.root,
    clips: asset.clips,
    clipName,
    clipRole: inferClipRole(clipName),
    clipLoop: true,
    boneNames: {
      root: mapping.root.bone,
      hips: mapping.hips.bone,
      leftFoot: mapping.leftFoot.bone,
      rightFoot: mapping.rightFoot.bone,
      leftToe: mapping.leftToe.bone,
      rightToe: mapping.rightToe.bone,
    },
    sole,
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    mass: 80,
    contactOffsets: { left: 0, right: 0 },
    unitScale: asset.meta.appliedUnitScale,
    sourceUpAxis: asset.meta.sourceUpAxis,
    onProgress: () => undefined,
    signal: new AbortController().signal,
  });
}

/** Contact ranges in 30 fps source frames, in clip order. */
function contactFrames(result: AnalysisResult): Record<"left" | "right", Array<[number, number]>> {
  const frames = (contact: { startTime: number; endTime: number }): [number, number] => [
    Math.round(contact.startTime * 30),
    Math.round(contact.endTime * 30),
  ];
  return {
    left: result.contacts.filter((contact) => contact.foot === "left").map(frames),
    right: result.contacts.filter((contact) => contact.foot === "right").map(frames),
  };
}

describeDemo("Jog_Fwd contact window", () => {
  it("keeps both calibrated plants at three source frames", async () => {
    const asset = await loadDemoBundle();
    try {
      const result = await analyzeDemo(asset, "Jog_Fwd_Loop");
      const frames = contactFrames(result);
      // The probe hovers 5.3 mm above the floor on frame 2, but the plant starts on frame 3.
      // Retaining the hover frame made each plant four frames long and left the foot sliding
      // through a frame that was never support.
      expect(frames).toEqual({ left: [[3, 5]], right: [[17, 19]] });
      for (const [start, end] of [...frames.left, ...frames.right]) {
        expect(end - start + 1).toBe(3);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
}

// ---- analysis-jump ----
{
const DT = 0.01;
const SAMPLES = 101;
const GRAVITY = 9.81;

function times(): Float32Array {
  const result = new Float32Array(SAMPLES);
  for (let index = 0; index < SAMPLES; index += 1) result[index] = index * DT;
  return result;
}

function comPosition(grounded: Uint8Array, airborneStart: number, airborneEnd: number): Float32Array {
  const result = new Float32Array(SAMPLES * 3);
  for (let index = 0; index < SAMPLES; index += 1) {
    result[index * 3 + 2] = grounded[index] === 1 ? 1 : 1;
  }
  const peakTime = ((airborneStart + airborneEnd) / 2) * DT;
  const peakHeight = 1.3;
  for (let index = airborneStart; index <= airborneEnd; index += 1) {
    const time = index * DT;
    result[index * 3 + 2] = peakHeight - 0.5 * GRAVITY * (time - peakTime) ** 2;
  }
  return result;
}

function groundedFlags(airborneStart: number, airborneEnd: number): Uint8Array {
  const flags = new Uint8Array(SAMPLES);
  for (let index = 0; index < SAMPLES; index += 1) {
    flags[index] = index >= airborneStart && index <= airborneEnd ? 0 : 1;
  }
  return flags;
}

describe("jump identification", () => {
  it("identifies a jump from a long airborne segment with a COM rise", () => {
    const grounded = groundedFlags(21, 50);
    const jump = detectJump({
      times: times(),
      comPosition: comPosition(grounded, 21, 50),
      grounded,
      gravityMps2: GRAVITY,
    });
    expect(jump.detected).toBe(true);
    expect(jump.takeoffTimeS).toBeCloseTo(0.21, 6);
    expect(jump.landTimeS).toBeCloseTo(0.5, 6);
    expect(jump.flightTimeS).toBeCloseTo(0.29, 6);
    expect(jump.peakComHeightM).toBeCloseTo(1.3, 2);
    expect(jump.jumpHeightM).toBeCloseTo(0.3, 2);
    expect(jump.takeoffSpeedMps).toBeCloseTo((GRAVITY * 0.29) / 2, 6);
  });

  it("rejects an airborne segment shorter than the threshold", () => {
    const grounded = groundedFlags(21, 28);
    const jump = detectJump({
      times: times(),
      comPosition: comPosition(grounded, 21, 28),
      grounded,
      gravityMps2: GRAVITY,
    });
    expect(jump.detected).toBe(false);
    expect((28 - 21) * DT).toBeLessThan(MIN_AIRBORNE_S);
  });

  it("rejects a flight without enough COM rise", () => {
    const grounded = groundedFlags(21, 50);
    const flat = new Float32Array(SAMPLES * 3);
    for (let index = 0; index < SAMPLES; index += 1) flat[index * 3 + 2] = 1;
    const jump = detectJump({ times: times(), comPosition: flat, grounded, gravityMps2: GRAVITY });
    expect(jump.detected).toBe(false);
    expect(MIN_COM_RISE_M).toBeGreaterThan(0);
  });

  it("rejects an airborne run at the end of the clip without a landing", () => {
    const grounded = groundedFlags(60, 100);
    const jump = detectJump({
      times: times(),
      comPosition: comPosition(grounded, 60, 100),
      grounded,
      gravityMps2: GRAVITY,
    });
    expect(jump.detected).toBe(false);
  });

  it("returns all-null metrics when no jump exists", () => {
    const jump = detectJump({
      times: times(),
      comPosition: new Float32Array(SAMPLES * 3),
      grounded: new Uint8Array(SAMPLES).fill(1),
      gravityMps2: GRAVITY,
    });
    expect(jump).toEqual(noJumpMetrics());
  });
});
}

// ---- analysis-support ----
{
describe("support polygon", () => {
  it("builds a triangle hull and measures its area", () => {
    const polygon = buildSupportPolygon(new Float32Array([0, 0, 1, 0, 0, 1]));
    expect(polygon.degenerate).toBe(false);
    expect(polygon.pointCount).toBe(3);
    expect(polygon.areaM2).toBeCloseTo(0.5, 8);
    expect(isInsideSupportPolygon(polygon, 0.2, 0.2)).toBe(true);
    expect(isInsideSupportPolygon(polygon, 1, 1)).toBe(false);
  });

  it("drops duplicate and interior points from the hull", () => {
    const points = new Float32Array([
      0, 0, 1, 0, 1, 1, 0, 1, 0, 0, 0.5, 0.5,
    ]);
    const polygon = buildSupportPolygon(points);
    expect(polygon.degenerate).toBe(false);
    expect(polygon.pointCount).toBe(4);
    expect(polygon.areaM2).toBeCloseTo(1, 8);
    expect(isInsideSupportPolygon(polygon, 0.5, 0.5)).toBe(true);
  });

  it("marks collinear points as degenerate", () => {
    const polygon = buildSupportPolygon(new Float32Array([0, 0, 1, 0, 2, 0]));
    expect(polygon.degenerate).toBe(true);
    expect(polygon.areaM2).toBe(0);
    expect(isInsideSupportPolygon(polygon, 1, 0)).toBe(false);
  });

  it("marks one point, two points, and empty input as degenerate", () => {
    const single = buildSupportPolygon(new Float32Array([0.5, 0.5]));
    expect(single.degenerate).toBe(true);
    expect(single.pointCount).toBe(1);
    const pair = buildSupportPolygon(new Float32Array([0, 0, 1, 1]));
    expect(pair.degenerate).toBe(true);
    expect(pair.pointCount).toBe(2);
    const empty = buildSupportPolygon(new Float32Array(0));
    expect(empty.degenerate).toBe(true);
    expect(empty.pointCount).toBe(0);
  });

  it("writes a triangle into the fixed hull slots with zero padding", () => {
    const polygon = buildSupportPolygon(new Float32Array([0, 0, 1, 0, 0, 1]));
    const capacity = 4;
    const target = new Float32Array(capacity * 3);
    const counts = new Uint8Array(1);
    writeSupportHull(target, counts, 0, polygon, capacity);
    expect(counts[0]).toBe(3);
    expect(Array.from(target.subarray(0, 3))).toEqual([0, 0, 0]);
    expect(Array.from(target.subarray(9, 12))).toEqual([0, 0, 0]);
    expect(target.every((value) => Number.isFinite(value))).toBe(true);
  });

  it("subsamples a hull larger than the slot capacity", () => {
    const points = new Float32Array(12);
    for (let index = 0; index < 6; index += 1) {
      const angle = (index / 6) * Math.PI * 2;
      points[index * 2] = Math.cos(angle);
      points[index * 2 + 1] = Math.sin(angle);
    }
    const polygon = buildSupportPolygon(points);
    expect(polygon.pointCount).toBe(6);
    const capacity = 3;
    const target = new Float32Array(capacity * 3);
    const counts = new Uint8Array(1);
    writeSupportHull(target, counts, 0, polygon, capacity);
    expect(counts[0]).toBe(3);
    expect(target[0]).not.toBe(0);
  });
});
}

// ---- analysis-warnings ----
{
const SPEC_CODES: readonly AnalysisWarningCode[] = [
  "missing-bones",
  "no-stable-contact",
  "foot-penetration",
  "contact-slip",
  "com-outside-support",
  "acceleration-spike",
  "friction-high",
  "clip-too-short",
  "in-place-clip",
  "root-motion-mismatch",
  "sample-spike",
  "unit-scale-suspect",
  "degenerate-skeleton",
];

function warningInput(overrides: Partial<WarningInput> = {}): WarningInput {
  return {
    durationS: 2,
    sampleCount: 201,
    effectiveSampleRateHz: 100,
    requestedSampleRateHz: 100,
    missingBones: [],
    contacts: [makeInterval("left", 0, 0.3, 0, 30)],
    metrics: makeMetrics(),
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    clipLoop: true,
    rootMotionDetected: "root-motion",
    penetrationM: null,
    penetrationTimeRange: null,
    maxRootHorizontalAccelerationMps2: 1,
    maxRootStepSpeedMps: 1,
    comMeanHeightM: 1,
    outsideSupportLowSpeedS: 0,
    outsideSupportRange: null,
    comBoneCount: 5,
    slipAvailable: true,
    invalidSamples: false,
    soleMethod: { left: "skinned-vertices", right: "skinned-vertices" },
    ...overrides,
  };
}

describe("analysis warnings", () => {
  it("emits nothing for a healthy root-motion analysis", () => {
    expect(buildWarnings(warningInput())).toEqual([]);
  });

  it("reports optional and required missing bones with different severities", () => {
    const optional = buildWarnings(warningInput({ missingBones: ["leftToe"] }));
    expect(optional[0]?.code).toBe("missing-bones");
    expect(optional[0]?.severity).toBe("warn");
    const required = buildWarnings(warningInput({ missingBones: ["root"] }));
    expect(required[0]?.code).toBe("missing-bones");
    expect(required[0]?.severity).toBe("error");
  });

  it("reports localized penetration with a time range", () => {
    const warnings = buildWarnings(warningInput({ penetrationM: -0.06, penetrationTimeRange: [0.5, 0.6] }));
    const penetration = warnings.find((warning) => warning.code === "foot-penetration");
    expect(penetration).toBeDefined();
    expect(penetration?.timeRange).toEqual([0.5, 0.6]);
  });

  it("uses the configured penetration threshold", () => {
    const reported = buildWarnings(
      warningInput({
        penetrationM: -0.03,
        settings: { ...createDefaultAnalysisSettings(), penetrationToleranceM: 0.02 },
      }),
    );
    expect(reported.some((warning) => warning.code === "foot-penetration")).toBe(true);
    const relaxed = buildWarnings(
      warningInput({
        penetrationM: -0.03,
        settings: { ...createDefaultAnalysisSettings(), penetrationToleranceM: 0.05 },
      }),
    );
    expect(relaxed.some((warning) => warning.code === "foot-penetration")).toBe(false);
  });

  it("cross-checks slip with the configured and project thresholds", () => {
    const warnings = buildWarnings(
      warningInput({
        contacts: [makeInterval("left", 0, 0.3, 0, 30, { slipDistanceM: 0.2 })],
        tuning: { ...createDefaultTuningSettings(), slipLimitM: 0.1 },
      }),
    );
    const slip = warnings.find((warning) => warning.code === "contact-slip");
    expect(slip).toBeDefined();
    expect(slip?.detail ?? "").toContain("project slip limit");
  });

  it("flags high friction against the project static friction", () => {
    const warnings = buildWarnings(
      warningInput({
        metrics: makeMetrics({ force: { maxFrictionRequiredGrounded: 1.4 } }),
        tuning: { ...createDefaultTuningSettings(), muStatic: 1 },
      }),
    );
    expect(warnings.some((warning) => warning.code === "friction-high")).toBe(true);
  });

  it("flags root motion that disagrees with the foot-derived speed", () => {
    const warnings = buildWarnings(
      warningInput({
        metrics: makeMetrics({
          root: { meanSpeedMps: 0.5 },
          gait: { strideLengthM: 1, cycleFrequencyCpm: 120 },
        }),
      }),
    );
    const mismatch = warnings.find((warning) => warning.code === "root-motion-mismatch");
    expect(mismatch).toBeDefined();
  });

  it("relaxes balance and friction warnings for one-shot transitions", () => {
    const warnings = buildWarnings(
      warningInput({
        clipLoop: false,
        rootMotionDetected: "in-place",
        outsideSupportLowSpeedS: 0.5,
        outsideSupportRange: [0.2, 0.7],
        metrics: makeMetrics({ force: { maxFrictionRequiredGrounded: 2 } }),
      }),
    );
    expect(warnings.some((warning) => warning.code === "com-outside-support")).toBe(false);
    expect(warnings.some((warning) => warning.code === "friction-high")).toBe(false);
    expect(warnings.find((warning) => warning.code === "in-place-clip")?.message).toContain("transition");
  });

  it("sorts warnings in the review order", () => {
    const warnings = buildWarnings(
      warningInput({
        missingBones: ["leftToe"],
        contacts: [],
        penetrationM: -0.1,
        maxRootHorizontalAccelerationMps2: 30,
      }),
    );
    const indices = warnings.map((warning) => SPEC_CODES.indexOf(warning.code));
    const sorted = [...indices].sort((a, b) => a - b);
    expect(indices).toEqual(sorted);
  });

  it("can produce every warning code in the specification", () => {
    const codes = new Set<AnalysisWarningCode>();
    const collect = (input: WarningInput): void => {
      for (const warning of buildWarnings(input)) codes.add(warning.code);
    };
    collect(warningInput({ missingBones: ["root", "leftToe"] }));
    collect(warningInput({ contacts: [] }));
    collect(warningInput({ penetrationM: -0.2, penetrationTimeRange: [0.1, 0.2] }));
    collect(warningInput({ contacts: [makeInterval("left", 0, 0.3, 0, 30, { slipDistanceM: 0.3 })] }));
    collect(warningInput({ outsideSupportLowSpeedS: 0.5, outsideSupportRange: [0.2, 0.7] }));
    collect(warningInput({ maxRootHorizontalAccelerationMps2: 30 }));
    collect(warningInput({ metrics: makeMetrics({ force: { maxFrictionRequiredGrounded: 2 } }) }));
    collect(warningInput({ durationS: 0.2, sampleCount: 21 }));
    collect(warningInput({ rootMotionDetected: "in-place" }));
    collect(
      warningInput({
        metrics: makeMetrics({ root: { meanSpeedMps: 0.5 }, gait: { strideLengthM: 1, cycleFrequencyCpm: 120 } }),
      }),
    );
    collect(warningInput({ maxRootStepSpeedMps: 30 }));
    collect(warningInput({ comMeanHeightM: 0.01 }));
    collect(warningInput({ comBoneCount: 1 }));
    const missing = SPEC_CODES.filter((code) => !codes.has(code));
    expect(missing).toEqual([]);
  });
});
}
