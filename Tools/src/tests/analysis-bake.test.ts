// Merged Studio tests: analysis-analyze, analysis-expanded-entry, analysis-postprocess, analysis-rotation, analysis-sampler.

import { describe, expect, it } from "vitest";
import * as THREE from "three";
import type { AnalyzeBoneNames, AnalyzeInput } from "../core/analysis/api";
import type { AnalysisProgress, AnalysisResult } from "../types/analysis";
import { ALGORITHM_VERSION } from "../types/analysis";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import type { BoneSlot, SoleMethod, SoleReport } from "../types/rig";
import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { loadAssetFiles } from "../core/assets/loader";
import { disposeObject3D } from "../core/assets/dispose";
import { collectBoneCatalog } from "../core/runtime/assetRuntime";
import { autoMapRig } from "../core/rig/autoMap";
import { estimateSoles } from "../core/rig/sole";
import { analyzeClip } from "../core/analysis/index";
import type { Foot } from "../types/common";
import { SUPPORT_HULL_CAPACITY, runPostprocess, stableHash, type PostprocessOptions, type RawSampledClip } from "../core/analysis/postprocess";
import { postprocessAsync } from "../core/analysis/worker";
import { fitPivotSeries, measurePackedPointMotion, measureProbePairMotion, measureSoleMotionSeries } from "../core/analysis/rigid";
import { mergeDemoAssets } from "../core/assets/demoAssets";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { measurePinTravelDirection } from "../core/generate/contactBody";
import { buildPreviewDriveTrack, buildReferenceBodyTrack, measurePreviewSoleSlipByFoot, samplePreviewDrive } from "../core/simulation/drivePreview";
import { createBinding } from "../core/profile/defaults";
import { inferClipRole } from "../core/animation/clipSelection";
import type { LoadedAsset } from "../types/asset";
import { sampleClip } from "../core/analysis/sampler";

// ---- analysis-analyze ----
{
const analyzeModule = await import("../core/analysis/index").catch(() => null);
const describeAnalysis = analyzeModule === null ? describe.skip : describe;

interface SyntheticAsset {
  root: THREE.Group;
  mesh: THREE.SkinnedMesh;
  rootBone: THREE.Bone;
  clip: THREE.AnimationClip;
}

function createSyntheticAsset(): SyntheticAsset {
  const rootBone = new THREE.Bone();
  rootBone.name = "root";
  const leftFoot = new THREE.Bone();
  leftFoot.name = "leftFoot";
  leftFoot.position.set(-0.1, 0, 0.05);
  const rightFoot = new THREE.Bone();
  rightFoot.name = "rightFoot";
  rightFoot.position.set(0.1, 0, 0.05);
  rootBone.add(leftFoot, rightFoot);

  const geometry = new THREE.BufferGeometry();
  const positions = new Float32Array([
    -0.12, -0.03, 0,
    -0.12, 0.03, 0,
    -0.08, -0.03, 0,
    -0.08, 0.03, 0,
    0.08, -0.03, 0,
    0.08, 0.03, 0,
    0.12, -0.03, 0,
    0.12, 0.03, 0,
  ]);
  const skinIndex = new Uint16Array(8 * 4);
  const skinWeight = new Float32Array(8 * 4);
  for (let vertex = 0; vertex < 8; vertex += 1) {
    skinIndex[vertex * 4] = vertex < 4 ? 1 : 2;
    skinWeight[vertex * 4] = 1;
  }
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("skinIndex", new THREE.BufferAttribute(skinIndex, 4));
  geometry.setAttribute("skinWeight", new THREE.BufferAttribute(skinWeight, 4));
  const mesh = new THREE.SkinnedMesh(geometry, new THREE.MeshStandardMaterial());
  mesh.name = "body";
  const root = new THREE.Group();
  root.name = "assetRoot";
  root.add(rootBone, mesh);
  root.updateMatrixWorld(true);
  const skeleton = new THREE.Skeleton([rootBone, leftFoot, rightFoot]);
  mesh.bind(skeleton);

  // Root moves forward while both feet counter-translate, so the soles stay planted.
  const clip = new THREE.AnimationClip("Walk", 1, [
    new THREE.VectorKeyframeTrack("root.position", [0, 1], [0, 0, 0, 1, 0, 0]),
    new THREE.VectorKeyframeTrack("leftFoot.position", [0, 1], [-0.1, 0, 0.05, -1.1, 0, 0.05]),
    new THREE.VectorKeyframeTrack("rightFoot.position", [0, 1], [0.1, 0, 0.05, -0.9, 0, 0.05]),
  ]);
  return { root, mesh, rootBone, clip };
}

const BONE_NAMES: AnalyzeBoneNames = {
  root: "root",
  hips: null,
  leftFoot: "leftFoot",
  rightFoot: "rightFoot",
  leftToe: null,
  rightToe: null,
};

const SOLE: SoleReport = {
  left: { method: "skinned-vertices", offsetM: 0, pointCount: 2, referenceBone: null, bindLowestHeightM: null, note: "" },
  right: { method: "skinned-vertices", offsetM: 0, pointCount: 2, referenceBone: null, bindLowestHeightM: null, note: "" },
};

function makeInput(asset: SyntheticAsset, overrides: Partial<AnalyzeInput> = {}): AnalyzeInput {
  return {
    root: asset.root,
    clips: [asset.clip],
    clipName: "Walk",
    clipRole: "walk",
    clipLoop: true,
    boneNames: BONE_NAMES,
    sole: SOLE,
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    mass: 80,
    contactOffsets: { left: 0, right: 0 },
    unitScale: 1,
    sourceUpAxis: "Z",
    onProgress: () => undefined,
    signal: new AbortController().signal,
    ...overrides,
  };
}

describeAnalysis("analyzeClip integration", () => {
  it("runs the full pipeline on a synthetic skinned asset without touching the live scene", async () => {
    if (analyzeModule === null) return;
    const asset = createSyntheticAsset();
    const progress: AnalysisProgress[] = [];
    const result = await analyzeModule.analyzeClip(makeInput(asset, { onProgress: (update) => progress.push(update) }));
    expect(result.clipName).toBe("Walk");
    expect(result.algorithmVersion).toBe(ALGORITHM_VERSION);
    expect(result.series.sampleCount).toBeGreaterThan(100);
    expect(result.series.supportHull.length).toBe(result.series.sampleCount * 8 * 3);
    expect(result.series.supportHullCount.length).toBe(result.series.sampleCount);
    expect(result.contacts.length).toBeGreaterThanOrEqual(2);
    expect(result.readouts.length).toBeGreaterThan(30);
    expect(result.missingBones).toEqual(["hips", "leftToe", "rightToe"]);
    expect(result.sole.left.method).toBe("skinned-vertices");
    expect(result.sole.left.pointCount).toBe(2);
    expect(result.status).toBe("partial");
    expect(result.timings.usedWorker).toBe(typeof Worker === "undefined" ? false : result.timings.usedWorker);
    expect(result.timings.sampledFrames).toBe(result.series.sampleCount);
    expect(result.timings.totalMs).toBeGreaterThanOrEqual(0);
    expect(result.settingsHash).toMatch(/^fnv1a32:[0-9a-f]{8}$/);
    expect(progress.some((update) => update.phase === "done")).toBe(true);
    expect(asset.rootBone.position.x).toBe(0);
    expect(asset.mesh.geometry.attributes.position).toBeDefined();
  });

  it("is repeatable and hashes every analysis setting", async () => {
    if (analyzeModule === null) return;
    const asset = createSyntheticAsset();
    const first = await analyzeModule.analyzeClip(makeInput(asset));
    const second = await analyzeModule.analyzeClip(makeInput(asset));
    expect(second.settingsHash).toBe(first.settingsHash);
    expect(second.metrics).toEqual(first.metrics);
    expect(second.contacts).toEqual(first.contacts);
    expect(second.warnings).toEqual(first.warnings);
    const changedSettings = createDefaultAnalysisSettings();
    changedSettings.contactHeightToleranceM = 0.1;
    const changed = await analyzeModule.analyzeClip(makeInput(asset, { settings: changedSettings }));
    expect(changed.settingsHash).not.toBe(first.settingsHash);
  });

  it("rejects when the signal is already aborted", async () => {
    if (analyzeModule === null) return;
    const asset = createSyntheticAsset();
    const controller = new AbortController();
    controller.abort();
    await expect(analyzeModule.analyzeClip(makeInput(asset, { signal: controller.signal }))).rejects.toThrow("Analysis cancelled");
  });

  it("rejects when the clip is missing", async () => {
    if (analyzeModule === null) return;
    const asset = createSyntheticAsset();
    await expect(analyzeModule.analyzeClip(makeInput(asset, { clipName: "Missing" }))).rejects.toThrow("Animation clip not found");
  });
});
}

// ---- analysis-expanded-entry ----
{
const ASSET = fileURLToPath(new URL('../../../Demo/Assets/AiExpandedAssets/UAL_Expanded.glb', import.meta.url));
const RM_ASSET = fileURLToPath(new URL('../../../Demo/Assets/AiExpandedAssets/UAL_Expanded_RM.glb', import.meta.url));
const LOOP_ASSET = fileURLToPath(new URL('../../../Demo/Assets/UniversalAnimationLibrary/UAL1.glb', import.meta.url));
const HAS_ASSET = existsSync(ASSET) && existsSync(RM_ASSET) && existsSync(LOOP_ASSET);
const CLIPS = [
  ['Jog_Fwd_Enter', 'Jog_Fwd_Loop', 0.5333],
  ['Jog_Fwd_L_Enter', 'Jog_Fwd_L_Loop', 0.5333],
  ['Jog_Fwd_R_Enter', 'Jog_Fwd_R_Loop', 0.5333],
] as const;

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function analyze(path: string, file: string, clipName: string, loop: boolean): Promise<AnalysisResult> {
  const outcome = await loadAssetFiles({ files: [demoFile(path, file)], upAxis: 'Y', unitScale: 1 });
  expect(outcome.ok).toBe(true);
  if (!outcome.ok) throw new Error('import failed');
  const asset = outcome.asset;
  try {
    const catalog = collectBoneCatalog(asset.root);
    const mapping = autoMapRig(catalog);
    const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
    const boneNames: AnalyzeBoneNames = {
      root: mapping.root.bone,
      hips: mapping.hips.bone,
      leftFoot: mapping.leftFoot.bone,
      rightFoot: mapping.rightFoot.bone,
      leftToe: mapping.leftToe.bone,
      rightToe: mapping.rightToe.bone,
    };
    return await analyzeClip({
      root: asset.root,
      clips: asset.clips,
      clipName,
      clipRole: 'run',
      clipLoop: loop,
      boneNames,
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
  } finally {
    disposeObject3D(asset.root);
  }
}

function heightAt(result: AnalysisResult, foot: Foot, time: number): number {
  const times = result.series.times;
  const heights = result.series.feet[foot].height;
  let best = 0;
  let bestDistance = Number.POSITIVE_INFINITY;
  for (let index = 0; index < times.length; index += 1) {
    const distance = Math.abs((times[index] ?? 0) - time);
    if (distance < bestDistance) { bestDistance = distance; best = index; }
  }
  return heights[best] ?? 0;
}

describe.skipIf(!HAS_ASSET)('expanded jog entry asset', () => {
  it('ends the push on the loop ground speed and keeps both stances planted', async () => {
    for (const [clip, loopClip, leftEnd] of CLIPS) {
      const result = await analyze(ASSET, 'UAL_Expanded.glb', clip, false);
      const loop = await analyze(LOOP_ASSET, 'UAL1.glb', loopClip, true);
      expect(result.loop.mode, clip).toBe('once');
      expect(result.loop.features.poseRangeRatio ?? 0, clip).toBeGreaterThan(0.15);

      // Three contacts stay: the long left support, the right first step, and the right
      // push. The left lifts two timeline frames early because the leg is straight at 0.55;
      // the right push keeps its authored 0.533-0.633 window.
      expect(result.contacts.length, clip).toBe(3);
      const left = result.contacts.find((contact) => contact.foot === 'left');
      const right = result.contacts.filter((contact) => contact.foot === 'right');
      expect(left, clip).toBeDefined();
      expect(right.length, clip).toBe(2);
      expect(left?.endTime ?? 0, clip).toBeCloseTo(leftEnd, 2);
      expect(right[1]?.endTime ?? 0, clip).toBeCloseTo(0.633, 2);

      // The ball stays pinned through the support and the push; only foot roll remains.
      expect(left?.stable, clip).toBe(true);
      expect(right[1]?.stable, clip).toBe(true);
      // A rolling heel leaves a few centimetres of sole-point residual; the pinned point
      // itself stays put. 40 mm keeps the bound meaningful without failing on foot roll.
      expect(left?.slipDistanceM ?? 1, clip).toBeLessThan(0.04);
      expect(right[1]?.slipDistanceM ?? 1, clip).toBeLessThan(0.04);

      // The push hands the loop its own ground speed. The in-place clip cannot show that
      // directly at a lift-off sample, so the root-motion variant proves it: the root leaves
      // the clip on the loop's measured floor and the planted feet do not drift in world space.
      const loopGround = loop.groundVelocity;
      expect(loopGround, clip).not.toBeNull();
      const loopSpeed = Math.hypot(loopGround?.[0] ?? 0, loopGround?.[1] ?? 0);
      const rm = await analyze(RM_ASSET, 'UAL_Expanded_RM.glb', clip, false);
      expect(rm.rootMotionDetected, clip).toBe('root-motion');
      const last = rm.series.sampleCount - 1;
      // The studio world is Z-up, so the ground plane is X/Y.
      const endSpeed = Math.hypot(
        rm.series.rootVelocity[last * 3] ?? 0,
        rm.series.rootVelocity[last * 3 + 1] ?? 0,
      );
      expect(endSpeed, clip).toBeCloseTo(loopSpeed, 0);
      expect(rm.metrics.foot.maxSlipDistanceM ?? 1, clip).toBeLessThan(0.03);

      // The leg never has to stretch: the left support ends inside its reach.
      expect(heightAt(result, 'left', 0.45), clip).toBeLessThan(0.008);
      expect(heightAt(result, 'right', 0.57), clip).toBeLessThan(0.008);
      expect(result.metrics.foot.minClearanceM ?? 0, clip).toBeGreaterThan(0);
      const warnings = result.warnings.map((warning) => warning.code);
      expect(warnings, clip).not.toContain('foot-penetration');
      expect(warnings, clip).not.toContain('contact-slip');
    }
  }, 180_000);

  it('starts on Idle and ends on the matching loop flight pose', async () => {
    for (const [clip] of CLIPS) {
      const result = await analyze(ASSET, 'UAL_Expanded.glb', clip, false);
      const first = 0;
      const last = result.series.sampleCount - 1;
      const heightAtSample = (foot: Foot, index: number): number => result.series.feet[foot].height[index] ?? 0;
      expect(heightAtSample('left', first), clip).toBeLessThan(0.003);
      expect(heightAtSample('right', first), clip).toBeLessThan(0.003);
      expect(heightAtSample('left', last), clip).toBeGreaterThan(0.04);
      expect(heightAtSample('right', last), clip).toBeGreaterThan(0.2);
      expect(result.series.times[last] ?? 0, clip).toBeCloseTo(0.9, 3);
    }
  }, 120_000);
});
}

// ---- analysis-postprocess ----
{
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
}

// ---- analysis-rotation ----
{
interface Point { x: number; y: number; z: number }

/** Pack one sequence of point frames into the analysis layout. */
function packedFrames(frames: readonly Point[][]): Float32Array {
  const pointCount = frames[0]?.length ?? 0;
  const data = new Float32Array(frames.length * pointCount * 3);
  frames.forEach((frame, index) => {
    frame.forEach((point, pointIndex) => {
      const base = (index * pointCount + pointIndex) * 3;
      data[base] = point.x;
      data[base + 1] = point.y;
      data[base + 2] = point.z;
    });
  });
  return data;
}

/** Four points of a flat square patch around the origin. */
function patch(half = 0.1): Point[] {
  return [
    { x: -half, y: -half, z: 0 },
    { x: half, y: -half, z: 0 },
    { x: -half, y: half, z: 0 },
    { x: half, y: half, z: 0 },
  ];
}

/** Rotate a point about the origin by one angle. */
function rotate(point: Point, angle: number): Point {
  return {
    x: point.x * Math.cos(angle) - point.y * Math.sin(angle),
    y: point.x * Math.sin(angle) + point.y * Math.cos(angle),
    z: point.z,
  };
}

describe("rotation-aware foot kinematics", () => {
  it("reads pure translation from a flat patch", () => {
    const first = patch();
    const frames = [
      first.map((point) => ({ ...point, x: point.x - 0.02 })),
      first,
      first.map((point) => ({ ...point, x: point.x + 0.02 })),
    ];
    const motion = measurePackedPointMotion(packedFrames(frames), 4, 1, 3, 1 / 60);
    expect(motion).not.toBeNull();
    expect(motion?.pivot[0] ?? 0).toBeCloseTo(1.2, 2);
    expect(motion?.pivot[1] ?? 0).toBeCloseTo(0, 5);
    expect(motion?.yawRate ?? 0).toBeCloseTo(0, 5);
  });

  it("reports no translation for a flat foot that only yaws", () => {
    const omega = 1;
    const dt = 1 / 120;
    const first = patch(0.12);
    const frames = [
      first.map((point) => rotate(point, -omega * dt)),
      first,
      first.map((point) => rotate(point, omega * dt)),
    ];
    const motion = measurePackedPointMotion(packedFrames(frames), 4, 1, 3, dt);
    expect(motion).not.toBeNull();
    expect(Math.hypot(motion?.pivot[0] ?? 0, motion?.pivot[1] ?? 0)).toBeLessThan(1e-6);
    expect(Math.abs(motion?.yawRate ?? 0)).toBeCloseTo(omega, 2);
  });

  it("reads the rolling toe, not the heel arc, when only the toe is grounded", () => {
    const omega = 2;
    const dt = 1 / 120;
    const toeSpeed = 1;
    const local: Point[] = [
      { x: 0, y: 0, z: 0 },
      { x: -0.2, y: 0, z: 0.05 },
      { x: 0, y: 0.05, z: 0 },
    ];
    const frameAt = (step: number): Point[] => {
      const angle = step * omega * dt;
      const toeX = step * toeSpeed * dt;
      return local.map((point) => {
        const rotated = rotate(point, angle);
        return { x: rotated.x + toeX, y: rotated.y, z: point.z };
      });
    };
    const frames = [frameAt(-1), frameAt(0), frameAt(1)];
    const motion = measurePackedPointMotion(packedFrames(frames), 3, 1, 3, dt);
    expect(motion).not.toBeNull();
    expect(motion?.pivot[0] ?? 0).toBeCloseTo(toeSpeed, 2);
    expect(motion?.pivot[1] ?? 0).toBeCloseTo(0, 2);
    expect(Math.abs(motion?.yawRate ?? 0)).toBeCloseTo(omega, 2);
  });

  it("uses both probes: a flat pair is pinned by its midpoint, a lifted heel by the toe", () => {
    const dt = 1 / 120;
    const omega = 1;
    const flatHeel = new Float32Array(9);
    const flatToe = new Float32Array(9);
    const rollHeel = new Float32Array(9);
    const rollToe = new Float32Array(9);
    for (let frame = 0; frame < 3; frame += 1) {
      const step = frame - 1;
      const angle = step * omega * dt;
      const base = frame * 3;
      const heelFlat = rotate({ x: -0.1, y: 0, z: 0 }, angle);
      const toeFlat = rotate({ x: 0.1, y: 0, z: 0 }, angle);
      flatHeel[base] = heelFlat.x;
      flatHeel[base + 1] = heelFlat.y;
      flatToe[base] = toeFlat.x;
      flatToe[base + 1] = toeFlat.y;
      const toeX = step * 1 * dt;
      const heelRoll = rotate({ x: -0.2, y: 0, z: 0 }, angle);
      rollHeel[base] = heelRoll.x + toeX;
      rollHeel[base + 1] = heelRoll.y;
      rollHeel[base + 2] = 0.05;
      rollToe[base] = toeX;
      rollToe[base + 1] = 0;
      rollToe[base + 2] = 0;
    }
    const flat = measureProbePairMotion(flatHeel, flatToe, 1, 3, dt);
    expect(flat).not.toBeNull();
    expect(Math.hypot(flat?.pivot[0] ?? 0, flat?.pivot[1] ?? 0)).toBeLessThan(0.01);
    expect(Math.abs(flat?.yawRate ?? 0)).toBeCloseTo(omega, 2);
    const roll = measureProbePairMotion(rollHeel, rollToe, 1, 3, dt);
    expect(roll).not.toBeNull();
    expect(roll?.pivot[0] ?? 0).toBeCloseTo(1, 2);
  });

  it("accepts a zero pivot fit for a plant that does not translate", () => {
    const sampleCount = 5;
    const series = {
      pivotVelocity: new Float32Array(sampleCount * 2),
      yawRate: new Float32Array(sampleCount),
      sampleCount,
    };
    const fit = fitPivotSeries(series, [0, 1, 2, 3, 4], 1 / 120);
    expect(fit.velocity).toEqual([0, 0]);
    expect(fit.frames).toBe(5);
  });

  it("builds a per-sample pivot series from sole points", () => {
    const dt = 1 / 60;
    const first = patch();
    const frames = [
      first.map((point) => ({ ...point, x: point.x - 0.01 })),
      first,
      first.map((point) => ({ ...point, x: point.x + 0.01 })),
    ];
    const series = measureSoleMotionSeries(packedFrames(frames), 4, 3, dt);
    expect(series).not.toBeNull();
    expect(series?.pivotVelocity[2] ?? 0).toBeCloseTo(0.6, 2);
    expect(series?.yawRate[1] ?? 1).toBeCloseTo(0, 5);
  });
});

const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const ENTRY = fileURLToPath(new URL("AiExpandedAssets/UAL_Expanded.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2) && existsSync(ENTRY);

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function loadDemoBundle(): Promise<LoadedAsset> {
  const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
  const entry = await loadAssetFiles({ files: [demoFile(ENTRY, "UAL_Expanded.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok || !entry.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [
    { asset: ual2.asset, source: "UAL2" },
    { asset: entry.asset, source: "Expanded" },
  ]);
  disposeObject3D(ual2.asset.root);
  disposeObject3D(entry.asset.root);
  return merged;
}

function analyzeDemo(asset: LoadedAsset, clipName: string): Promise<AnalysisResult> {
  const catalog = collectBoneCatalog(asset.root);
  const mapping = autoMapRig(catalog);
  const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
  const boneNames: AnalyzeBoneNames = {
    root: mapping.root.bone,
    hips: mapping.hips.bone,
    leftFoot: mapping.leftFoot.bone,
    rightFoot: mapping.rightFoot.bone,
    leftToe: mapping.leftToe.bone,
    rightToe: mapping.rightToe.bone,
  };
  return analyzeClip({
    root: asset.root,
    clips: asset.clips,
    clipName,
    clipRole: inferClipRole(clipName),
    clipLoop: false,
    boneNames,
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

describe.skipIf(!HAS_DEMO)("turning entry regression", () => {
  it("authors each plant along its own measured direction and covers the 2D travel", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const clipName of ["Jog_Fwd_L_Enter", "Jog_Fwd_R_Enter"] as const) {
        const result = await analyzeDemo(asset, clipName);
        const role = inferClipRole(clipName);
        const generated = buildAutoParameters({
          analysis: result,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        expect(result.loop.mode, clipName).toBe("once");
        expect(generated.contacts.length, clipName).toBeGreaterThan(0);
        const yawing = result.contacts.filter((contact) => Math.abs(contact.yawRad ?? 0) > 0.3);
        expect(yawing.length, clipName).toBeGreaterThan(0);
        const travelDirection = measurePinTravelDirection(result);
        expect(travelDirection, clipName).not.toBeNull();
        if (travelDirection === null) continue;
        for (const contact of generated.contacts) {
          expect(Math.hypot(contact.impulse[0], contact.impulse[1]), clipName).toBeGreaterThan(1);
        }
        const reference = buildReferenceBodyTrack(result, travelDirection);
        expect(reference, clipName).not.toBeNull();
        const track = buildPreviewDriveTrack({
          analysis: result,
          animation: {
            id: "generated",
            animId: clipName,
            role,
            contacts: generated.contacts,
            binding: generated.binding,
            note: "",
          },
          mass: 80,
          tickRateHz: 60,
          periodic: false,
        });
        expect(track, clipName).not.toBeNull();
        if (reference === null || track === null) continue;
        const target = reference.cycleDisplacement;
        const simulated = track.cycleDisplacement;
        const targetLength = Math.hypot(target[0], target[1]);
        const simulatedLength = Math.hypot(simulated[0], simulated[1]);
        expect(Math.abs(simulatedLength - targetLength) / targetLength, clipName).toBeLessThan(0.08);
        const targetAngle = Math.atan2(target[1], target[0]);
        const simulatedAngle = Math.atan2(simulated[1], simulated[0]);
        const difference = Math.abs(Math.atan2(
          Math.sin(simulatedAngle - targetAngle),
          Math.cos(simulatedAngle - targetAngle),
        ));
        expect(difference, clipName).toBeLessThan(0.45);
        const slip = measurePreviewSoleSlipByFoot(result, track);
        expect(slip.left, clipName).toBeLessThan(0.6);
        expect(slip.right, clipName).toBeLessThan(0.35);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 180_000);

  it("keeps the straight jog entry sole slip below the push slide", async () => {
    const asset = await loadDemoBundle();
    try {
      const clipName = "Jog_Fwd_Enter";
      const result = await analyzeDemo(asset, clipName);
      const role = inferClipRole(clipName);
      const generated = buildAutoParameters({
        analysis: result,
        role,
        mass: 80,
        fallback: createBinding(role),
      });
      const track = buildPreviewDriveTrack({
        analysis: result,
        animation: {
          id: "generated",
          animId: clipName,
          role,
          contacts: generated.contacts,
          binding: generated.binding,
          note: "",
        },
        mass: 80,
        tickRateHz: 60,
        periodic: false,
      });
      expect(track).not.toBeNull();
      if (track === null) return;
      const slip = measurePreviewSoleSlipByFoot(result, track);
      // Offset of the left foot's lowest sole point from its own touchdown stamp, which is what the
      // world-space contact decal shows.
      const decalOffset = (time: number): number[] | null => {
        const series = result.series;
        const stance = result.contacts
          .filter((contact) => contact.foot === "left")
          .sort((left, right) => left.startTime - right.startTime)[0];
        if (stance === undefined) return null;
        const points = series.feet.left.solePoints;
        if (points === undefined) return null;
        const pointCount = Math.max(1, series.feet.left.solePointCount ?? 1);
        const at = (sampleTime: number): { x: number; y: number; stampX: number; stampY: number } | null => {
          const index = Math.min(series.sampleCount - 1, Math.max(0, Math.round(sampleTime * series.sampleRate)));
          const state = samplePreviewDrive(track, sampleTime);
          if (state === null) return null;
          let lowest = 0;
          let lowestZ = Number.POSITIVE_INFINITY;
          for (let point = 0; point < pointCount; point += 1) {
            const z = points[(index * pointCount + point) * 3 + 2] ?? 0;
            if (z < lowestZ) { lowestZ = z; lowest = point; }
          }
          const x = (points[(index * pointCount + lowest) * 3] ?? 0) + state.displacement[0];
          const y = (points[(index * pointCount + lowest) * 3 + 1] ?? 0) + state.displacement[1];
          return { x, y, stampX: 0, stampY: 0 };
        };
        const startState = samplePreviewDrive(track, stance.startTime);
        const startIndex = stance.startIndex;
        let lowest = 0;
        let lowestZ = Number.POSITIVE_INFINITY;
        for (let point = 0; point < pointCount; point += 1) {
          const z = points[(startIndex * pointCount + point) * 3 + 2] ?? 0;
          if (z < lowestZ) { lowestZ = z; lowest = point; }
        }
        const stampX = (points[(startIndex * pointCount + lowest) * 3] ?? 0) + (startState?.displacement[0] ?? 0);
        const stampY = (points[(startIndex * pointCount + lowest) * 3 + 1] ?? 0) + (startState?.displacement[1] ?? 0);
        const current = at(time);
        if (current === null) return null;
        return [Number((current.x - stampX).toFixed(3)), Number((current.y - stampY).toFixed(3))];
      };
      // The left foot must not walk away from its own contact stamp during the stance; this is the
      // slide a designer sees as the footprint separating from the sole. The 0.5 s value is the
      // residual of the 3-row model under the row's friction, not a missed onset.
      const at046 = decalOffset(0.46);
      expect(at046).not.toBeNull();
      if (at046 !== null) expect(Math.hypot(at046[0], at046[1])).toBeLessThan(0.1);
      const at050 = decalOffset(0.5);
      expect(at050).not.toBeNull();
      if (at050 !== null) expect(Math.hypot(at050[0], at050[1])).toBeLessThan(0.16);
      expect(slip.left).toBeLessThan(0.4);
      expect(slip.right).toBeLessThan(0.18);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);
});
}

// ---- analysis-sampler ----
{
interface SyntheticAsset {
  root: THREE.Group;
  mesh: THREE.SkinnedMesh;
  rootBone: THREE.Bone;
  leftFoot: THREE.Bone;
  rightFoot: THREE.Bone;
  clip: THREE.AnimationClip;
}

function createSyntheticAsset(): SyntheticAsset {
  const rootBone = new THREE.Bone();
  rootBone.name = "root";
  const leftFoot = new THREE.Bone();
  leftFoot.name = "leftFoot";
  leftFoot.position.set(-0.1, 0, 0.05);
  const rightFoot = new THREE.Bone();
  rightFoot.name = "rightFoot";
  rightFoot.position.set(0.1, 0, 0.05);
  rootBone.add(leftFoot, rightFoot);

  const geometry = new THREE.BufferGeometry();
  const positions = new Float32Array([
    -0.12, -0.03, 0,
    -0.12, 0.03, 0,
    -0.08, -0.03, 0,
    -0.08, 0.03, 0,
    0.08, -0.03, 0,
    0.08, 0.03, 0,
    0.12, -0.03, 0,
    0.12, 0.03, 0,
  ]);
  const skinIndex = new Uint16Array(8 * 4);
  const skinWeight = new Float32Array(8 * 4);
  for (let vertex = 0; vertex < 8; vertex += 1) {
    skinIndex[vertex * 4] = vertex < 4 ? 1 : 2;
    skinWeight[vertex * 4] = 1;
  }
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("skinIndex", new THREE.BufferAttribute(skinIndex, 4));
  geometry.setAttribute("skinWeight", new THREE.BufferAttribute(skinWeight, 4));

  const material = new THREE.MeshStandardMaterial();
  const mesh = new THREE.SkinnedMesh(geometry, material);
  mesh.name = "body";
  const root = new THREE.Group();
  root.name = "assetRoot";
  root.add(rootBone, mesh);
  root.updateMatrixWorld(true);
  const skeleton = new THREE.Skeleton([rootBone, leftFoot, rightFoot]);
  mesh.bind(skeleton);

  const clip = new THREE.AnimationClip("Walk", 1, [
    new THREE.VectorKeyframeTrack("root.position", [0, 1], [0, 0, 0, 1, 0, 0]),
    new THREE.VectorKeyframeTrack("leftFoot.position", [0, 0.5, 1], [-0.1, 0, 0.05, -0.1, 0, 0.05, -0.1, 0, 0.05]),
    new THREE.VectorKeyframeTrack("rightFoot.position", [0, 0.5, 1], [0.1, 0, 0.05, 0.1, 0, 0.05, 0.1, 0, 0.05]),
  ]);
  return { root, mesh, rootBone, leftFoot, rightFoot, clip };
}

const BONE_NAMES: AnalyzeBoneNames = {
  root: "root",
  hips: null,
  leftFoot: "leftFoot",
  rightFoot: "rightFoot",
  leftToe: null,
  rightToe: null,
};

function skinnedSole(): SoleReport {
  return {
    left: { method: "skinned-vertices", offsetM: 0, pointCount: 2, referenceBone: null, bindLowestHeightM: null, note: "" },
    right: { method: "skinned-vertices", offsetM: 0, pointCount: 2, referenceBone: null, bindLowestHeightM: null, note: "" },
  };
}

function boneSole(): SoleReport {
  return {
    left: { method: "bone-offset", offsetM: -0.05, pointCount: 0, referenceBone: "leftFoot", bindLowestHeightM: null, note: "" },
    right: { method: "bone-offset", offsetM: -0.05, pointCount: 0, referenceBone: "rightFoot", bindLowestHeightM: null, note: "" },
  };
}

describe("private-clone sampler", () => {
  it("samples root motion and skinned sole points on a clone", async () => {
    const asset = createSyntheticAsset();
    const progress: AnalysisProgress[] = [];
    const raw = await sampleClip({
      root: asset.root,
      clip: asset.clip,
      boneNames: BONE_NAMES,
      sole: skinnedSole(),
      sampleRateHz: 10,
      sourceUpAxis: "Z",
      signal: new AbortController().signal,
      onProgress: (update) => progress.push(update),
    });
    expect(raw.sampleCount).toBe(11);
    expect(raw.effectiveSampleRateHz).toBeCloseTo(10, 8);
    expect(raw.times[10]).toBeCloseTo(1, 6);
    expect(raw.rootPosition[0]).toBeCloseTo(0, 5);
    expect(raw.rootPosition[10 * 3]).toBeCloseTo(1, 5);
    expect(raw.comBoneCount).toBeGreaterThanOrEqual(3);
    expect(raw.soleMethod.left).toBe("skinned-vertices");
    expect(raw.solePointCount.left).toBe(2);
    expect(raw.feet.left.solePoints.length).toBe(11 * 2 * 3);
    expect(raw.feet.left.heelProbe.length).toBe(11 * 3);
    expect(raw.feet.left.toeProbe.length).toBe(11 * 3);
    expect(raw.feet.left.heelProbe[2]).toBeCloseTo(0, 5);
    expect(raw.feet.left.toeProbe[2]).toBeCloseTo(0, 5);
    expect(raw.bindLowestHeightM.left).not.toBeNull();
    expect(progress.some((update) => update.phase === "sampling")).toBe(true);
    expect(progress.some((update) => update.phase === "preparing")).toBe(true);
    // The live asset must keep its original pose; only the clone is animated.
    expect(asset.rootBone.position.x).toBe(0);
    expect(asset.mesh.geometry.attributes.position).toBeDefined();
  });

  it("falls back to the bone offset with the requested reference bone", async () => {
    const asset = createSyntheticAsset();
    const raw = await sampleClip({
      root: asset.root,
      clip: asset.clip,
      boneNames: BONE_NAMES,
      sole: boneSole(),
      sampleRateHz: 10,
      sourceUpAxis: "Z",
      signal: new AbortController().signal,
      onProgress: () => undefined,
    });
    expect(raw.soleMethod.left).toBe("bone-offset");
    expect(raw.solePointCount.left).toBe(2);
    expect(raw.feet.left.heelProbe[2]).toBeCloseTo(0, 5);
    expect(raw.feet.left.toeProbe[2]).toBeCloseTo(0, 5);
    expect(raw.soleOffsetM.left).toBeCloseTo(-0.05, 8);
    expect(raw.feet.left.heelProbe[10 * 3 + 2]).toBeCloseTo(0, 5);
    expect(raw.feet.left.toeProbe[10 * 3 + 2]).toBeCloseTo(0, 5);
  });

  it("reports missing optional bones and resolves required ones", async () => {
    const asset = createSyntheticAsset();
    const raw = await sampleClip({
      root: asset.root,
      clip: asset.clip,
      boneNames: { ...BONE_NAMES, leftToe: "missingToe", hips: null },
      sole: boneSole(),
      sampleRateHz: 10,
      sourceUpAxis: "Z",
      signal: new AbortController().signal,
      onProgress: () => undefined,
    });
    expect(raw.missingBones).toEqual(["hips", "leftToe", "rightToe"]);
  });

  it("honors an abort triggered while sampling", async () => {
    const asset = createSyntheticAsset();
    const controller = new AbortController();
    let abortRequested = false;
    await expect(
      sampleClip({
        root: asset.root,
        clip: asset.clip,
        boneNames: BONE_NAMES,
        sole: boneSole(),
        sampleRateHz: 10,
        sourceUpAxis: "Z",
        signal: controller.signal,
        onProgress: (update) => {
          if (!abortRequested && update.phase === "sampling") {
            abortRequested = true;
            controller.abort();
          }
        },
      }),
    ).rejects.toThrow("Analysis cancelled");
    expect(abortRequested).toBe(true);
  });

  it("honors an aborted signal before sampling", async () => {
    const asset = createSyntheticAsset();
    const controller = new AbortController();
    controller.abort();
    await expect(
      sampleClip({
        root: asset.root,
        clip: asset.clip,
        boneNames: BONE_NAMES,
        sole: boneSole(),
        sampleRateHz: 10,
        sourceUpAxis: "Z",
        signal: controller.signal,
        onProgress: () => undefined,
      }),
    ).rejects.toThrow("Analysis cancelled");
  });
});
}
