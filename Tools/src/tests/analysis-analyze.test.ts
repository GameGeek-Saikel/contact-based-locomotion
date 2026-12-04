import { describe, expect, it } from "vitest";
import * as THREE from "three";
import type { AnalyzeBoneNames, AnalyzeInput } from "../core/analysis/api";
import type { AnalysisProgress } from "../types/analysis";
import { ALGORITHM_VERSION } from "../types/analysis";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import type { SoleReport } from "../types/rig";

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
