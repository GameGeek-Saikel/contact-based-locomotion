import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { sampleClip } from "../core/analysis/sampler";
import type { AnalyzeBoneNames } from "../core/analysis/api";
import type { AnalysisProgress } from "../types/analysis";
import type { SoleReport } from "../types/rig";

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
