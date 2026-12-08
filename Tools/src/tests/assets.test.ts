// Merged Studio tests: asset-browser-pipeline, asset-decal-loop, asset-external, asset-internals, asset-loader, demo-asset-files.

import { describe, expect, it } from "vitest";
import { DEMO_CLIPS, DEMO_ROLE_CLIPS, findDemoClip } from "../core/assets/demoClips";
import { findClipForRole, inferClipRole, pickDefaultClip } from "../core/animation/clipSelection";
import { roleForClipName } from "../core/profile/animationForClip";
import type { ClipInfo, LoadedAsset } from "../types/asset";
import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { loadAssetFiles } from "../core/assets/loader";
import { disposeObject3D } from "../core/assets/dispose";
import { mergeDemoAssets } from "../core/assets/demoAssets";
import { collectBoneCatalog } from "../core/runtime/assetRuntime";
import { autoMapRig } from "../core/rig/autoMap";
import { estimateSoles } from "../core/rig/sole";
import { analyzeClip } from "../core/analysis/index";
import type { AnalyzeBoneNames } from "../core/analysis/api";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import { computeInitialContactDecals } from "../core/debug/initialContact";
import { InitialContactDecalPreview } from "../core/render/initialContactDecals";
import { measureGroundTravelBetween, measurePreviewGroundTrack } from "../core/generate/contactMotion";
import { computeAssetFingerprint, fallbackBytesHash, hashBytes, stableHash } from "../core/assets/fingerprint";
import { createVirtualFileMap, extensionOf, formatOf, selectPrimaryFile } from "../core/assets/virtualFiles";
import { detectUnitAndAxis, measureBox, normalizeScene, toBounds } from "../core/assets/unitAxis";
import type { BoneCatalog, RigMapping } from "../types/rig";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import type { LoadRequest } from "../core/assets/api";
import { matchDemoFiles } from "../core/assets/demoAssetFiles";

// ---- asset-browser-pipeline ----
{
const CLIPS: ClipInfo[] = DEMO_CLIPS.map((clip) => ({ name: clip.name, duration: 1, trackCount: 1 }));

/** The browser pipeline itself is covered by Playwright; this keeps the selection rules fast. */
describe("demo clip selection", () => {
  it("opens on the demo walk clip", () => {
    const chosen = pickDefaultClip(CLIPS);
    expect(chosen?.name).toBe("Walk_Fwd_Loop");
    expect(inferClipRole(chosen?.name ?? "")).toBe("walk");
  });

  it("can bind every profile state without leaving the demo set", () => {
    for (const [role, name] of Object.entries(DEMO_ROLE_CLIPS)) {
      const clip = CLIPS.find((entry) => entry.name === name);
      expect(clip, role).toBeDefined();
      expect(roleForClipName(name as string)).toBe(role);
    }
    expect(findClipForRole(CLIPS, "walk")?.name).toBe("Walk_Fwd_Loop");
  });
});
}

// ---- asset-decal-loop ----
{
const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2);

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function loadBundle(): Promise<LoadedAsset> {
  const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [{ asset: ual2.asset, source: "UAL2" }]);
  disposeObject3D(ual2.asset.root);
  return merged;
}

function analyzeDemo(asset: LoadedAsset, clipName: string) {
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
    clipLoop: findDemoClip(clipName)?.loop ?? null,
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

describe.skipIf(!HAS_DEMO)("loop seam contact decals on the demo bundle", () => {
  it("keeps one footprint per wrapped plant and carries it across the clip start", async () => {
    const asset = await loadBundle();
    try {
      const analysis = await analyzeDemo(asset, "Walk_Fwd_Loop");
      const marks = computeInitialContactDecals(analysis);
      const wrapped = marks.filter((mark) => mark.seamEndTime !== undefined);
      expect(wrapped.length).toBeGreaterThan(0);
      for (const mark of wrapped) {
        expect(mark.startTime).toBeGreaterThan(mark.seamEndTime ?? 0);
        expect(mark.cycleDurationS ?? 0).toBeCloseTo(analysis.metrics.durationS, 5);
      }
      // One plant per foot per cycle: the wrapped right stance is not also stamped at the clip
      // start as a second "0 ms" footprint.
      expect(marks.filter((mark) => mark.foot === "right")).toHaveLength(1);
      expect(marks.filter((mark) => mark.foot === "left")).toHaveLength(1);

      const track = measurePreviewGroundTrack(analysis);
      expect(track).not.toBeNull();
      if (track === null) return;
      const rightMark = marks.find((mark) => mark.foot === "right");
      expect(rightMark).toBeDefined();
      if (rightMark === undefined) return;

      const preview = new InitialContactDecalPreview();
      const decalGroup = (): THREE.Group => preview.group.children[0] as THREE.Group;
      const right = (): THREE.Mesh => decalGroup().getObjectByName("contact-decal-right-0") as THREE.Mesh;
      const travel = measureGroundTravelBetween(track, rightMark.startTime, 0);
      expect(travel).not.toBeNull();
      if (travel === null) return;

      // At the real tail touchdown the stamp sits at its authored footprint.
      preview.update(true, analysis, { modelHeightM: 1.8, time: rightMark.startTime });
      const baseX = right().position.x;
      const baseY = right().position.y;

      // At the loop start the same footprint is visible at the position the ground has carried it
      // to. There is no separate -seam mesh and no new 0 ms sole sample.
      preview.update(true, analysis, {
        modelHeightM: 1.8,
        time: 0,
        groundTravelBetween: (fromTime, toTime) => measureGroundTravelBetween(track, fromTime, toTime),
      });
      expect(decalGroup().getObjectByName("contact-decal-right-0-seam")).toBeUndefined();
      expect(right().visible).toBe(true);
      expect(right().position.x).toBeCloseTo(baseX + (travel[0] ?? 0), 6);
      expect(right().position.y).toBeCloseTo(baseY + (travel[1] ?? 0), 6);

      // During the swing between the continuation lift-off and the next touchdown the stamp is
      // hidden, then the real tail plant is revealed again at its own touchdown.
      preview.update(true, analysis, { modelHeightM: 1.8, time: 0.3 });
      expect(right().visible).toBe(false);
      preview.update(true, analysis, { modelHeightM: 1.8, time: rightMark.startTime });
      expect(right().visible).toBe(true);
      expect(right().position.x).toBeCloseTo(baseX, 6);
      expect(right().position.y).toBeCloseTo(baseY, 6);
      preview.dispose();
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);
});
}

// ---- asset-external ----
{
/** Minimal glTF document that references one external buffer. */
function externalGltf(): string {
  return JSON.stringify({
    asset: { version: "2.0" },
    scene: 0,
    scenes: [{ nodes: [] }],
    buffers: [{ uri: "mesh.bin", byteLength: 4 }],
  });
}

describe("external glTF dependency preflight", () => {
  it("lists the missing buffer and stays retryable", async () => {
    const outcome = await loadAssetFiles({
      files: [new File([externalGltf()], "external.gltf", { type: "model/gltf+json" })],
      upAxis: "Y",
      unitScale: 1,
    });
    expect(outcome.ok).toBe(false);
    if (outcome.ok) return;
    expect(outcome.error.code).toBe("missing-dependencies");
    expect(outcome.error.retryable).toBe(true);
    expect((outcome.error.missing ?? []).map((entry) => entry.name)).toEqual(["mesh.bin"]);
    expect((outcome.error.missing ?? [])[0]?.kind).toBe("buffer");
    expect(outcome.previousAssetKept).toBe(true);
  });
});
}

// ---- asset-internals ----
{
function makeFile(name: string, text: string, relativePath?: string): File {
  const file = new File([text], name, { type: "application/octet-stream" });
  if (relativePath !== undefined) Object.assign(file, { relativePath });
  return file;
}

describe("virtual file map", () => {
  const glb = makeFile("demo.glb", "glb");
  const gltf = makeFile("demo.gltf", "gltf");
  const binary = makeFile("demo.bin", "bin");
  const texture = makeFile("Albedo.PNG", "png", "textures/Albedo.PNG");

  it("maps extensions to formats", () => {
    expect(extensionOf("Character.GLB")).toBe("glb");
    expect(extensionOf("no-extension")).toBe("");
    expect(formatOf("a.gltf")).toBe("gltf");
    expect(formatOf("a.fbx")).toBe("fbx");
    expect(formatOf("a.txt")).toBeNull();
  });

  it("resolves relative and case-insensitive paths", () => {
    const files = [gltf, binary, texture];
    const map = createVirtualFileMap(files);
    expect(map.totalBytes).toBe(files.reduce((total, file) => total + file.size, 0));
    expect(map.resolve("demo.bin", "demo.gltf")).toBe(binary);
    expect(map.resolve("DEMO.BIN", "demo.gltf")).toBe(binary);
    expect(map.resolve("./textures/albedo.png", "demo.gltf")).toBe(texture);
    expect(map.resolve("textures\\albedo.png", "models/demo.gltf")).toBe(texture);
    expect(map.resolve("albedo.png", "sub/demo.gltf")).toBe(texture);
    expect(map.resolve("missing.png", "demo.gltf")).toBeNull();
  });

  it("prefers glb over gltf over fbx and warns about extra primaries", () => {
    const selection = selectPrimaryFile([makeFile("a.fbx", "x"), gltf, glb]);
    expect(selection).not.toBeNull();
    expect(selection?.file).toBe(glb);
    expect(selection?.format).toBe("glb");
    expect(selection?.warnings.length).toBe(1);
    expect(selection?.warnings[0]).toContain("Multiple primary files");
    expect(selectPrimaryFile([makeFile("readme.txt", "x")])).toBeNull();
  });
});

describe("asset fingerprint", () => {
  const bytes = new TextEncoder().encode("mesh-data").buffer;
  const clips = [{ name: "Walk", duration: 1.2344, trackCount: 12 }];
  const dependencies = [{ name: "demo.bin", size: 2048 }];

  it("hashes deterministic bytes with the sha256 prefix", async () => {
    const first = await hashBytes(bytes);
    const second = await hashBytes(bytes);
    expect(first).toBe(second);
    expect(first.startsWith("sha256:")).toBe(true);
    expect(await hashBytes(new TextEncoder().encode("other").buffer)).not.toBe(first);
  });

  it("keeps the fallback hash stable and distinct", () => {
    const first = fallbackBytesHash(new Uint8Array([1, 2, 3, 4]));
    expect(first).toBe(fallbackBytesHash(new Uint8Array([1, 2, 3, 4])));
    expect(first).toHaveLength(32);
    expect(fallbackBytesHash(new Uint8Array([4, 3, 2, 1]))).not.toBe(first);
    expect(stableHash("abc").startsWith("hash:")).toBe(true);
    expect(stableHash("abc")).toBe(stableHash("abc"));
  });

  it("combines content, dependencies, skeleton, and clips", async () => {
    const base = { primaryBytes: bytes, dependencies, boneNames: ["root", "pelvis"], clips };
    const fingerprint = await computeAssetFingerprint(base);
    expect(fingerprint).toBe(await computeAssetFingerprint(base));
    expect(fingerprint.startsWith("sha256:")).toBe(true);
    const renamedBone = await computeAssetFingerprint({ ...base, boneNames: ["root", "hips"] });
    expect(renamedBone).not.toBe(fingerprint);
    const changedDependency = await computeAssetFingerprint({ ...base, dependencies: [{ name: "demo.bin", size: 2049 }] });
    expect(changedDependency).not.toBe(fingerprint);
    const changedClip = await computeAssetFingerprint({ ...base, clips: [{ name: "Walk", duration: 1.5, trackCount: 12 }] });
    expect(changedClip).not.toBe(fingerprint);
  });
});

describe("unit and axis detection", () => {
  function yUpScene(): THREE.Object3D {
    const scene = new THREE.Group();
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(0.6, 1.8, 0.3), new THREE.MeshBasicMaterial());
    mesh.position.set(0, 0.9, 0);
    scene.add(mesh);
    return scene;
  }

  function zUpScene(): THREE.Object3D {
    const scene = new THREE.Group();
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(40, 190, 180), new THREE.MeshBasicMaterial());
    // A centimeter Z-up character: lowest point on Z = 0, centered on Y.
    mesh.position.set(0, -95, 90);
    scene.add(mesh);
    return scene;
  }

  it("treats a grounded Y-up glTF scene as meters", () => {
    const detection = detectUnitAndAxis({
      format: "glb",
      scene: yUpScene(),
      declaredUpAxis: null,
      declaredUnitScale: null,
      loaderRotatedZUp: false,
    });
    expect(detection.sourceUpAxis).toBe("Y");
    expect(detection.detectedUnitScale).toBe(1);
  });

  it("infers Z-up centimeters for an FBX scene without declarations", () => {
    const detection = detectUnitAndAxis({
      format: "fbx",
      scene: zUpScene(),
      declaredUpAxis: null,
      declaredUnitScale: null,
      loaderRotatedZUp: false,
    });
    expect(detection.sourceUpAxis).toBe("Z");
    expect(detection.detectedUnitScale).toBe(0.01);
  });

  it("prefers declared metadata", () => {
    const detection = detectUnitAndAxis({
      format: "fbx",
      scene: zUpScene(),
      declaredUpAxis: "Y",
      declaredUnitScale: 1,
      loaderRotatedZUp: false,
    });
    expect(detection.sourceUpAxis).toBe("Y");
    expect(detection.detectedUnitScale).toBe(1);
    expect(detection.axisSource).toBe("declared");
  });

  it("keeps Z-up source data in the Z-up studio frame", () => {
    const normalized = normalizeScene(zUpScene(), { sourceUpAxis: "Z", unitScale: 0.01 });
    expect(normalized.root.name).toBe("normalized-root");
    expect(normalized.root.quaternion.equals(new THREE.Quaternion())).toBe(true);
    expect(normalized.root.scale.x).toBeCloseTo(0.01, 6);
    expect(normalized.root.children[0].rotation.x).toBe(0);
    const box = measureBox(normalized.root);
    const bounds = toBounds(box);
    expect(bounds.size[2]).toBeCloseTo(1.8, 3);
    expect(Math.abs(bounds.min[2])).toBeLessThan(1e-3);
  });

  it("rotates and grounds a floating Y-up scene into the Z-up frame", () => {
    const scene = new THREE.Group();
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial());
    mesh.position.set(0, 2.5, 0);
    scene.add(mesh);
    const normalized = normalizeScene(scene, { sourceUpAxis: "Y", unitScale: 1 });
    expect(normalized.root.quaternion.equals(new THREE.Quaternion())).toBe(false);
    expect(normalized.root.position.z).toBeCloseTo(-2, 4);
    expect(Math.abs(normalized.bounds.min[2])).toBeLessThan(1e-3);
  });
});

function boneMatch(name: string | null) {
  return {
    bone: name,
    confidence: name === null ? ("low" as const) : ("high" as const),
    source: name === null ? ("unmapped" as const) : ("auto" as const),
    reason: "test",
    candidates: [],
  };
}

function makeMapping(): RigMapping {
  return {
    root: boneMatch("root"),
    hips: boneMatch("pelvis"),
    leftFoot: boneMatch("foot_l"),
    rightFoot: boneMatch("foot_r"),
    leftToe: boneMatch("ball_l"),
    rightToe: boneMatch("ball_r"),
  };
}

function makeFootScene(): { root: THREE.Group; catalog: BoneCatalog } {
  const root = new THREE.Group();
  const foot = new THREE.Bone();
  foot.name = "foot_l";
  foot.position.set(0, 0, 0.1);
  const toe = new THREE.Bone();
  toe.name = "ball_l";
  toe.position.set(0, 0.1, -0.05);
  foot.add(toe);
  root.add(foot);
  const positions: number[] = [];
  const skinIndices: number[] = [];
  const skinWeights: number[] = [];
  for (const x of [-0.05, 0.05]) {
    for (const height of [0, 0.2]) {
      for (const depth of [-0.05, 0.15]) {
        positions.push(x, depth, height);
        skinIndices.push(0, 0, 0, 0);
        skinWeights.push(1, 0, 0, 0);
      }
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute("skinIndex", new THREE.Uint16BufferAttribute(skinIndices, 4));
  geometry.setAttribute("skinWeight", new THREE.Float32BufferAttribute(skinWeights, 4));
  geometry.setIndex([0, 1, 2, 1, 3, 2]);
  const mesh = new THREE.SkinnedMesh(geometry, new THREE.MeshBasicMaterial());
  mesh.name = "body";
  root.add(mesh);
  mesh.bind(new THREE.Skeleton([foot]), mesh.matrixWorld);
  root.updateMatrixWorld(true);
  const byName = new Map<string, THREE.Bone>([
    ["foot_l", foot],
    ["ball_l", toe],
  ]);
  const catalog: BoneCatalog = {
    bones: [foot, toe],
    byName,
    skeletons: [mesh.skeleton],
    skinnedMeshes: [mesh],
  };
  return { root, catalog };
}

describe("sole point estimation", () => {
  it("uses the lowest influenced skinned vertices", () => {
    const { catalog } = makeFootScene();
    const report = estimateSoles({ bones: catalog, mapping: makeMapping(), unitScale: 1, sampleCount: 4 });
    expect(report.left.method).toBe("skinned-vertices");
    expect(report.left.pointCount).toBe(4);
    expect(report.left.referenceBone).toBe("foot_l");
    expect(report.left.bindLowestHeightM).toBeCloseTo(0, 4);
    expect(report.left.offsetM).toBeCloseTo(-0.1, 3);
    expect(report.left.note).toContain("skinned vertices");
    expect(report.right.method).toBe("bone-offset");
    expect(report.right.note).toContain("Right foot bone mapping is missing");
  });

  it("falls back to the bone offset when there is no skinned mesh", () => {
    const { root, catalog } = makeFootScene();
    const report = estimateSoles({
      bones: { ...catalog, skinnedMeshes: [] },
      mapping: makeMapping(),
      unitScale: 1,
      sampleCount: 8,
    });
    expect(root).not.toBeNull();
    expect(report.left.method).toBe("bone-offset");
    expect(report.left.pointCount).toBe(0);
    expect(report.left.note).toContain("approximate");
  });

  it("reports missing bone mapping instead of guessing", () => {
    const { catalog } = makeFootScene();
    const mapping = makeMapping();
    mapping.leftFoot = boneMatch(null);
    mapping.leftToe = boneMatch(null);
    const report = estimateSoles({ bones: catalog, mapping, unitScale: 1, sampleCount: 8 });
    expect(report.left.method).toBe("bone-offset");
    expect(report.left.referenceBone).toBeNull();
    expect(report.left.note).toContain("Left foot bone mapping is missing");
  });
});
}

// ---- asset-loader ----
{
const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1_PATH = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const HAS_UAL = existsSync(UAL1_PATH);
const describeDemo = HAS_UAL ? describe : describe.skip;

/** Read the UAL1 demo character as an ArrayBuffer. */
function readUal1(): ArrayBuffer {
  const buffer = readFileSync(UAL1_PATH);
  return buffer.buffer.slice(buffer.byteOffset, buffer.byteOffset + buffer.byteLength);
}

function ualFile(name: string): File {
  const bytes = new Uint8Array(readUal1());
  return new File([bytes], name, { type: "model/gltf-binary", lastModified: 0 });
}

function request(files: File[], overrides: Partial<LoadRequest> = {}): LoadRequest {
  return { files, upAxis: "Y", unitScale: 1, ...overrides };
}

/** Build a minimal GLB container that only carries a JSON chunk. */
function buildGlb(json: unknown): ArrayBuffer {
  const jsonBytes = new TextEncoder().encode(JSON.stringify(json));
  const paddedLength = (jsonBytes.length + 3) & ~3;
  const total = 12 + 8 + paddedLength;
  const buffer = new ArrayBuffer(total);
  const view = new DataView(buffer);
  const bytes = new Uint8Array(buffer);
  view.setUint32(0, 0x46546c67, true);
  view.setUint32(4, 2, true);
  view.setUint32(8, total, true);
  view.setUint32(12, paddedLength, true);
  view.setUint32(16, 0x4e4f534a, true);
  bytes.set(jsonBytes, 20);
  bytes.fill(0x20, 20 + jsonBytes.length, 20 + paddedLength);
  return buffer;
}

describeDemo("UAL demo asset parses with the stock loader", () => {
  it("parses the GLB with the full clip set and skeleton", async () => {
    const glb = await new Promise<Awaited<ReturnType<GLTFLoader["parseAsync"]>>>((resolve, reject) => {
      new GLTFLoader().parse(readUal1(), "", resolve, reject);
    });
    expect(glb.animations.length).toBe(120);
    expect(glb.animations.some((clip) => clip.name === "Jog_Fwd_Loop")).toBe(true);
    for (const clip of glb.animations) {
      expect(clip.duration).toBeGreaterThan(0);
      expect(clip.tracks.length).toBeGreaterThanOrEqual(10);
    }
    let bones = 0;
    glb.scene.traverse((object) => {
      if ((object as THREE.Bone).isBone === true) bones += 1;
    });
    expect(bones).toBe(65);
    const box = new THREE.Box3().setFromObject(glb.scene);
    const size = box.getSize(new THREE.Vector3());
    expect(size.y).toBeGreaterThan(1.5);
    expect(size.y).toBeLessThan(2.2);
    let skinned = 0;
    glb.scene.traverse((object) => {
      if ((object as THREE.SkinnedMesh).isSkinnedMesh === true) skinned += 1;
    });
    expect(skinned).toBeGreaterThan(0);
  });
});

describeDemo("asset loader", () => {
  it("imports UAL1 and reports complete metadata", async () => {
    const outcome = await loadAssetFiles(request([ualFile("UAL1.glb")]));
    expect(outcome.ok).toBe(true);
    if (!outcome.ok) return;
    const asset: LoadedAsset = outcome.asset;
    expect(asset.meta.format).toBe("glb");
    expect(asset.meta.fingerprint.startsWith("sha256:")).toBe(true);
    expect(asset.meta.boneCount).toBe(65);
    expect(asset.meta.clips.length).toBe(120);
    expect(asset.meta.clips.some((clip) => clip.name === "Jog_Fwd_Loop")).toBe(true);
    expect(asset.meta.meshCount).toBeGreaterThan(0);
    expect(asset.meta.vertexCount).toBeGreaterThan(1000);
    expect(asset.meta.sourceUpAxis).toBe("Y");
    expect(asset.meta.detectedUnitScale).toBe(1);
    expect(asset.meta.appliedUnitScale).toBe(1);
    expect(asset.meta.bones[0]?.name).toBe("root");
    expect(asset.meta.bones.some((bone) => bone.name === "foot_l" && bone.parentName === "calf_l")).toBe(true);
    expect(asset.bounds.size[2]).toBeGreaterThan(1.5);
    expect(asset.bounds.size[2]).toBeLessThan(2.2);
    expect(asset.root.name).toBe("normalized-root");
    expect(asset.root.quaternion.equals(new THREE.Quaternion())).toBe(false);
    expect(asset.root.scale.x).toBe(1);
    expect(JSON.stringify(asset.meta)).not.toContain("Infinity");
    disposeObject3D(asset.root);
  });

  it("applies the manual unit and axis override", async () => {
    const outcome = await loadAssetFiles(request([ualFile("UAL1.glb")], { upAxis: "Z", unitScale: 2 }));
    expect(outcome.ok).toBe(true);
    if (!outcome.ok) return;
    expect(outcome.asset.meta.sourceUpAxis).toBe("Z");
    expect(outcome.asset.meta.appliedUnitScale).toBe(2);
    // The manual override says the source is already Z-up, so the loader keeps its orientation.
    expect(outcome.asset.root.quaternion.equals(new THREE.Quaternion())).toBe(true);
    expect(outcome.asset.root.scale.x).toBe(2);
    disposeObject3D(outcome.asset.root);
  });

  it("keeps the same fingerprint for identical imports", async () => {
    const first = await loadAssetFiles(request([ualFile("UAL1.glb")]));
    const second = await loadAssetFiles(request([ualFile("renamed.glb")]));
    expect(first.ok).toBe(true);
    expect(second.ok).toBe(true);
    if (!first.ok || !second.ok) return;
    expect(first.asset.meta.fingerprint).toBe(second.asset.meta.fingerprint);
    disposeObject3D(first.asset.root);
    disposeObject3D(second.asset.root);
  });

  it("reports progress for the reading, parsing, and done phases", async () => {
    const phases: string[] = [];
    const outcome = await loadAssetFiles(
      request([ualFile("UAL1.glb")], {
        onProgress: (progress) => {
          if (!phases.includes(progress.phase)) phases.push(progress.phase);
          expect(progress.ratio).toBeGreaterThanOrEqual(0);
          expect(progress.ratio).toBeLessThanOrEqual(1);
        },
      }),
    );
    expect(outcome.ok).toBe(true);
    expect(phases).toContain("reading");
    expect(phases).toContain("parsing");
    expect(phases).toContain("done");
    if (outcome.ok) disposeObject3D(outcome.asset.root);
  }, 60_000);
});

describe("asset loader failure paths", () => {
  it("rejects Draco compression with a clear unsupported-compression error", async () => {
    const glb = buildGlb({
      asset: { version: "2.0" },
      extensionsUsed: ["KHR_draco_mesh_compression"],
      extensionsRequired: ["KHR_draco_mesh_compression"],
      buffers: [{ byteLength: 0 }],
    });
    const outcome = await loadAssetFiles(request([new File([glb], "draco.glb")]));
    expect(outcome.ok).toBe(false);
    if (outcome.ok) return;
    expect(outcome.error.code).toBe("unsupported-compression");
    expect(outcome.error.message).toContain("Draco");
    expect(outcome.error.retryable).toBe(false);
  });

  it("reports a corrupt GLB as a parse failure", async () => {
    const bytes = new Uint8Array(32).fill(7);
    const outcome = await loadAssetFiles(request([new File([bytes], "broken.glb")]));
    expect(outcome.ok).toBe(false);
    if (outcome.ok) return;
    expect(outcome.error.code).toBe("parse-failed");
    expect(outcome.error.message.length).toBeGreaterThan(0);
  });

  it("rejects unsupported and empty selections without throwing", async () => {
    const unsupported = await loadAssetFiles(request([new File(["hello"], "notes.txt")]));
    expect(unsupported.ok).toBe(false);
    if (!unsupported.ok) expect(unsupported.error.code).toBe("unsupported-format");
    const empty = await loadAssetFiles(request([]));
    expect(empty.ok).toBe(false);
    if (!empty.ok) expect(empty.error.code).toBe("no-files");
  });
});
}

// ---- demo-asset-files ----
{
const SPECS = [
  { file: "UAL1.glb", path: "UniversalAnimationLibrary/UAL1.glb" },
  { file: "UAL2.glb", path: "UniversalAnimationLibrary2/UAL2.glb" },
  { file: "UAL_Expanded.glb", path: "AiExpandedAssets/UAL_Expanded.glb" },
];

function selected(relativePath: string): File {
  const name = relativePath.split("/").pop() ?? relativePath;
  const file = new File([new Uint8Array([0])], name);
  Object.defineProperty(file, "webkitRelativePath", { value: relativePath });
  return file;
}

describe("matchDemoFiles", () => {
  it("matches the package folder the launcher ships", () => {
    const matched = matchDemoFiles(
      [
        selected("locomotion-parameter-studio-1.0.0/Demo/Assets/UniversalAnimationLibrary/UAL1.glb"),
        selected("locomotion-parameter-studio-1.0.0/Demo/Assets/UniversalAnimationLibrary2/UAL2.glb"),
        selected("locomotion-parameter-studio-1.0.0/Demo/Assets/AiExpandedAssets/UAL_Expanded.glb"),
        selected("locomotion-parameter-studio-1.0.0/locomotion-studio.html"),
      ],
      SPECS,
    );
    expect([...matched.keys()]).toEqual(SPECS.map((spec) => spec.path));
  });

  it("matches a selection of the Demo/Assets folder itself", () => {
    const matched = matchDemoFiles(
      [selected("Assets/UniversalAnimationLibrary/UAL1.glb")],
      SPECS,
    );
    expect(matched.get("UniversalAnimationLibrary/UAL1.glb")?.name).toBe("UAL1.glb");
    expect(matched.has("UniversalAnimationLibrary2/UAL2.glb")).toBe(false);
  });

  it("ignores a file that only shares the name", () => {
    const matched = matchDemoFiles([selected("somewhere/UAL1.glb")], SPECS);
    expect(matched.size).toBe(0);
  });
});
}
