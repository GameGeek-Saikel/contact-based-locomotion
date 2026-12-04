import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { loadAssetFiles } from "../core/assets/loader";
import { disposeObject3D } from "../core/assets/dispose";
import type { LoadRequest } from "../core/assets/api";
import type { LoadedAsset } from "../types/asset";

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
