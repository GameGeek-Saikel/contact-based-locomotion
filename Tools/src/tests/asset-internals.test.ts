import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { computeAssetFingerprint, fallbackBytesHash, hashBytes, stableHash } from "../core/assets/fingerprint";
import { createVirtualFileMap, extensionOf, formatOf, selectPrimaryFile } from "../core/assets/virtualFiles";
import { detectUnitAndAxis, measureBox, normalizeScene, toBounds } from "../core/assets/unitAxis";
import { estimateSoles } from "../core/rig/sole";
import type { BoneCatalog, RigMapping } from "../types/rig";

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
