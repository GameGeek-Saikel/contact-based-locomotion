// Merged Studio tests: analysis-real-asset, analysis-performance, asset-sample-analysis, asset-ual-probe.

import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { DEMO_CLIPS, DEMO_ROLE_CLIPS, findDemoClip, isDemoClip } from "../core/assets/demoClips";
import { DEMO_ASSETS, DEMO_TURN_ASSETS, mergeDemoAssets, replaceDemoClips } from "../core/assets/demoAssets";
import { roleForClipName } from "../core/profile/animationForClip";
import type { ClipInfo, LoadedAsset } from "../types/asset";
import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { analyzeClip } from "../core/analysis/index";
import { autoMapRig } from "../core/rig/autoMap";
import { collectBoneCatalog } from "../core/runtime/assetRuntime";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import { normalizeScene } from "../core/assets/unitAxis";
import type { SoleReport } from "../types/rig";
import { loadAssetFiles } from "../core/assets/loader";
import { disposeObject3D } from "../core/assets/dispose";
import { estimateSoles } from "../core/rig/sole";
import type { AnalyzeBoneNames } from "../core/analysis/api";
import type { AnalysisResult } from "../types/analysis";
import type { ClipRole } from "../types/common";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { measurePreviewGroundVelocity } from "../core/generate/contactMotion";
import { createBinding } from "../core/profile/defaults";
import { inferClipRole } from "../core/animation/clipSelection";
import { logicalContacts } from "../core/analysis/loop";
import path from "node:path";

// ---- analysis-real-asset ----
{
/** Build a minimal LoadedAsset for merge tests; no Three.js scene resources are allocated. */
function fakeAsset(name: string, clips: string[]): LoadedAsset {
  const infos: ClipInfo[] = clips.map((clip) => ({ name: clip, duration: 1, trackCount: 2 }));
  return {
    root: new THREE.Object3D(),
    clips: clips.map((clip) => new THREE.AnimationClip(clip, 1, [])),
    bounds: { min: [0, 0, 0], max: [1, 1, 1], size: [1, 1, 1], center: [0.5, 0.5, 0.5] },
    meta: {
      name,
      format: "glb",
      fileSize: 1,
      fingerprint: "sha256:" + name,
      sourceUpAxis: "Y",
      detectedUnitScale: 1,
      appliedUnitScale: 1,
      meshCount: 0,
      materialCount: 0,
      boneCount: 0,
      vertexCount: 0,
      clips: infos,
      bones: [],
      meshes: [],
      rootNodeName: name,
      loadedAt: "2026-01-01T00:00:00.000Z",
      extraFiles: [],
    },
  };
}

describe("demo clip catalog", () => {
  it("lists the 26 clips the demo actually loads", () => {
    expect(DEMO_CLIPS.length).toBe(26);
    expect(new Set(DEMO_CLIPS.map((clip) => clip.name)).size).toBe(26);
    expect(DEMO_CLIPS.filter((clip) => clip.source === "UAL1")).toHaveLength(13);
    expect(DEMO_CLIPS.filter((clip) => clip.source === "UAL2")).toHaveLength(10);
    expect(DEMO_CLIPS.filter((clip) => clip.source === "Expanded")).toHaveLength(3);
    expect(DEMO_CLIPS.every((clip) => isDemoClip(clip.name))).toBe(true);
    expect(findDemoClip("Walk_Fwd_Loop")?.source).toBe("UAL2");
    expect(findDemoClip("Jog_Fwd_Loop")?.gait).toBe("jog");
    expect(findDemoClip("Walk_Loop")).toBeNull();
  });

  it("binds each default profile state to a demo clip", () => {
    for (const [role, name] of Object.entries(DEMO_ROLE_CLIPS)) {
      expect(name, role).not.toBeUndefined();
      expect(isDemoClip(name as string), role).toBe(true);
    }
    expect(DEMO_ROLE_CLIPS.walk).toBe("Walk_Fwd_Loop");
    expect(DEMO_ROLE_CLIPS.run).toBe("Jog_Fwd_Loop");
  });

  it("declares the three non-RM source files", () => {
    expect(DEMO_ASSETS.map((asset) => asset.source)).toEqual(["UAL1", "UAL2", "Expanded"]);
    expect(DEMO_ASSETS.every((asset) => asset.file.endsWith(".glb"))).toBe(true);
  });

  it("maps every direction of a gait to the same PCMF state", () => {
    expect(roleForClipName("Walk_Fwd_Loop")).toBe("walk");
    expect(roleForClipName("Walk_L_Loop")).toBe("walk");
    expect(roleForClipName("Jog_Fwd_Loop")).toBe("run");
    expect(roleForClipName("Jog_Fwd_Enter")).toBe("run");
    expect(roleForClipName("Idle_Loop")).toBe("idle");
    expect(roleForClipName("Crouch_Fwd_Loop")).toBe("custom");
    expect(roleForClipName("Turn90_L")).toBe("custom");
    expect(roleForClipName("Jump_Start")).toBe("custom");
  });
});

describe("demo turn replacement", () => {
  it("declares one root-motion source for every turn clip", () => {
    const names = DEMO_TURN_ASSETS.flatMap((spec) => spec.clips);
    expect(names).toEqual(["Turn90_L", "Turn90_R", "Turn180_L", "Turn180_R"]);
  });

  it("replaces only the named clips and keeps their source label", () => {
    const primary = fakeAsset("UAL1.glb", ["A_TPose", "Turn90_L", "Walk_Fwd_Loop"]);
    primary.meta.clips[1] = { ...primary.meta.clips[1]!, source: "UAL1" };
    const rm = fakeAsset("UAL1_RM.glb", ["Turn90_L", "Turn90_R"]);
    const merged = replaceDemoClips(primary, rm, ["Turn90_L"]);
    expect(merged.clips.find((clip) => clip.name === "Turn90_L")).toBe(rm.clips[0]);
    expect(merged.clips.find((clip) => clip.name === "Walk_Fwd_Loop")).toBe(primary.clips[2]);
    expect(merged.meta.clips.find((clip) => clip.name === "Turn90_L")?.source).toBe("UAL1");
    expect(merged.meta.extraFiles).toContain(rm.meta.name);
  });
});

describe("demo bundle merge", () => {
  it("appends supplemental clips, tags sources, and drops duplicate names", () => {
    const primary = fakeAsset("UAL1.glb", ["A_TPose", "Idle_Loop"]);
    const ual2 = fakeAsset("UAL2.glb", ["A_TPose", "Walk_Fwd_Loop"]);
    const jog = fakeAsset("UAL_Expanded.glb", ["Jog_Fwd_Enter"]);
    const merged = mergeDemoAssets(primary, [
      { asset: ual2, source: "UAL2" },
      { asset: jog, source: "Expanded" },
    ]);
    expect(merged.meta.name).toBe("UAL1 + UAL2 + UAL_Expanded");
    expect(merged.clips.map((clip) => clip.name)).toEqual(["A_TPose", "Idle_Loop", "Walk_Fwd_Loop", "Jog_Fwd_Enter"]);
    expect(merged.meta.clips.map((clip) => clip.source)).toEqual(["UAL1", "UAL1", "UAL2", "Expanded"]);
    expect(merged.meta.fileSize).toBe(3);
    expect(merged.meta.extraFiles).toEqual(["UAL2.glb", "UAL_Expanded.glb"]);
    expect(merged.root).toBe(primary.root);
  });
});
}

// ---- analysis-performance ----
{
const SAMPLE_PATH = fileURLToPath(new URL("../../../Demo/Assets/UniversalAnimationLibrary2/UAL2.glb", import.meta.url));

/** Load the demo walk source with GLTFLoader, without a browser. */
async function loadSample(): Promise<{ root: THREE.Object3D; clips: THREE.AnimationClip[] }> {
  const bytes = readFileSync(SAMPLE_PATH);
  const buffer = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
  const loader = new GLTFLoader();
  return new Promise((resolve, reject) => {
    loader.parse(
      buffer,
      "",
      (gltf) => {
        const normalized = normalizeScene(gltf.scene, { sourceUpAxis: "Y", unitScale: 1 });
        resolve({ root: normalized.root, clips: gltf.animations });
      },
      (error) => reject(new Error(String(error))),
    );
  });
}

/** Stretch a clip to a new duration by scaling every keyframe time. */
function stretchClip(clip: THREE.AnimationClip, duration: number, name: string): THREE.AnimationClip {
  const factor = duration / clip.duration;
  const tracks = clip.tracks.map((track) => {
    const times = new Float32Array(track.times.length);
    for (let index = 0; index < track.times.length; index += 1) {
      times[index] = (track.times[index] ?? 0) * factor;
    }
    const values = track.values.slice();
    if (track instanceof THREE.QuaternionKeyframeTrack) return new THREE.QuaternionKeyframeTrack(track.name, times, values);
    if (track instanceof THREE.VectorKeyframeTrack) return new THREE.VectorKeyframeTrack(track.name, times, values);
    if (track instanceof THREE.NumberKeyframeTrack) return new THREE.NumberKeyframeTrack(track.name, times, values);
    if (track instanceof THREE.ColorKeyframeTrack) return new THREE.ColorKeyframeTrack(track.name, times, values);
    return new THREE.VectorKeyframeTrack(track.name, times, values);
  });
  return new THREE.AnimationClip(name, duration, tracks);
}

const sole = (): SoleReport => {
  const foot = () => ({
    method: "skinned-vertices" as const,
    offsetM: 0,
    pointCount: 8,
    referenceBone: null,
    bindLowestHeightM: null,
    note: "",
  });
  return { left: foot(), right: foot() };
};

const HAS_SAMPLE = existsSync(SAMPLE_PATH);
const describeSample = HAS_SAMPLE ? describe : describe.skip;

describeSample("analysis performance on demo UAL2", () => {
  it("analyzes a ten second clip in about two seconds or less", async () => {
    const asset = await loadSample();
    const walk = asset.clips.find((clip) => clip.name === "Walk_Fwd_Loop") ?? (asset.clips[0] as THREE.AnimationClip);
    const long = stretchClip(walk, 10, "Walk_10s");
    const mapping = autoMapRig(collectBoneCatalog(asset.root));
    const started = performance.now();
    const result = await analyzeClip({
      root: asset.root,
      clips: [long],
      clipName: long.name,
      clipRole: "walk",
      clipLoop: true,
      boneNames: {
        root: mapping.root.bone,
        hips: mapping.hips.bone,
        leftFoot: mapping.leftFoot.bone,
        rightFoot: mapping.rightFoot.bone,
        leftToe: mapping.leftToe.bone,
        rightToe: mapping.rightToe.bone,
      },
      sole: sole(),
      settings: createDefaultAnalysisSettings(),
      tuning: createDefaultTuningSettings(),
      mass: 80,
      contactOffsets: { left: 0, right: 0 },
      unitScale: 1,
      sourceUpAxis: "Y",
      onProgress: () => undefined,
      signal: new AbortController().signal,
    });
    const wallMs = performance.now() - started;
    // eslint-disable-next-line no-console
    console.log("TEN_SECOND_ANALYSIS " + JSON.stringify({
      wallMs: Math.round(wallMs),
      timings: result.timings,
      sampleCount: result.series.sampleCount,
      contacts: result.contacts.length,
    }));
    expect(result.series.sampleCount).toBe(1201);
    expect(result.contacts.length).toBeGreaterThanOrEqual(4);
    expect(result.timings.totalMs).toBeLessThan(3000);
  }, 30_000);
});
}

// ---- asset-sample-analysis ----
{
const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const JOG_ENTRY = fileURLToPath(new URL("AiExpandedAssets/UAL_Expanded.glb", DEMO_ROOT));
const UAL1_RM = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1_RM.glb", DEMO_ROOT));
const UAL2_RM = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2_RM.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2) && existsSync(JOG_ENTRY);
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
  const jog = await loadAssetFiles({ files: [demoFile(JOG_ENTRY, "UAL_Expanded.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok || !jog.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [
    { asset: ual2.asset, source: "UAL2" },
    { asset: jog.asset, source: "Expanded" },
  ]);
  disposeObject3D(ual2.asset.root);
  disposeObject3D(jog.asset.root);
  return merged;
}

/**
 * Replace the turn clips with their root-motion sources, as the application does on load.
 *
 * The in-place turn keeps only the stepping pose, so its feet can look like a repeating gait
 * once they are measured per foot. The runtime and the preview always use the RM source, whose
 * body yaw is what classifies the clip as a one-shot.
 */
async function loadRootMotionTurns(asset: LoadedAsset): Promise<LoadedAsset> {
  const ual1 = await loadAssetFiles({ files: [demoFile(UAL1_RM, "UAL1_RM.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2_RM, "UAL2_RM.glb")], upAxis: "Y", unitScale: 1 });
  if (!ual1.ok || !ual2.ok) throw new Error("root-motion import failed");
  const replaced = replaceDemoClips(asset, ual1.asset, ["Turn90_L", "Turn90_R"]);
  const withTurns = replaceDemoClips(replaced, ual2.asset, ["Turn180_L", "Turn180_R"]);
  disposeObject3D(ual1.asset.root);
  disposeObject3D(ual2.asset.root);
  return withTurns;
}

function analyzeDemo(asset: LoadedAsset, clipName: string, role: ClipRole): Promise<AnalysisResult> {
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
    clipRole: role,
    clipLoop: true,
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

describeDemo("demo UAL bundle drives the real analyzer", () => {
  it("merges UAL2 Walk onto the UAL1 character and analyzes it", async () => {
    const asset = await loadDemoBundle();
    try {
      expect(asset.meta.name).toBe("UAL1 + UAL2 + UAL_Expanded");
      expect(asset.meta.clips.length).toBe(256);
      const names = new Set(asset.meta.clips.map((clip) => clip.name));
      for (const clip of DEMO_CLIPS) expect(names.has(clip.name), clip.name).toBe(true);
      const walkInfo = asset.meta.clips.find((clip) => clip.name === "Walk_Fwd_Loop");
      expect(walkInfo?.source).toBe("UAL2");
      const result = await analyzeDemo(asset, "Walk_Fwd_Loop", "walk");
      expect(result.status).not.toBe("failed");
      expect(result.missingBones).toEqual([]);
      expect(result.sole.left.method).toBe("skinned-vertices");
      expect(result.contacts.length).toBeGreaterThanOrEqual(3);
      // Strict 1 mm contact exposes the clip's own mesh float and swing penetration; it must
      // not hide them behind a larger tolerance.
      expect(result.metrics.contact.groundedRatio).toBeGreaterThan(0.5);
      // Each foot keeps its own sole points. Sharing them with the planted foot would pin the
      // swing foot to the ground and report a lift of only a few millimetres.
      expect(result.metrics.foot.maxFootLiftM ?? 0).toBeGreaterThan(0.05);
      // The sole centroid pin corrects the lower-probe bias, but the clip still rolls about
      // 8 cm of heel-to-toe mesh travel inside one stance. That is source animation, not a
      // failed contact detection.
      expect(result.metrics.foot.maxSlipDistanceM ?? 1).toBeLessThan(0.09);
      expect(result.metrics.gait.strideLengthM ?? 0).toBeGreaterThan(0.5);
      expect(result.metrics.gait.strideLengthM ?? 0).toBeLessThan(2);
      expect(result.metrics.gait.strideSource).toBe("in-place-estimate");
      expect(result.confidence.level).not.toBe("low");
      expect(result.loop.mode).toBe("loop");
      expect(result.loop.source).toBe("auto");
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);


  it("snaps Walk_Fwd_Loop contact boundaries to the source frame grid", async () => {
    const asset = await loadDemoBundle();
    try {
      const result = await analyzeDemo(asset, "Walk_Fwd_Loop", "walk");
      const logical = logicalContacts(result.contacts);
      const left = logical.find((contact) => contact.foot === "left");
      const right = logical.find((contact) => contact.foot === "right");
      expect(left).toBeDefined();
      expect(right).toBeDefined();
      if (left === undefined || right === undefined) return;
      // The author keys the right touchdown on frame 20 (0.6667 s) and its lift on frame 5
      // (0.1667 s); the left lift is frame 25 (0.8333 s). The two logical stances last equally
      // long, and the wrapped right stance stays one contact.
      expect(left.anchor.endTime).toBeCloseTo(0.8333333, 4);
      expect(left.durationS).toBeCloseTo(0.8333333, 4);
      expect(right.durationS).toBeCloseTo(0.8333333, 4);
      const tail = right.fragments.find((fragment) => fragment.loopWrapContinuation !== true);
      const head = right.fragments.find((fragment) => fragment.loopWrapContinuation === true);
      expect(tail?.startTime).toBeCloseTo(0.6666667, 4);
      expect(head?.endTime).toBeCloseTo(0.1666667, 4);
      // The sampled contact flags and the timeline use the same snapped boundaries.
      expect(result.series.feet.right.contact[20]).toBe(1);
      expect(result.series.feet.right.contact[21]).toBe(0);
      expect(result.series.feet.left.contact[100]).toBe(1);
      expect(result.series.feet.left.contact[101]).toBe(0);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);


  it("aligns the Walk_R_Loop two-foot handoff on the same source frame", async () => {
    const asset = await loadDemoBundle();
    try {
      const result = await analyzeDemo(asset, "Walk_R_Loop", "walk");
      const logical = logicalContacts(result.contacts);
      const left = logical.find((contact) => contact.foot === "left");
      const right = logical.find((contact) => contact.foot === "right");
      expect(left).toBeDefined();
      expect(right).toBeDefined();
      if (left === undefined || right === undefined) return;
      // The right foot lands on frame 20 while the left foot lifts on the same frame. Independent
      // threshold snapping used to choose frame 19 for the landing and frame 21 for the lift.
      expect(left.anchor.endTime).toBeCloseTo(0.6666667, 4);
      expect(right.anchor.startTime).toBeCloseTo(0.6666667, 4);
      expect(left.durationS).toBeCloseTo(0.6666667, 4);
      expect(right.durationS).toBeCloseTo(0.6666667, 4);
      expect(right.fragments).toHaveLength(1);
      expect(result.series.feet.left.contact[80]).toBe(1);
      expect(result.series.feet.left.contact[81]).toBe(0);
      expect(result.series.feet.right.contact[79]).toBe(0);
      expect(result.series.feet.right.contact[80]).toBe(1);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);


  it("does not invent an extra right-foot seam segment on Walk_L_Loop", async () => {
    const asset = await loadDemoBundle();
    try {
      const result = await analyzeDemo(asset, "Walk_L_Loop", "walk");
      const logical = logicalContacts(result.contacts);
      const left = logical.find((contact) => contact.foot === "left");
      const right = logical.find((contact) => contact.foot === "right");
      expect(left).toBeDefined();
      expect(right).toBeDefined();
      if (left === undefined || right === undefined) return;
      expect(left.durationS).toBeCloseTo(0.6666667, 4);
      expect(right.durationS).toBeCloseTo(0.6666667, 4);
      expect(left.anchor.endTime).toBeCloseTo(0.6666667, 4);
      expect(right.anchor.startTime).toBeCloseTo(0.6666667, 4);
      // The old path kept a one-frame start-of-clip continuation as a second right stance.
      expect(right.fragments).toHaveLength(1);
      expect(result.series.feet.right.contact[80]).toBe(1);
      expect(result.series.feet.right.contact[79]).toBe(0);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);


  it("matches keyframe intent on Jog while leaving the walk windows unchanged", async () => {
    const asset = await loadDemoBundle();
    try {
      const cases: Array<{ clip: string; role: "walk" | "run"; left: Array<[number, number]>; right: Array<[number, number]>; leftEnd: number; rightEnd: number }> = [
        { clip: "Walk_Fwd_Loop", role: "walk", left: [[0, 25]], right: [[0, 5], [20, 40]], leftEnd: 25, rightEnd: 5 },
        { clip: "Walk_L_Loop", role: "walk", left: [[0, 20]], right: [[20, 40]], leftEnd: 20, rightEnd: 40 },
        { clip: "Walk_R_Loop", role: "walk", left: [[0, 20]], right: [[20, 40]], leftEnd: 20, rightEnd: 40 },
        { clip: "Jog_Right_Loop", role: "run", left: [[0, 7], [27, 28]], right: [[14, 20]], leftEnd: 7, rightEnd: 20 },
        // The swing foot penetrates the floor before the plant; the stable contact starts on the
        // rebound at frame 27, and its right foot lands on the same 14-20 window as Jog_Right.
        { clip: "Jog_Left_Loop", role: "run", left: [[0, 6], [27, 28]], right: [[14, 20]], leftEnd: 6, rightEnd: 20 },
      ];
      for (const entry of cases) {
        const result = await analyzeDemo(asset, entry.clip, entry.role);
        const clip = asset.clips.find((candidate) => candidate.name === entry.clip);
        if (clip === undefined) throw new Error("clip missing: " + entry.clip);
        const keyTimes = [...new Set(clip.tracks.flatMap((track) => Array.from(track.times)))].sort((a, b) => a - b);
        for (const contact of result.contacts) {
          const keyed = (time: number): boolean => keyTimes.some((key) => Math.abs(key - time) < 1e-6);
          expect(keyed(contact.startTime), entry.clip + " start " + String(contact.startTime)).toBe(true);
          expect(keyed(contact.endTime), entry.clip + " end " + String(contact.endTime)).toBe(true);
        }
        const frames = (contact: { startTime: number; endTime: number }): [number, number] => [
          Math.round(contact.startTime * 30),
          Math.round(contact.endTime * 30),
        ];
        const left = result.contacts.filter((contact) => contact.foot === "left").map(frames);
        const right = result.contacts.filter((contact) => contact.foot === "right").map(frames);
        expect(left, entry.clip).toEqual(entry.left);
        expect(right, entry.clip).toEqual(entry.right);
        const logical = logicalContacts(result.contacts);
        const endFrame = (foot: "left" | "right"): number => {
          const contact = logical.find((entry) => entry.foot === foot);
          return contact === undefined ? Number.NaN : Math.round(contact.endTime * 30);
        };
        expect(endFrame("left"), entry.clip).toBe(entry.leftEnd);
        expect(endFrame("right"), entry.clip).toBe(entry.rightEnd);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 180_000);


  it("merges the Walk_Bwd_R seam stance and keeps every edge on a source key", async () => {
    const asset = await loadDemoBundle();
    try {
      const result = await analyzeDemo(asset, "Walk_Bwd_R_Loop", "walk");
      const frames = (contact: { startTime: number; endTime: number }): [number, number] => [
        Math.round(contact.startTime * 30),
        Math.round(contact.endTime * 30),
      ];
      const left = result.contacts.filter((contact) => contact.foot === "left").map(frames);
      const right = result.contacts.filter((contact) => contact.foot === "right").map(frames);
      expect(left).toEqual([[0, 17], [36, 40]]);
      expect(right).toEqual([[16, 37]]);
      for (const contact of result.contacts) {
        // Nearest authored key, not a frame-grid multiple: frame 16 is 16/30 exactly.
        expect(contact.startTime * 30).toBeCloseTo(Math.round(contact.startTime * 30), 4);
        expect(contact.endTime * 30).toBeCloseTo(Math.round(contact.endTime * 30), 4);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 180_000);

  it("analyzes the UAL1 jog clip on the same merged asset", async () => {
    const asset = await loadDemoBundle();
    try {
      const result = await analyzeDemo(asset, "Jog_Fwd_Loop", "jog");
      expect(result.status).not.toBe("failed");
      expect(result.contacts.length).toBeGreaterThanOrEqual(2);
      // The UAL jog clip plants briefly with a long flight phase; contact detection stays valid
      // even though the stride metrics need more alternation than this clip provides.
      expect(result.metrics.contact.groundedRatio).toBeGreaterThan(0.1);
      expect(result.metrics.contact.groundedRatio).toBeLessThanOrEqual(1);
      expect(result.metrics.foot.maxSlipDistanceM ?? 1).toBeLessThan(0.05);
      expect(result.metrics.foot.maxFootLiftM ?? 0).toBeGreaterThan(0.1);
      expect(result.confidence.level).not.toBe("low");
      expect(result.loop.mode).toBe("loop");
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);

  it("classifies the Jog Enter transition as one-shot from the sampled motion", async () => {
    const asset = await loadDemoBundle();
    try {
      const result = await analyzeDemo(asset, "Jog_Fwd_Enter", "jog");
      expect(result.status).not.toBe("failed");
      expect(result.loop.mode).toBe("once");
      expect(result.loop.source).toBe("auto");
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);

  it("classifies the idle loop and the turn transition against their names", async () => {
    const asset = await loadDemoBundle();
    try {
      const idle = await analyzeDemo(asset, "Idle_Loop", "walk");
      expect(idle.loop.mode).toBe("loop");
      const turn = await analyzeDemo(asset, "Turn90_L", "walk");
      expect(turn.loop.mode).toBe("once");
      expect(turn.loop.features.nameHint).toBe("once");
      // The in-place turn takes one step; no plant repeats inside the clip.
      expect(turn.loop.features.completedContactRuns).toBe(1);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);

  it("loads the root-motion turn source that carries the pivot yaw", async () => {
    const rmPath = fileURLToPath(new URL("../../../Demo/Assets/UniversalAnimationLibrary/UAL1_RM.glb", import.meta.url));
    const bytes = new Uint8Array(readFileSync(rmPath));
    const outcome = await loadAssetFiles({
      files: [new File([bytes], "UAL1_RM.glb", { lastModified: 0 })],
      upAxis: "Y",
      unitScale: 1,
    });
    expect(outcome.ok).toBe(true);
    if (!outcome.ok) return;
    try {
      const clip = outcome.asset.clips.find((entry) => entry.name === "Turn90_L");
      expect(clip).toBeDefined();
      const track = clip?.tracks.find((entry) => entry.name === "root.quaternion");
      expect(track).toBeDefined();
      if (clip === undefined || track === undefined) return;
      const interpolant = track.InterpolantFactoryMethodLinear();
      const first = Array.from(interpolant.evaluate(0));
      const last = Array.from(interpolant.evaluate(clip.duration));
      const dot = Math.abs(
        (first[0] ?? 0) * (last[0] ?? 0) + (first[1] ?? 0) * (last[1] ?? 0) +
        (first[2] ?? 0) * (last[2] ?? 0) + (first[3] ?? 1) * (last[3] ?? 1),
      );
      const angleDeg = (2 * Math.acos(Math.min(1, Math.max(-1, dot))) * 180) / Math.PI;
      // The in-place Turn90_L keeps only the stepping pose; the RM source carries the 90° yaw.
      expect(angleDeg).toBeGreaterThan(80);

      const demo = await loadDemoBundle();
      try {
        const merged = replaceDemoClips(demo, outcome.asset, ["Turn90_L", "Turn90_R"]);
        const role = inferClipRole("Turn90_L");
        const result = await analyzeDemo(merged, "Turn90_L", role);
        let minYaw = Number.POSITIVE_INFINITY;
        let maxYaw = Number.NEGATIVE_INFINITY;
        for (let index = 0; index < result.series.sampleCount; index += 1) {
          const yaw = result.series.rootYaw[index] ?? 0;
          minYaw = Math.min(minYaw, yaw);
          maxYaw = Math.max(maxYaw, yaw);
        }
        expect(((maxYaw - minYaw) * 180) / Math.PI).toBeGreaterThan(80);
        // A pivot does not keep the treadmill ground moving; the floor must stay fixed.
        expect(measurePreviewGroundVelocity(result)).toBeNull();
        const generated = buildAutoParameters({
          analysis: result,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        expect(generated.contacts).toEqual([]);
      } finally {
        disposeObject3D(demo.root);
      }
    } finally {
      disposeObject3D(outcome.asset.root);
    }
  }, 120_000);

  it("generates contact rows from in-place travel instead of root motion", async () => {
    const asset = await loadDemoBundle();
    try {
      // Turns use the RM source, as in the application; their in-place originals are never shown.
      const turnAsset = await loadRootMotionTurns(asset);
      const cases: Array<{ asset: LoadedAsset; clip: string; expectRows: boolean }> = [
        { asset, clip: "Walk_Fwd_Loop", expectRows: true },
        { asset, clip: "Walk_L_Loop", expectRows: true },
        { asset, clip: "Walk_Bwd_Loop", expectRows: true },
        { asset, clip: "Jog_Fwd_Enter", expectRows: true },
        { asset: turnAsset, clip: "Turn90_L", expectRows: false },
        { asset: turnAsset, clip: "Turn180_R", expectRows: false },
      ];
      for (const entry of cases) {
        const role = inferClipRole(entry.clip);
        const result = await analyzeDemo(entry.asset, entry.clip, role);
        const generated = buildAutoParameters({
          analysis: result,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        if (!entry.expectRows) {
          expect(generated.contacts, entry.clip).toEqual([]);
          continue;
        }
        expect(generated.contacts.length, entry.clip).toBeGreaterThan(0);
        expect(result.groundVelocity, entry.clip).not.toBeNull();
        for (const contact of generated.contacts) {
          expect(contact.shape.length, entry.clip).toBeGreaterThanOrEqual(1);
          expect(contact.shape.at(-1) ?? 0, entry.clip).toBeGreaterThan(0);
          expect(Math.hypot(contact.impulse[0], contact.impulse[1]), entry.clip).toBeGreaterThan(1);
        }
      }
      const strafe = await analyzeDemo(asset, "Walk_L_Loop", "walk");
      const strafeRows = buildAutoParameters({
        analysis: strafe,
        role: "walk",
        mass: 80,
        fallback: createBinding("walk"),
      });
      // A strafe drives on the right axis; the old per-foot ground cancelling left it at zero.
      expect(strafeRows.contacts.some((contact) => Math.abs(contact.impulse[1]) > 10)).toBe(true);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 180_000);
});
}

// ---- asset-ual-probe ----
{
/**
 * Manual probe for a real locomotive asset that must not be committed to the repository.
 * Set LOCOMOTION_PROBE_ASSET to an absolute file path and run this file explicitly:
 *
 *   $env:LOCOMOTION_PROBE_ASSET = "<local asset path>"
 *   npx vitest run src/tests/asset-ual-probe.test.ts
 *
 * The probe stays skipped in the normal test run because the repository does not ship that
 * asset, and source code must never point at a path outside the tool directory.
 */
const probePath = process.env.LOCOMOTION_PROBE_ASSET;
const probe = probePath === undefined ? describe.skip : describe;

probe("real asset probe", () => {
  it("imports the probe asset through the production loader", async () => {
    const filePath = probePath as string;
    const bytes = new Uint8Array(readFileSync(filePath));
    const file = new File([bytes], path.basename(filePath), { lastModified: 0 });
    const startedAt = performance.now();
    const outcome = await loadAssetFiles({ files: [file], upAxis: "Y", unitScale: 1 });
    const elapsedMs = Math.round(performance.now() - startedAt);
    if (!outcome.ok) throw new Error("probe import failed: " + JSON.stringify(outcome.error));
    const { meta, bounds } = outcome.asset;
    const summary = {
      file: path.basename(filePath),
      sizeBytes: file.size,
      importMs: elapsedMs,
      format: meta.format,
      boneCount: meta.boneCount,
      clipCount: meta.clips.length,
      meshCount: meta.meshCount,
      vertexCount: meta.vertexCount,
      materialCount: meta.materialCount,
      sourceUpAxis: meta.sourceUpAxis,
      detectedUnitScale: meta.detectedUnitScale,
      appliedUnitScale: meta.appliedUnitScale,
      rootNodeName: meta.rootNodeName,
      boundsSize: bounds.size,
      boundsMin: bounds.min,
      firstClips: meta.clips.slice(0, 5),
      fingerprint: meta.fingerprint.slice(0, 24) + "…",
    };
    console.info("asset probe: " + JSON.stringify(summary, null, 2));
    expect(meta.boneCount).toBeGreaterThan(0);
    expect(meta.clips.length).toBeGreaterThan(0);
    expect(meta.fingerprint.startsWith("sha256:")).toBe(true);
    expect(meta.appliedUnitScale).toBeGreaterThan(0);
    expect(bounds.size[2]).toBeGreaterThan(0.5);
    expect(bounds.size[2]).toBeLessThan(3);
    disposeObject3D(outcome.asset.root);
  });
});
}
