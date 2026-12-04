import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { analyzeClip } from "../core/analysis/index";
import { autoMapRig } from "../core/rig/autoMap";
import { collectBoneCatalog } from "../core/runtime/assetRuntime";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import { normalizeScene } from "../core/assets/unitAxis";
import type { SoleReport } from "../types/rig";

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