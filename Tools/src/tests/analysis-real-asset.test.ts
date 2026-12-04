import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { DEMO_CLIPS, DEMO_ROLE_CLIPS, findDemoClip, isDemoClip } from "../core/assets/demoClips";
import { DEMO_ASSETS, DEMO_TURN_ASSETS, mergeDemoAssets, replaceDemoClips } from "../core/assets/demoAssets";
import { roleForClipName } from "../core/profile/animationForClip";
import type { ClipInfo, LoadedAsset } from "../types/asset";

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
