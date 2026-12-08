// Merged Studio tests: core-automap, core-checks, core-controller, core-derive, core-frame-resize, core-session, core-toml.

import { describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import { autoMapRig, missingSlots, normalizeBoneName } from "../core/rig/autoMap";
import type { BoneCatalog } from "../types/rig";
import { createDefaultAnimation, createDefaultProfile } from "../core/profile/defaults";
import { createDefaultAnalysisSettings, createDefaultDesignReferences, createDefaultPlaybackSettings, createDefaultPreviewSettings, createDefaultTuningSettings } from "../types/settings";
import { evaluateLoadChecks } from "../core/profile/checks";
import type { LocomotionProfile } from "../types/profile";
import { playbackController } from "../core/animation/playbackController";
import { deriveProfile, requiredFriction, turnRadiusM } from "../core/profile/derive";
import { FrameResize } from "../core/render/frameResize";
import type { RenderSize } from "../core/render/frameResize";
import { buildSessionDocument, parseSessionDocument, profileFileName } from "../core/session/service";
import { SESSION_SCHEMA, type SessionSnapshot } from "../types/session";
import { readFileSync } from "node:fs";
import { roleForClipName } from "../core/profile/animationForClip";
import { createShape } from "../core/profile/shape";
import { mergeParsedProfile, parseProfileToml, serializeProfileToml } from "../core/profile/toml";

// ---- core-automap ----
{
function makeCatalog(names: string[]): BoneCatalog {
  const bones: THREE.Bone[] = [];
  const byName = new Map<string, THREE.Bone>();
  for (const name of names) {
    const bone = new THREE.Bone();
    bone.name = name;
    bones.push(bone);
    byName.set(name, bone);
  }
  return { bones, byName, skeletons: [], skinnedMeshes: [] };
}

describe("bone name normalization", () => {
  it("strips common rig prefixes and separators", () => {
    expect(normalizeBoneName("mixamorig:LeftFoot")).toBe("leftfoot");
    expect(normalizeBoneName("mixamorigHips")).toBe("hips");
    expect(normalizeBoneName("foot_l")).toBe("footl");
    expect(normalizeBoneName("Bip01 LeftToe0")).toBe("lefttoe0");
  });
});

describe("automatic rig mapping", () => {
  it("maps the UAL skeleton names", () => {
    const catalog = makeCatalog([
      "Armature",
      "root",
      "pelvis",
      "spine_01",
      "thigh_l",
      "calf_l",
      "foot_l",
      "ball_l",
      "thigh_r",
      "calf_r",
      "foot_r",
      "ball_r",
    ]);
    const mapping = autoMapRig(catalog);
    expect(mapping.root.bone).toBe("root");
    expect(mapping.hips.bone).toBe("pelvis");
    expect(mapping.leftFoot.bone).toBe("foot_l");
    expect(mapping.rightFoot.bone).toBe("foot_r");
    expect(mapping.leftToe.bone).toBe("ball_l");
    expect(mapping.rightToe.bone).toBe("ball_r");
    expect(mapping.root.confidence).toBe("high");
    expect(missingSlots(mapping)).toEqual([]);
  });

  it("maps Mixamo prefixed names", () => {
    const catalog = makeCatalog([
      "mixamorigHips",
      "mixamorigSpine",
      "mixamorigLeftFoot",
      "mixamorigRightFoot",
      "mixamorigLeftToeBase",
      "mixamorigRightToeBase",
    ]);
    const mapping = autoMapRig(catalog);
    expect(mapping.hips.bone).toBe("mixamorigHips");
    expect(mapping.leftFoot.bone).toBe("mixamorigLeftFoot");
    expect(mapping.leftToe.bone).toBe("mixamorigLeftToeBase");
  });

  it("leaves unmatched slots empty with a reason", () => {
    const catalog = makeCatalog(["root"]);
    const mapping = autoMapRig(catalog);
    expect(mapping.root.bone).toBe("root");
    expect(mapping.leftFoot.bone).toBeNull();
    expect(mapping.leftFoot.reason.length).toBeGreaterThan(0);
    expect(missingSlots(mapping)).toContain("leftFoot");
  });

  it("never assigns one bone to two slots", () => {
    const catalog = makeCatalog(["root", "hips", "foot", "foot_l"]);
    const mapping = autoMapRig(catalog);
    const assigned = [mapping.leftFoot.bone, mapping.rightFoot.bone].filter((bone) => bone !== null);
    expect(new Set(assigned).size).toBe(assigned.length);
  });
});
}

// ---- core-checks ----
{
function check(profile: LocomotionProfile, operatingSpeeds?: Record<string, number>) {
  return evaluateLoadChecks({ profile, tuning: createDefaultTuningSettings(), gravityMps2: 9.81, operatingSpeeds });
}

describe("CBL design checks", () => {
  it("accepts the default profile without errors", () => {
    const report = check(createDefaultProfile());
    expect(report.errors).toEqual([]);
    expect(report.passed).toBe(true);
  });

  it("accepts a 306 N s running row under the drive envelope", () => {
    const profile = createDefaultProfile();
    const jog = profile.animations.find((animation) => animation.animId === "Jog_Fwd_Loop");
    if (jog === undefined) throw new Error("missing jog animation");
    for (const contact of jog.contacts) contact.impulse = [306, 0, 0];
    const report = check(profile);
    expect(report.errors.some((item) => item.id === "friction.belowMinimum")).toBe(false);
    expect(report.warnings.some((item) => item.id === "friction.belowMinimum")).toBe(false);
  });

  it("rejects an onset delay that reaches the stance window", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk animation");
    walk.contacts[0]!.onset = walk.binding.stanceWindowS;
    const report = check(profile);
    expect(report.passed).toBe(false);
    expect(report.errors.some((item) => item.id === "contact.onsetVsStance")).toBe(true);
  });

  it("accepts a declared friction above the row requirement", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk animation");
    walk.contacts[0]!.friction = 5;
    const report = check(profile);
    expect(report.warnings.some((item) => item.id === "friction.belowMinimum")).toBe(false);
  });

  it("rejects a non-positive friction", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk animation");
    walk.contacts[0]!.friction = 0;
    const report = check(profile);
    expect(report.errors.some((item) => item.id === "contact.friction")).toBe(true);
  });

  it("warns when the declared friction is below the required minimum", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk animation");
    walk.contacts[0]!.impulse = [500, 0, 0];
    const report = check(profile);
    expect(report.errors.some((item) => item.id === "friction.belowMinimum")).toBe(false);
    expect(report.warnings.some((item) => item.id === "friction.belowMinimum")).toBe(true);
  });

  it("rejects a running speed above stride times cadence", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk animation");
    walk.binding.strideM = 0.5;
    walk.binding.cadenceMaxHz = 1.0;
    const report = check(profile, { [walk.id]: 2 });
    expect(report.errors.some((item) => item.id === "cadence.speedCap")).toBe(true);
  });

  it("warns when a loop carries a nonzero net impulse", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk animation");
    const report = check(profile);
    expect(report.warnings.some((item) => item.id === "cycle.netImpulse")).toBe(true);
  });

  it("trusts the stored load-aware friction requirement on a generated row", () => {
    const profile = createDefaultProfile();
    const jog = profile.animations.find((animation) => animation.animId === "Jog_Fwd_Loop");
    if (jog === undefined) throw new Error("missing jog animation");
    jog.autoGenerated = true;
    jog.binding.stanceWindowS = 0.2;
    const contact = jog.contacts[0]!;
    contact.onset = 0.18;
    contact.impulse = [200, 0, 0];
    contact.friction = 3.14;
    contact.requiredFriction = 3.14;
    const report = check(profile);
    const contactWarnings = report.warnings.filter(
      (item) =>
        item.id === "friction.belowMinimum" &&
        item.scope.kind === "contact" &&
        item.scope.contactId === contact.id,
    );
    expect(contactWarnings).toEqual([]);
  });

  it("does not apply the loop net check to a generated row set", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk animation");
    walk.autoGenerated = true;
    const report = check(profile);
    const walkWarnings = report.warnings.filter(
      (item) =>
        item.id === "cycle.netImpulse" &&
        item.scope.kind === "animation" &&
        item.scope.animationId === walk.id,
    );
    expect(walkWarnings).toEqual([]);
  });

  it("does not apply the loop net check to a one-shot animation", () => {
    const profile = createDefaultProfile();
    const enter = createDefaultAnimation("Jog_Fwd_Enter", "run");
    enter.loopMode = "once";
    profile.animations.push(enter);
    const report = check(profile);
    const enterWarnings = report.warnings.filter(
      (item) =>
        item.id === "cycle.netImpulse" &&
        item.scope.kind === "animation" &&
        item.scope.animationId === enter.id,
    );
    expect(enterWarnings).toEqual([]);
  });

  it("rejects duplicate animation IDs and missing contact indices", () => {
    const profile = createDefaultProfile();
    profile.animations[1]!.animId = profile.animations[0]!.animId;
    profile.animations[2]!.contacts[0]!.contactIndex = 3;
    const report = check(profile);
    expect(report.errors.some((item) => item.id === "animation.duplicate")).toBe(true);
    expect(report.errors.some((item) => item.id === "contact.indexMissing")).toBe(true);
  });

  it("rejects out-of-domain character values", () => {
    const profile = createDefaultProfile();
    profile.character.mass = 0;
    profile.character.turnAccel = 0;
    profile.character.pivotRate = -1;
    const report = check(profile);
    expect(report.errors.some((item) => item.id === "character.mass")).toBe(true);
    expect(report.errors.some((item) => item.id === "character.latAccel")).toBe(true);
    expect(report.errors.some((item) => item.id === "character.pivot")).toBe(true);
  });

  it("rejects a vertical component on a contact drive", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk animation");
    walk.contacts[0]!.impulse = [30, 0, 5];
    const report = check(profile);
    expect(report.errors.some((item) => item.id === "contact.upReserved")).toBe(true);
  });

  it("reports an animation with no contacts as information, not an error", () => {
    const report = check(createDefaultProfile());
    expect(report.infos.some((item) => item.id === "animation.noContacts")).toBe(true);
  });

  it("validates external force programs independently of animations", () => {
    const profile = createDefaultProfile();
    profile.externals.push({
      id: "external-jetpack",
      name: "jetpack",
      impulse: [0, 0, 1000],
      offset: [0, 0, 0.3],
      onset: 0.15,
      duration: 0.75,
      shape: [0.2, 0.6, 1],
    });
    const report = check(profile);
    expect(report.errors.some((item) => item.id.startsWith("external."))).toBe(false);
    profile.externals[0]!.duration = -1;
    expect(check(profile).errors.some((item) => item.id === "external.duration")).toBe(true);
  });
});
}

// ---- core-controller ----
{
function buildAsset(): { root: THREE.Object3D; clips: THREE.AnimationClip[] } {
  const root = new THREE.Group();
  root.name = "root";
  const hip = new THREE.Object3D();
  hip.name = "hips";
  root.add(hip);
  const clip = new THREE.AnimationClip("move", 1, [
    new THREE.VectorKeyframeTrack("hips.position", [0, 1], [0, 0, 0, 1, 0, 0]),
  ]);
  const still = new THREE.AnimationClip("still", 1, [
    new THREE.VectorKeyframeTrack("hips.position", [0, 1], [0, 0, 0.5, 0, 0, 0.5]),
  ]);
  return { root, clips: [clip, still] };
}

describe("playback controller", () => {
  it("plays the bound clip and advances the pose with time", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    expect(playbackController.setClip("move")).toBe(true);
    playbackController.seek(0.5);
    playbackController.update(0);
    const hips = asset.root.getObjectByName("hips");
    expect(hips?.position.x ?? -1).toBeCloseTo(0.5, 4);
    playbackController.detachAsset();
  });

  it("advances only while playing and loops inside the duration", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    playbackController.setClip("move");
    playbackController.pause();
    playbackController.seek(0.2);
    playbackController.update(0.2);
    expect(playbackController.getTime()).toBeCloseTo(0.2, 4);
    playbackController.play();
    playbackController.update(0.3);
    expect(playbackController.getTime()).toBeCloseTo(0.5, 4);
    playbackController.update(0.8);
    expect(playbackController.getTime()).toBeLessThan(1);
    expect(playbackController.getTime()).toBeGreaterThanOrEqual(0);
    playbackController.detachAsset();
  });

  it("stops at the end in once mode and keeps the last pose", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    playbackController.configure({ loopMode: "once", speed: 1, direction: 1, rootMotionMode: "auto", rootMotionScale: 1, pelvisOffsetM: 0 });
    playbackController.setClip("move");
    playbackController.play();
    playbackController.update(2);
    expect(playbackController.getTime()).toBeCloseTo(1, 4);
    expect(playbackController.isPlaying()).toBe(false);
    playbackController.detachAsset();
  });

  it("keeps the authored end pose when seeking to a once endpoint", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    playbackController.configure({ loopMode: "once", speed: 1, direction: 1, rootMotionMode: "auto", rootMotionScale: 1, pelvisOffsetM: 0 });
    playbackController.setClip("move");
    playbackController.seek(1);
    playbackController.update(0);
    const hips = asset.root.getObjectByName("hips");
    expect(hips?.position.x ?? -1).toBeCloseTo(1, 3);
    playbackController.detachAsset();
  });

  it("reverses with the direction flag and stops at zero in once mode", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    playbackController.configure({ loopMode: "once", direction: -1 });
    playbackController.setClip("move");
    playbackController.seek(0.4);
    playbackController.play();
    playbackController.update(0.1);
    expect(playbackController.getTime()).toBeCloseTo(0.3, 4);
    playbackController.update(1);
    expect(playbackController.getTime()).toBeCloseTo(0, 4);
    expect(playbackController.isPlaying()).toBe(false);
    playbackController.detachAsset();
  });

  it("applies the pelvis offset on the studio +Z axis", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, "hips");
    playbackController.setClip("still");
    playbackController.configure({ rootMotionMode: "in-place", pelvisOffsetM: 0.2 });
    playbackController.seek(0.5);
    playbackController.update(0);
    expect(playbackController.holder.position.z).toBeCloseTo(0.2, 6);
    playbackController.detachAsset();
  });

  it("classifies a translating root as root motion and holds in place when asked", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, "hips");
    playbackController.setClip("move");
    expect(playbackController.getAuthoredDisplacement()).toBeGreaterThan(0.5);
    playbackController.configure({ rootMotionMode: "auto" });
    expect(playbackController.getResolvedRootMotion()).toBe("root-motion");
    playbackController.configure({ rootMotionMode: "in-place" });
    playbackController.seek(0.5);
    playbackController.update(0);
    expect(playbackController.getResolvedRootMotion()).toBe("in-place");
    playbackController.detachAsset();
  });
});
}

// ---- core-derive ----
{
const tuning = createDefaultTuningSettings();

describe("profile derivation", () => {
  it("derives per-animation values from the supplied operating speed", () => {
    const profile = createDefaultProfile();
    const derived = deriveProfile({
      profile,
      tuning,
      gravityMps2: 9.81,
      operatingSpeeds: { [profile.animations[1]?.id ?? ""]: 1.4956 },
    });
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    expect(walk).toBeDefined();
    const walkDerived = derived[walk?.id ?? ""];
    expect(walkDerived).toBeDefined();
    expect(walkDerived?.operatingSpeedMps).toBeCloseTo(1.4956, 6);
    expect(walkDerived?.speedCapMps).toBeCloseTo(1.4 * 1.35, 6);
    expect(walkDerived?.phaseRateHz).toBeCloseTo(1.4956 / 1.4, 6);
    expect(walkDerived?.peakForceN).not.toBeNull();
    expect(walkDerived?.peakForceN ?? 0).toBeGreaterThan(0);
    expect(walkDerived?.coneUsePeak ?? 0).toBeLessThan(1);
    expect(walkDerived?.cycleNetImpulseNs).toBeCloseTo(314, 6);
    expect(walkDerived?.contacts).toHaveLength(2);
    expect(walkDerived?.contacts[0]?.part).toBe("left");
    expect(walkDerived?.contacts[0]?.deltaVPerPlantMps).toBeCloseTo(157 / 80, 6);
    const walkContact = walk?.contacts[0];
    expect(walkContact?.friction).toBeCloseTo(0.38, 2);
    expect(walkDerived?.contacts[0]?.requiredFriction ?? Number.POSITIVE_INFINITY)
      .toBeLessThanOrEqual(walkContact?.friction ?? 0);
  });

  it("raises the required friction when the plant load is shared", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    const contact = walk?.contacts[0];
    if (walk === undefined || contact === undefined) throw new Error("missing walk row");
    const single = requiredFriction(walk, contact, 9.81, 60, 80 * 9.81);
    const shared = requiredFriction(walk, contact, 9.81, 60, 80 * 9.81 * 0.5);
    expect(single).not.toBeNull();
    expect(shared).toBeCloseTo((single ?? 0) * 2, 6);
  });

  it("reports a small net impulse for a row that gives most of its lobe back", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk");
    for (const contact of walk.contacts) {
      contact.shape = [-1, -0.4, 0.3, 0.05];
    }
    const derived = deriveProfile({ profile, tuning, gravityMps2: 9.81 })[walk.id];
    const forward = 157;
    expect(derived?.cycleNetImpulseNs ?? 1).toBeLessThan(forward * 0.1);
    expect(Math.abs(derived?.contacts[0]?.deltaVPerPlantMps ?? 1)).toBeLessThan(0.2);
  });

  it("bounds the turn radius by both turn limits", () => {
    const slow = turnRadiusM(1.5, 4, 180);
    expect(slow).toBeCloseTo(Math.max((1.5 * 1.5) / 4, 1.5 / ((180 * Math.PI) / 180)), 6);
    const fast = turnRadiusM(4.4, 4, 180);
    expect(fast).toBeCloseTo(Math.max((4.4 * 4.4) / 4, 4.4 / Math.PI), 6);
    expect(turnRadiusM(null, 4, 180)).toBeNull();
  });
});
}

// ---- core-frame-resize ----
{
/** Harness with a mutable measured size and a write spy. */
function createHarness(size: RenderSize | null) {
  let measured = size;
  const writes: RenderSize[] = [];
  const read = vi.fn(() => measured);
  const write = vi.fn((next: RenderSize) => { writes.push(next); });
  const resize = new FrameResize(read, write);
  return {
    resize,
    read,
    write,
    writes,
    measure(next: RenderSize | null): void { measured = next; },
  };
}

const SIZE_A: RenderSize = { width: 640, height: 480, pixelRatio: 1 };
const SIZE_B: RenderSize = { width: 800, height: 480, pixelRatio: 1 };

describe("frame resize scheduling", () => {
  it("applies the first measured size on the first frame", () => {
    const harness = createHarness(SIZE_A);
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes).toEqual([SIZE_A]);
    expect(harness.resize.getAppliedSize()).toEqual(SIZE_A);
  });

  it("defers a requested resize until the next frame starts", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.measure(SIZE_B);
    harness.resize.request();
    // Recording the request must not touch the drawing buffer: that clears it before the paint.
    expect(harness.read).toHaveBeenCalledTimes(1);
    expect(harness.writes).toEqual([SIZE_A]);
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes).toEqual([SIZE_A, SIZE_B]);
  });

  it("coalesces several requests into one write per frame", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.measure(SIZE_B);
    harness.resize.request();
    harness.resize.request();
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes).toEqual([SIZE_A, SIZE_B]);
    expect(harness.resize.beginFrame()).toBe(false);
    expect(harness.writes).toHaveLength(2);
  });

  it("skips writes when the measured size is unchanged", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(false);
    expect(harness.writes).toEqual([SIZE_A]);
  });

  it("keeps the last applied size while the container has no drawable area", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.measure(null);
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(false);
    expect(harness.writes).toEqual([SIZE_A]);
    expect(harness.resize.getAppliedSize()).toEqual(SIZE_A);
    harness.measure(SIZE_B);
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes).toEqual([SIZE_A, SIZE_B]);
  });

  it("reapplies after a pixel ratio change at the same layout size", () => {
    const harness = createHarness(SIZE_A);
    harness.resize.beginFrame();
    harness.measure({ ...SIZE_A, pixelRatio: 1.5 });
    harness.resize.request();
    expect(harness.resize.beginFrame()).toBe(true);
    expect(harness.writes.at(-1)?.pixelRatio).toBe(1.5);
  });
});
}

// ---- core-session ----
{
function snapshot(): SessionSnapshot {
  return {
    appVersion: "1.0.0",
    savedAt: "2026-01-01T00:00:00.000Z",
    asset: {
      name: "walk.glb",
      format: "glb",
      fingerprint: "sha256:0123456789abcdef",
      fileSize: 1024,
      upAxis: "Y",
      unitScale: 1,
      boneCount: 24,
      clipCount: 3,
    },
    clip: { name: "Walk_Loop", duration: 1.2, role: "walk" },
    rig: {
      mapping: {
        root: "root",
        hips: "pelvis",
        leftFoot: "foot_l",
        rightFoot: "foot_r",
        leftToe: "ball_l",
        rightToe: "ball_r",
      },
      sole: {
        left: { method: "skinned-vertices", offsetM: 0, pointCount: 6, note: "ok" },
        right: { method: "skinned-vertices", offsetM: 0, pointCount: 6, note: "ok" },
      },
    },
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    preview: createDefaultPreviewSettings(),
    playback: createDefaultPlaybackSettings(),
    design: createDefaultDesignReferences(),
    profile: createDefaultProfile(),
    clipLoopOverrides: { Walk_Loop: "loop" },
    analysisSummary: {
      algorithmVersion: "cbl-analyzer/1.0.0",
      settingsHash: "abc",
      confidence: "high",
      warnings: [],
      metrics: { "root.medianSpeed": 1.5, "foot.maxLift": null },
    },
    units: { length: "m", time: "s", mass: "kg", force: "N", impulse: "N*s" },
  };
}

describe("profile file names", () => {
  it("uses the project name and strips characters a file name cannot contain", () => {
    expect(profileFileName("Demo")).toBe("Demo.toml");
    expect(profileFileName("  ")).toBe("locomotion-profile.toml");
    expect(profileFileName("a/b:c")).toBe("a-b-c.toml");
  });
});

describe("session document", () => {
  it("wraps a snapshot with the versioned schema tag", () => {
    const document = buildSessionDocument(snapshot());
    expect(document.schema).toBe(SESSION_SCHEMA);
    expect(document.schema).toBe("locomotion-studio/2.0");
  });

  it("round-trips a valid document", () => {
    const document = buildSessionDocument(snapshot());
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(true);
    expect(parsed.snapshot?.profile.animations.length).toBe(3);
    expect(parsed.snapshot?.profile.animations[1]?.defaults?.contacts.length).toBe(2);
    expect(parsed.snapshot?.rig.mapping.root).toBe("root");
    expect(parsed.snapshot?.units.impulse).toBe("N*s");
    expect(parsed.snapshot?.clipLoopOverrides).toEqual({ Walk_Loop: "loop" });
  });

  it("rejects malformed JSON", () => {
    const parsed = parseSessionDocument("{ not json");
    expect(parsed.ok).toBe(false);
    expect(parsed.errors.length).toBeGreaterThan(0);
  });

  it("rejects an unknown version with a user-facing message", () => {
    const document = buildSessionDocument(snapshot()) as unknown as Record<string, unknown>;
    document["schema"] = "locomotion-studio/9.9";
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(false);
    expect(parsed.errors[0]).toContain("version is not supported");
  });

  it("rejects the legacy per-state schema tag", () => {
    const document = buildSessionDocument(snapshot()) as unknown as Record<string, unknown>;
    document["schema"] = "locomotion-studio/1.2";
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(false);
    expect(parsed.errors[0]).toContain("version is not supported");
  });

  it("rejects a document with an invalid profile shape", () => {
    const document = buildSessionDocument(snapshot()) as unknown as Record<string, unknown>;
    document["profile"] = { format: "not-a-profile", character: {}, states: [] };
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(false);
  });

  it("rejects a document without units", () => {
    const document = buildSessionDocument(snapshot()) as unknown as Record<string, unknown>;
    delete document["units"];
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(false);
  });
});
}

// ---- core-toml ----
{
describe("CBL profile TOML", () => {
  it("parses the bundled demo rows", () => {
    const path = new URL("../../../Demo/Assets/Config/LocomotionProfile.toml", import.meta.url);
    // The demo keeps the character in its project document, so the profile reader gets that block.
    const text = readFileSync(path, "utf8") + "\n[character]\nmass = 80.0\nturn_accel = 3.5\npivot_rate = 143.2\n";
    const parsed = parseProfileToml(text);
    expect(parsed.ok, parsed.ok ? "" : parsed.errors.join("\n")).toBe(true);
    if (!parsed.ok || parsed.parsed === undefined) return;
    expect(parsed.parsed.entries.length).toBe(21);
    expect(parsed.parsed.entries.reduce((total, entry) => total + entry.contacts.length, 0)).toBe(45);
    for (const entry of parsed.parsed.entries) {
      for (const contact of entry.contacts) {
        expect(contact.shape.length).toBeGreaterThan(0);
        expect(contact.shape.at(-1) ?? 0).toBeGreaterThan(0);
      }
    }
  });

  it("writes the format tag, character block, animation tables, and contact tables", () => {
    const profile = createDefaultProfile();
    profile.externals.push({
      id: "e1",
      name: "explosion",
      impulse: [-300, -120, 0],
      offset: [0, -0.4, 0],
      onset: 0,
      duration: 0,
      shape: createShape(),
    });
    const text = serializeProfileToml(profile, undefined, "1.0.0");
    expect(text).toContain("# CBL profile generated by CBL Parameter Studio 1.0.0.");
    expect(text).toContain('format = "cbl.profile"');
    expect(text).toContain("[character]");
    expect(text).toContain("mass");
    expect(text).toContain("[character.left]");
    expect(text).toContain("max_force  = 3.0");
    expect(text).toContain("force_rise = 0.08");
    expect(text).toContain('[anim."Walk_Fwd_Loop".left.0]');
    expect(text).toContain("friction   = 0.38");
    expect(text).toContain("onset");
    expect(text).toContain("impulse    = [157.0, 0.0, 0.0]");
    expect(text).toContain("shape      = [1.0]");
    expect(text).not.toContain("absorption");
    expect(text).toContain("[external.explosion]");
    expect(text).toContain("impulse  = [-300.0, -120.0, 0.0]");
    expect(text).toContain("duration = 0.0");
  });

  it("writes design notes as file-header comments", () => {
    const profile = createDefaultProfile();
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk");
    walk.contacts[0]!.onset = walk.binding.stanceWindowS;
    const report = evaluateLoadChecks({
      profile,
      tuning: createDefaultTuningSettings(),
      gravityMps2: 9.81,
    });
    expect(report.warnings.length).toBeGreaterThan(0);
    const text = serializeProfileToml(profile, report, "1.0.0");
    expect(text).toContain("# CBL design checks: notes");
    expect(text).toContain("# NOTE:");
  });

  it("round-trips every profile value", () => {
    const profile = createDefaultProfile();
    profile.character.mass = 92.5;
    profile.character.maxForceLeft = 2.2;
    profile.character.maxForceRight = 2.4;
    profile.character.forceRiseLeft = 0.15;
    profile.character.forceRiseRight = 0.18;
    const walk = profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    if (walk === undefined) throw new Error("missing walk");
    walk.contacts[0]!.friction = 0.42;
    walk.contacts[0]!.impulse = [20, 5, 0];
    walk.contacts[0]!.shape = [-0.2, 0.1, 0.5, 0.8];
    const parsed = parseProfileToml(serializeProfileToml(profile));
    expect(parsed.ok).toBe(true);
    const parsedProfile = parsed.parsed;
    expect(parsedProfile).toBeDefined();
    expect(parsedProfile?.character.mass).toBeCloseTo(92.5, 4);
    expect(parsedProfile?.character.maxForceLeft).toBeCloseTo(2.2, 4);
    expect(parsedProfile?.character.maxForceRight).toBeCloseTo(2.4, 4);
    expect(parsedProfile?.character.forceRiseLeft).toBeCloseTo(0.15, 4);
    expect(parsedProfile?.character.forceRiseRight).toBeCloseTo(0.18, 4);
    const parsedWalk = parsedProfile?.entries.find((entry) => entry.animId === "Walk_Fwd_Loop");
    expect(parsedWalk?.contacts[0]?.friction).toBeCloseTo(0.42, 4);
    expect(parsedWalk?.contacts[0]?.impulse[0]).toBeCloseTo(20, 4);
    expect(parsedWalk?.contacts[0]?.shape).toEqual([-0.2, 0.1, 0.5, 0.8]);
    expect(parsedWalk?.contacts[0]?.part).toBe("left");
    expect(parsedWalk?.contacts[0]?.contactIndex).toBe(0);
  });

  it("round-trips external timing and force curve", () => {
    const profile = createDefaultProfile();
    profile.externals.push({
      id: "external-jetpack",
      name: "jetpack",
      impulse: [0, 0, 1000],
      offset: [0, 0, 0.3],
      onset: 0.15,
      duration: 0.75,
      shape: [0.05, 0.3, 0.8, 1],
    });
    const parsed = parseProfileToml(serializeProfileToml(profile));
    expect(parsed.ok).toBe(true);
    const jetpack = parsed.parsed?.externals.find((entry) => entry.name === "jetpack");
    expect(jetpack?.impulse[2]).toBeCloseTo(1000, 4);
    expect(jetpack?.onset).toBeCloseTo(0.15, 4);
    expect(jetpack?.duration).toBeCloseTo(0.75, 4);
    expect(jetpack?.shape).toEqual([0.05, 0.3, 0.8, 1]);
  });

  it("merges parsed content and keeps binding measurements", () => {
    const current = createDefaultProfile();
    const parsed = parseProfileToml(serializeProfileToml(current));
    if (!parsed.ok || parsed.parsed === undefined) throw new Error("parse failed");
    const merged = mergeParsedProfile(parsed.parsed, current, (animId) =>
      createDefaultAnimation(animId, roleForClipName(animId)),
    );
    const walk = merged.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    expect(walk?.binding.strideM).toBeCloseTo(1.4, 4);
    expect(walk?.binding.solePointCount).toBe(4);
    expect(walk?.contacts).toHaveLength(2);
  });

  it("rejects unknown tables and keys", () => {
    const text = [
      'format = "cbl.profile"',
      "[character]",
      "mass = 80.0",
      "turn_accel = 4.0",
      "pivot_rate = 180.0",
      "unknown_key = 1.0",
    ].join("\n");
    const parsed = parseProfileToml(text);
    expect(parsed.ok).toBe(false);
    expect(parsed.errors.join(" ")).toContain("unknown_key");
  });

  it("rejects the removed absorption key", () => {
    const text = [
      'format = "cbl.profile"',
      "[character]",
      "mass = 80.0",
      "turn_accel = 4.0",
      "pivot_rate = 180.0",
      '[anim."Walk_Fwd_Loop".left.0]',
      "friction = 0.38",
      "onset = 0.08",
      "impulse = [157.0, 0.0, 0.0]",
      "absorption = 0.33",
    ].join("\n");
    const parsed = parseProfileToml(text);
    expect(parsed.ok).toBe(false);
    expect(parsed.errors.join(" ")).toContain("absorption");
  });

  it("rejects a contact table that misses a required key", () => {
    const text = [
      'format = "cbl.profile"',
      "[character]",
      "mass = 80.0",
      "turn_accel = 4.0",
      "pivot_rate = 180.0",
      '[anim."Walk_Fwd_Loop".left.0]',
      "onset = 0.08",
    ].join("\n");
    const parsed = parseProfileToml(text);
    expect(parsed.ok).toBe(false);
    expect(parsed.errors.join(" ")).toContain("impulse");
  });

  it("rejects a contact row without friction", () => {
    const text = [
      'format = "cbl.profile"',
      "[character]",
      "mass = 80.0",
      "turn_accel = 4.0",
      "pivot_rate = 180.0",
      '[anim."Walk_Fwd_Loop".left.0]',
      "onset = 0.08",
      "impulse = [157.0, 0.0, 0.0]",
    ].join("\n");
    const parsed = parseProfileToml(text);
    expect(parsed.ok).toBe(false);
    expect(parsed.errors.join(" ")).toContain("friction");
  });

  it("rejects a non-positive friction", () => {
    const text = [
      'format = "cbl.profile"',
      "[character]",
      "mass = 80.0",
      "turn_accel = 4.0",
      "pivot_rate = 180.0",
      '[anim."Walk_Fwd_Loop".left.0]',
      "friction = 0.0",
      "onset = 0.08",
      "impulse = [157.0, 0.0, 0.0]",
    ].join("\n");
    const parsed = parseProfileToml(text);
    expect(parsed.ok).toBe(false);
    expect(parsed.errors.join(" ")).toContain("friction");
  });
});
}
