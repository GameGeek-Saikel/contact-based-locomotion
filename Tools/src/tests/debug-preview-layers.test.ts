import * as THREE from "three";
import { Line2 } from "three/addons/lines/Line2.js";
import { LineMaterial } from "three/addons/lines/LineMaterial.js";
import { describe, expect, it } from "vitest";
import { computeDriveImpulses } from "../core/debug/driveImpulse";
import { computeFootTrajectories } from "../core/debug/footTrajectory";
import { computeBodyVelocity } from "../core/debug/bodyVelocity";
import { computeCurrentSlipPaths, formatSlipDistance, slipLabelAtTime } from "../core/debug/slipTrajectory";
import { DriveImpulsePreview } from "../core/render/impulseOverlay";
import { BoneOverlay } from "../core/render/boneOverlay";
import { SlipTrajectoryPreview } from "../core/render/slipTrajectoryOverlay";
import { BodyVelocityPreview } from "../core/render/bodyVelocityOverlay";
import { OriginalAnimationGhost } from "../core/render/originalAnimationGhost";
import { ORIGINAL_ANIMATION_GHOST_NAME } from "../core/render/originalAnimationGhost";
import { PenetrationOverlay } from "../core/render/penetrationOverlay";
import type { AnalysisResult } from "../types/analysis";
import type { LocomotionProfile } from "../types/profile";
import { makeInterval, makeSeries } from "./analysis-fixtures";

function makeProfile(): LocomotionProfile {
  return {
    format: "cbl.profile",
    character: { mass: 80, turnAccel: 4, pivotRate: 180, maxForceLeft: 3, maxForceRight: 3, forceRiseLeft: 0.08, forceRiseRight: 0.08, peakPowerLeft: 14.6, peakPowerRight: 14.6 },
    animations: [{
      id: "walk-anim",
      animId: "Walk_Fwd_Loop",
      role: "walk",
      note: "",
      contacts: [{
        id: "left-0",
        part: "left",
        contactIndex: 0,
        onset: 0.1,
        impulse: [10, 0, 0],
        friction: 1,
        shape: [1],
      }],
      binding: {
        patternRegime: "walk",
        strideM: 1,
        cadenceMaxHz: 2,
        stanceWindowS: 1,
        solePointCount: 2,
        contactIndices: { left: [0], right: [] },
      },
    }],
    externals: [],
  };
}

/** The same animation with one active row per foot, for color and anchor checks. */
function makeTwoFootProfile(): LocomotionProfile {
  const profile = makeProfile();
  const animation = profile.animations[0];
  if (animation === undefined) throw new Error("missing animation");
  animation.contacts.push({
    id: "right-0",
    part: "right",
    contactIndex: 0,
    onset: 0.1,
    impulse: [0, 30, 0],
    friction: 1,
    shape: [1],
  });
  animation.binding.contactIndices.right = [0];
  return profile;
}

describe("foot trajectory", () => {
  it("keeps both sole paths and decimates the samples", () => {
    const series = makeSeries(11, 10);
    for (let index = 0; index < 11; index += 1) {
      series.feet.left.position[index * 3] = index * 0.1;
      series.feet.left.position[index * 3 + 2] = Math.sin(index) * 0.05;
      series.feet.right.position[index * 3] = -index * 0.1;
    }
    const paths = computeFootTrajectories({ series }, 6);
    expect(paths.map((path) => path.foot)).toEqual(["left", "right"]);
    expect(paths[0]?.points.length).toBeLessThanOrEqual(7);
    expect(paths[0]?.points[0]).toEqual([0, 0, 0]);
  });

  it("returns no path without movement or analysis", () => {
    expect(computeFootTrajectories(null)).toEqual([]);
    const series = makeSeries(6, 10);
    expect(computeFootTrajectories({ series })).toEqual([]);
  });

  it("reads one fixed toe probe instead of switching to the lower probe", () => {
    const series = makeSeries(6, 10);
    series.feet.left.toeProbe = new Float32Array(18);
    series.feet.left.heelProbe = new Float32Array(18);
    for (let index = 0; index < 6; index += 1) {
      series.feet.left.toeProbe[index * 3] = index * 0.2;
      series.feet.left.heelProbe[index * 3] = -index * 0.2;
    }
    const paths = computeFootTrajectories({ series });
    const left = paths.find((path) => path.foot === "left");
    expect(left?.points[1]?.[0]).toBeCloseTo(0.2);
    const heelPaths = computeFootTrajectories({ series }, undefined, undefined, "heel");
    const heel = heelPaths.find((path) => path.foot === "left");
    expect(heel?.points[1]?.[0]).toBeCloseTo(-0.2);
  });
});

describe("slip trajectory", () => {
  it("measures the sole drift after the preview body offset is removed", () => {
    const series = makeSeries(6, 10);
    series.feet.left.solePoints = new Float32Array(18);
    series.feet.left.solePointCount = 1;
    const analysis = {
      series,
      contacts: [makeInterval("left", 0, 0.5, 0, 5)],
    } as unknown as AnalysisResult;
    const paths = computeCurrentSlipPaths({
      analysis,
      time: 0.3,
      offsetAtTime: (time) => [time, 0],
    });
    expect(paths).toHaveLength(1);
    const path = paths[0];
    if (path === undefined) throw new Error("missing slip path");
    expect(path.cumulativeM[path.cumulativeM.length - 1]).toBeCloseTo(0.5, 5);
    const label = slipLabelAtTime(path, 0.3);
    expect(label.distanceM).toBeCloseTo(0.3, 5);
    expect(label.text).toBe("Slip 30.0 cm");
  });

  it("keeps a foot glued to the moving body at zero slip", () => {
    const series = makeSeries(6, 10);
    series.feet.left.solePoints = new Float32Array(18);
    series.feet.left.solePointCount = 1;
    for (let index = 0; index < 6; index += 1) {
      // The clip moves the foot backward exactly as the preview body moves forward, so the
      // visible sole stays on the ground.
      series.feet.left.solePoints[index * 3] = -index * 0.1;
    }
    const analysis = {
      series,
      contacts: [makeInterval("left", 0, 0.5, 0, 5)],
    } as unknown as AnalysisResult;
    const paths = computeCurrentSlipPaths({
      analysis,
      time: 0.3,
      offsetAtTime: (time) => [time, 0],
    });
    expect(paths[0]?.cumulativeM.at(-1)).toBeCloseTo(0, 6);
    expect(formatSlipDistance(0.024)).toBe("Slip 2.4 cm");
    expect(formatSlipDistance(0.0024)).toBe("Slip 2.4 mm");
  });
});

describe("body velocity", () => {
  it("anchors the kernel velocity at the model center", () => {
    const vector = computeBodyVelocity({
      velocity: [2, 0],
      origin: [0.6, 0.4, 0.95],
    });
    expect(vector?.origin[0]).toBeCloseTo(0.6);
    expect(vector?.origin[1]).toBeCloseTo(0.4);
    expect(vector?.origin[2]).toBeCloseTo(0.95);
    expect(vector?.direction).toEqual([1, 0, 0]);
    expect(vector?.speedMps).toBeCloseTo(2);
    expect(vector?.bodyLengthM).toBeCloseTo(0.32);
    expect(computeBodyVelocity({ origin: [0, 0, 0], velocity: [0, 0] })).toBeNull();
    expect(computeBodyVelocity({ origin: [0, 0, 0], velocity: null })).toBeNull();
  });

  it("renders one blue arrow with a speed label", () => {
    const preview = new BodyVelocityPreview();
    const labels = preview.update(true, [0, 0, 0.95], [2, 0]);
    expect(preview.group.visible).toBe(true);
    expect(labels[0]?.text).toBe("2.00 m/s");
    const shaft = preview.group.children[0] as THREE.Mesh;
    expect((shaft.material as THREE.MeshBasicMaterial).color.getHex()).toBe(0x5b9ff0);
    expect(preview.update(false, [0, 0, 0.95], [2, 0])).toEqual([]);
    preview.dispose();
  });
});

describe("slip overlay", () => {
  it("draws the current contact in red and labels its distance", () => {
    const series = makeSeries(6, 10);
    series.feet.left.solePoints = new Float32Array(18);
    series.feet.left.solePointCount = 1;
    const analysis = {
      series,
      contacts: [makeInterval("left", 0, 0.5, 0, 5)],
    } as unknown as AnalysisResult;
    const preview = new SlipTrajectoryPreview();
    const labels = preview.update(true, analysis, 0.3, "motion", (time) => [time, 0], [800, 600]);
    expect(preview.group.visible).toBe(true);
    expect(preview.group.children).toHaveLength(1);
    const line = preview.group.children[0] as Line2;
    const material = line.material as LineMaterial;
    expect(material.color.getHex()).toBe(0xef5350);
    expect(material.linewidth).toBeCloseTo(3.5);
    expect(material.depthTest).toBe(false);
    expect(material.resolution.x).toBe(800);
    expect(material.resolution.y).toBe(600);
    expect(labels[0]?.text).toContain("Slip");
    preview.dispose();
  });
});

describe("drive impulse arrows", () => {
  it("resolves the active contact after onset and scales the arrow length", () => {
    const series = makeSeries(11, 10);
    series.rootYaw.fill(0);
    series.rootPosition[15] = 0.25;
    series.rootPosition[16] = -0.1;
    series.rootPosition[17] = 0.9;
    // A different sole position proves the arrow does not follow the foot.
    series.feet.left.position[15] = 1;
    series.feet.left.position[16] = 2;
    const analysis = {
      clipName: "Walk_Fwd_Loop",
      series,
      contacts: [makeInterval("left", 0, 1, 0, 10)],
    } as unknown as AnalysisResult;
    const vectors = computeDriveImpulses({ analysis, profile: makeProfile(), activeAnimationId: "walk-anim", time: 0.5 });
    expect(vectors).toHaveLength(1);
    expect(vectors[0]?.foot).toBe("left");
    expect(vectors[0]?.origin[0]).toBeCloseTo(0.25);
    expect(vectors[0]?.origin[1]).toBeCloseTo(-0.1);
    expect(vectors[0]?.origin[2]).toBeCloseTo(0.9);
    expect(vectors[0]?.direction).toEqual([1, 0, 0]);
    expect(vectors[0]?.magnitudeNs).toBeCloseTo(10);
    expect(vectors[0]?.bodyLengthM).toBeCloseTo(0.05);
  });

  it("keeps the shaft length linear across the authored impulse range", () => {
    const series = makeSeries(11, 10);
    series.rootYaw.fill(0);
    const analysis = {
      clipName: "Walk_Fwd_Loop",
      series,
      contacts: [makeInterval("left", 0, 1, 0, 10)],
    } as unknown as AnalysisResult;
    for (const [impulse, expected] of [[10, 0.05], [30, 0.15], [60, 0.3], [200, 1]] as const) {
      const profile = makeProfile();
      const animation = profile.animations[0];
      if (animation === undefined) throw new Error("missing animation");
      const contact = animation.contacts[0];
      if (contact === undefined) throw new Error("missing contact");
      contact.impulse = [impulse, 0, 0];
      const vectors = computeDriveImpulses({ analysis, profile, activeAnimationId: "walk-anim", time: 0.5 });
      expect(vectors[0]?.bodyLengthM).toBeCloseTo(expected);
    }
  });

  it("hides before the onset and without an animation", () => {
    const series = makeSeries(11, 10);
    const analysis = {
      clipName: "Walk_Fwd_Loop",
      series,
      contacts: [makeInterval("left", 0, 1, 0, 10)],
    } as unknown as AnalysisResult;
    expect(computeDriveImpulses({ analysis, profile: makeProfile(), activeAnimationId: "walk-anim", time: 0.05 })).toEqual([]);
    expect(computeDriveImpulses({ analysis, profile: makeProfile(), activeAnimationId: null, time: 0.5 })).toEqual([]);
  });

  it("rotates the character-frame impulse by root yaw", () => {
    const series = makeSeries(11, 10);
    series.rootYaw.fill(Math.PI / 2);
    series.feet.left.position[15] = 0;
    series.feet.left.position[16] = 0;
    const analysis = {
      clipName: "Walk_Fwd_Loop",
      series,
      contacts: [makeInterval("left", 0, 1, 0, 10)],
    } as unknown as AnalysisResult;
    const vectors = computeDriveImpulses({ analysis, profile: makeProfile(), activeAnimationId: "walk-anim", time: 0.5 });
    expect(vectors[0]?.direction[0]).toBeCloseTo(0);
    expect(vectors[0]?.direction[1]).toBeCloseTo(1);
  });

  it("shares the model-center anchor and colors each arrow by foot", () => {
    const series = makeSeries(11, 10);
    series.rootYaw.fill(0);
    series.rootPosition[15] = 0.2;
    series.rootPosition[16] = 0.1;
    series.rootPosition[17] = 0.95;
    const analysis = {
      clipName: "Walk_Fwd_Loop",
      series,
      contacts: [makeInterval("left", 0, 1, 0, 10), makeInterval("right", 0, 1, 0, 10)],
    } as unknown as AnalysisResult;
    const preview = new DriveImpulsePreview();
    const labels = preview.update(true, analysis, 0.5, makeTwoFootProfile(), "walk-anim");
    expect(preview.group.visible).toBe(true);
    expect(labels.map((label) => label.text)).toEqual(["10.0 N·s", "30.0 N·s"]);
    const leftArrow = preview.group.children[0] as THREE.Group;
    const rightArrow = preview.group.children[1] as THREE.Group;
    for (const arrow of [leftArrow, rightArrow]) {
      expect(arrow.position.x).toBeCloseTo(0.2);
      expect(arrow.position.y).toBeCloseTo(0.1);
      expect(arrow.position.z).toBeCloseTo(0.95);
    }
    const leftShaft = leftArrow.children[0] as THREE.Mesh;
    const rightShaft = rightArrow.children[0] as THREE.Mesh;
    const leftHead = leftArrow.children[1] as THREE.Mesh;
    const rightHead = rightArrow.children[1] as THREE.Mesh;
    expect((leftShaft.material as THREE.MeshBasicMaterial).color.getHex()).toBe(0x35c4d7);
    expect((rightShaft.material as THREE.MeshBasicMaterial).color.getHex()).toBe(0xf08a3c);
    // Magnitude changes the shaft body only; the width and the head stay fixed.
    expect(leftShaft.scale.x).toBeCloseTo(rightShaft.scale.x);
    expect(rightShaft.scale.y).toBeGreaterThan(leftShaft.scale.y);
    expect(leftHead.scale.x).toBeCloseTo(rightHead.scale.x);
    expect(leftHead.scale.y).toBeCloseTo(rightHead.scale.y);
    preview.dispose();
  });

  it("maps a loop-wrapped stance to its one contact row and skips the wrapped tail", () => {
    const series = makeSeries(11, 10);
    series.rootYaw.fill(0);
    const continuation = makeInterval("right", 0, 0.2, 0, 2, {
      loopWrapGroup: "loop-right",
      loopWrapContinuation: true,
    });
    const anchor = makeInterval("right", 0.6, 1, 6, 10, { loopWrapGroup: "loop-right" });
    const analysis = {
      clipName: "Walk_Fwd_Loop",
      series,
      contacts: [continuation, anchor],
    } as unknown as AnalysisResult;
    expect(computeDriveImpulses({ analysis, profile: makeTwoFootProfile(), activeAnimationId: "walk-anim", time: 0.1 })).toEqual([]);
    const vectors = computeDriveImpulses({ analysis, profile: makeTwoFootProfile(), activeAnimationId: "walk-anim", time: 0.8 });
    expect(vectors.map((vector) => vector.foot)).toEqual(["right"]);
  });

  it("fans parallel foot arrows so both colors stay visible", () => {
    const series = makeSeries(11, 10);
    series.rootYaw.fill(0);
    const analysis = {
      clipName: "Walk_Fwd_Loop",
      series,
      contacts: [makeInterval("left", 0, 1, 0, 10), makeInterval("right", 0, 1, 0, 10)],
    } as unknown as AnalysisResult;
    const profile = makeTwoFootProfile();
    const animation = profile.animations[0];
    if (animation === undefined) throw new Error("missing animation");
    const right = animation.contacts.find((contact) => contact.part === "right");
    if (right === undefined) throw new Error("missing right contact");
    right.impulse = [30, 0, 0];
    const preview = new DriveImpulsePreview();
    preview.update(true, analysis, 0.5, profile, "walk-anim");
    const leftArrow = preview.group.children[0] as THREE.Group;
    const rightArrow = preview.group.children[1] as THREE.Group;
    expect(leftArrow.position.y).toBeCloseTo(-0.02);
    expect(rightArrow.position.y).toBeCloseTo(0.02);
    preview.dispose();
  });
});

describe("bone overlay", () => {
  it("ignores the original-animation ghost skeleton", () => {
    const root = new THREE.Group();
    const addChain = (parent: THREE.Object3D): void => {
      let current = parent;
      for (let index = 0; index < 4; index += 1) {
        const bone = new THREE.Bone();
        current.add(bone);
        current = bone;
      }
    };
    addChain(root);
    const ghost = new THREE.Group();
    ghost.name = ORIGINAL_ANIMATION_GHOST_NAME;
    root.add(ghost);
    addChain(ghost);
    const overlay = new BoneOverlay(root);
    // The live chain contributes two diamonds (six vertices each); the ghost contributes none.
    expect(overlay.geometry.getAttribute("position").count).toBe(12);
    overlay.dispose();
  });
});

describe("penetration and ghost overlays", () => {
  it("builds a red clone per mesh and hides without the preview", () => {
    const root = new THREE.Group();
    const geometry = new THREE.BoxGeometry();
    const material = new THREE.MeshBasicMaterial();
    root.add(new THREE.Mesh(geometry, material));
    const overlay = new PenetrationOverlay();
    overlay.update(true, root, 1);
    expect(overlay.group.visible).toBe(true);
    expect(overlay.group.children).toHaveLength(2);
    const [stencil, red] = overlay.group.children as THREE.Mesh[];
    expect(stencil?.renderOrder).toBe(9);
    expect(red?.renderOrder).toBe(10);
    expect((stencil?.material as THREE.Material).colorWrite).toBe(false);
    expect((stencil?.material as THREE.Material).stencilWrite).toBe(true);
    expect((red?.material as THREE.Material).depthTest).toBe(false);
    expect((red?.material as THREE.Material).side).toBe(THREE.FrontSide);
    expect((red?.material as THREE.Material).stencilFunc).toBe(THREE.NotEqualStencilFunc);
    expect((red?.material as THREE.ShaderMaterial).uniforms.uDepthThreshold?.value).toBe(0);
    overlay.update(true, root, 1, 0.05);
    expect((red?.material as THREE.ShaderMaterial).uniforms.uDepthThreshold?.value).toBeCloseTo(0.05);
    overlay.update(false, root, 1);
    expect(overlay.group.visible).toBe(false);
    overlay.dispose();
    geometry.dispose();
    material.dispose();
  });

  it("clones the rig under the holder and hides when disabled", () => {
    const holder = new THREE.Group();
    const root = new THREE.Group();
    const geometry = new THREE.BoxGeometry();
    const material = new THREE.MeshBasicMaterial();
    root.add(new THREE.Mesh(geometry, material));
    const ghost = new OriginalAnimationGhost(holder);
    const clip = new THREE.AnimationClip("idle", 1, []);
    ghost.update(true, root, 1, [clip], "idle", true, 0);
    expect(holder.children).toHaveLength(1);
    expect(holder.children[0]?.visible).toBe(true);
    ghost.update(false, root, 1, [clip], "idle", true, 0);
    expect(holder.children[0]?.visible).toBe(false);
    ghost.dispose();
    expect(holder.children).toHaveLength(0);
    geometry.dispose();
    material.dispose();
  });
});
