import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { autoMapRig, missingSlots, normalizeBoneName } from "../core/rig/autoMap";
import type { BoneCatalog } from "../types/rig";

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
