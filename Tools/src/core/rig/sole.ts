import * as THREE from "three";
import type { Foot } from "../../types/common";
import type { BoneCatalog, FootSoleEstimate, RigMapping, SoleReport } from "../../types/rig";
import { BONE_SLOT_LABEL } from "../../types/rig";
import { t } from "../../i18n";

/** Inputs of a sole estimate. */
export interface SoleEstimateInput {
  bones: BoneCatalog;
  mapping: RigMapping;
  /** Meters per source unit applied to the scene. The scene is already normalized, so the
   * value only guards against callers that pass an unnormalized scene. */
  unitScale: number;
  /** Max vertices sampled per foot. */
  sampleCount: number;
}

/** Weight above which a skin influence counts as driving the foot. */
const INFLUENCE_THRESHOLD = 0.15;

const tempVertex = new THREE.Vector3();
const tempBonePosition = new THREE.Vector3();

function roundMeters(value: number): number {
  const rounded = Math.round(value * 1000) / 1000;
  return Object.is(rounded, -0) ? 0 : rounded;
}

function findBone(catalog: BoneCatalog, name: string | null): THREE.Bone | null {
  if (name === null) return null;
  return catalog.byName.get(name) ?? null;
}

/** Lowest bind-pose vertices influenced by any of the target bones, in world space. */
function findInfluencedVertices(
  catalog: BoneCatalog,
  targetNames: readonly string[],
  sampleCount: number,
): THREE.Vector3[] {
  const targets = new Set(targetNames);
  if (targets.size === 0) return [];
  const collected: { height: number; point: THREE.Vector3 }[] = [];
  for (const mesh of catalog.skinnedMeshes) {
    const geometry = mesh.geometry;
    const position = geometry.getAttribute("position");
    const skinIndex = geometry.getAttribute("skinIndex");
    const skinWeight = geometry.getAttribute("skinWeight");
    if (position === undefined || skinIndex === undefined || skinWeight === undefined) continue;
    const skeletonBones = mesh.skeleton.bones;
    if (skeletonBones.length === 0) continue;
    mesh.updateWorldMatrix(true, false);
    for (let vertex = 0; vertex < position.count; vertex += 1) {
      let influenced = false;
      for (let slot = 0; slot < 4; slot += 1) {
        if (skinWeight.getComponent(vertex, slot) <= INFLUENCE_THRESHOLD) continue;
        const bone = skeletonBones[skinIndex.getComponent(vertex, slot)];
        if (bone !== undefined && targets.has(bone.name)) {
          influenced = true;
          break;
        }
      }
      if (!influenced) continue;
      // In the bind pose a skinned vertex is simply its rest position in world space.
      tempVertex.fromBufferAttribute(position, vertex).applyMatrix4(mesh.matrixWorld);
      collected.push({ height: tempVertex.z, point: tempVertex.clone() });
    }
  }
  collected.sort((left, right) => left.height - right.height);
  return collected.slice(0, Math.max(1, Math.round(sampleCount))).map((entry) => entry.point);
}

/** Lowest height of any mesh owned by the scene that contains the reference bone. */
function lowestMeshHeight(referenceBone: THREE.Bone): number | null {
  let root: THREE.Object3D = referenceBone;
  while (root.parent !== null) root = root.parent;
  root.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(root);
  return box.isEmpty() ? null : box.min.z;
}

function estimateFoot(
  input: SoleEstimateInput,
  foot: Foot,
  scaleValid: boolean,
): FootSoleEstimate {
  const mapping = input.mapping;
  const footBone = findBone(input.bones, foot === "left" ? mapping.leftFoot.bone : mapping.rightFoot.bone);
  const toeBone = findBone(input.bones, foot === "left" ? mapping.leftToe.bone : mapping.rightToe.bone);
  const referenceBone = footBone ?? toeBone;
  const footLabel = BONE_SLOT_LABEL[foot === "left" ? "leftFoot" : "rightFoot"];
  if (referenceBone === null) {
    return {
      method: "bone-offset",
      offsetM: 0,
      pointCount: 0,
      referenceBone: null,
      bindLowestHeightM: null,
      note: t("rig-sole-missing-bone", { foot: footLabel }),
    };
  }
  referenceBone.updateWorldMatrix(true, false);
  referenceBone.getWorldPosition(tempBonePosition);
  const referenceHeight = tempBonePosition.z;
  const targetNames = [footBone?.name, toeBone?.name].filter(
    (name): name is string => name !== undefined && name.length > 0,
  );
  const vertices = findInfluencedVertices(input.bones, targetNames, input.sampleCount);
  if (vertices.length > 0 && scaleValid) {
    const lowest = vertices.reduce((minimum, point) => Math.min(minimum, point.z), Number.POSITIVE_INFINITY);
    return {
      method: "skinned-vertices",
      offsetM: roundMeters(lowest - referenceHeight),
      pointCount: vertices.length,
      referenceBone: referenceBone.name,
      bindLowestHeightM: roundMeters(lowest),
      note: t("rig-sole-skinned-note", {
        bones: targetNames.join(t("rig-sole-list-and")),
        count: vertices.length,
        height: lowest.toFixed(3),
        offset: roundMeters(lowest - referenceHeight).toFixed(3),
      }),
    };
  }
  const sceneLowest = lowestMeshHeight(referenceBone);
  const fallbackLowest = sceneLowest ?? referenceHeight;
  const offset = roundMeters(fallbackLowest - referenceHeight);
  const reason =
    vertices.length === 0
      ? t("rig-sole-fallback-no-vertices", {
          bones: targetNames.length > 0 ? targetNames.join(t("rig-sole-list-or")) : footLabel,
        })
      : t("rig-sole-fallback-invalid-scale");
  return {
    method: "bone-offset",
    offsetM: offset,
    pointCount: 0,
    referenceBone: referenceBone.name,
    bindLowestHeightM: null,
    note: t("rig-sole-fallback-note", { reason, offset: offset.toFixed(3) }),
  };
}

/**
 * Estimate the sole contact points from the skinned mesh vertices influenced by the foot and
 * toe bones. Falls back to the bone position plus a vertical offset when no skinned vertex
 * qualifies, and always says which method the estimate used.
 */
export function estimateSoles(input: SoleEstimateInput): SoleReport {
  const scaleValid = Number.isFinite(input.unitScale) && input.unitScale > 0;
  return {
    left: estimateFoot(input, "left", scaleValid),
    right: estimateFoot(input, "right", scaleValid),
  };
}
