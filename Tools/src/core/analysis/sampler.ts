/**
 * Private-clone animation sampler.
 *
 * The sampler clones the asset with SkeletonUtils, poses the clone from the clip on a private
 * AnimationMixer, and records root, COM, and sole positions. It never touches the live scene,
 * never disposes shared geometry or materials, and never reads the store.
 */

import * as THREE from "three";
import { clone as cloneSkeleton } from "three/examples/jsm/utils/SkeletonUtils.js";
import type { AnalyzeBoneNames } from "./api";
import type { UpAxis } from "../../types/asset";
import type { AnalysisProgress } from "../../types/analysis";
import { COM_WEIGHTS } from "../../types/analysis";
import type { Foot } from "../../types/common";
import { FEET } from "../../types/common";
import type { BoneSlot, SoleReport } from "../../types/rig";
import { BONE_SLOT_LABEL, BONE_SLOTS, REQUIRED_BONE_SLOTS } from "../../types/rig";
import { normalizeBoneName } from "../rig/autoMap";
import type { RawFootSamples, RawSampledClip } from "./postprocess";
import { MAX_SOLE_POINTS } from "./postprocess";
import { t } from "../../i18n";

/** Inputs of one sampling run. */
export interface SampleClipInput {
  /** Live asset root. It is cloned, never mutated. */
  root: THREE.Object3D;
  clip: THREE.AnimationClip;
  boneNames: AnalyzeBoneNames;
  sole: SoleReport;
  sampleRateHz: number;
  /** Source axis of the skeleton, used to pick its local forward axis for yaw. */
  sourceUpAxis: UpAxis;
  signal: AbortSignal;
  onProgress: (progress: AnalysisProgress) => void;
}

/** Entry of a skinned sole sample point. */
interface SkinnedSoleEntry {
  mesh: THREE.SkinnedMesh;
  vertexIndex: number;
  /** Vertex position in mesh local bind space. */
  local: THREE.Vector3;
}

/** One fixed bone point used by the fallback probes. */
interface BoneSolePoint {
  object: THREE.Object3D;
  offsetM: number;
}

/** One calibrated probe: a local point on a bone. */
interface ProbeAnchor {
  object: THREE.Object3D;
  local: THREE.Vector3;
}

type SoleSource =
  | { kind: "skinned"; entries: SkinnedSoleEntry[]; heelProbe: ProbeAnchor; toeProbe: ProbeAnchor; toeTipProbe: ProbeAnchor }
  | { kind: "bone"; points: BoneSolePoint[]; heelProbe: ProbeAnchor; toeProbe: ProbeAnchor; toeTipProbe: ProbeAnchor };

/** Skinned sole selection: supporting points plus the calibrated heel, forefoot, and toe-tip probes. */
interface SoleSelection {
  entries: SkinnedSoleEntry[];
  heelProbe: ProbeAnchor;
  toeProbe: ProbeAnchor;
  toeTipProbe: ProbeAnchor;
}

/** One bone with its nominal COM weight. Weights are renormalized per sample. */
interface ComBone {
  object: THREE.Object3D;
  weight: number;
}

/** Objects collected from the clone. */
interface CollectedObjects {
  objects: THREE.Object3D[];
  byName: Map<string, THREE.Object3D>;
  skinnedMeshes: THREE.SkinnedMesh[];
}

function abortError(): Error {
  const error = new Error(t("analysis-cancelled"));
  error.name = "AbortError";
  return error;
}

function throwIfAborted(signal: AbortSignal): void {
  if (signal.aborted) throw abortError();
}

function yieldToMainThread(): Promise<void> {
  return new Promise((resolve) => {
    setTimeout(resolve, 0);
  });
}

function collectObjects(root: THREE.Object3D): CollectedObjects {
  const objects: THREE.Object3D[] = [];
  const byName = new Map<string, THREE.Object3D>();
  const skinnedMeshes: THREE.SkinnedMesh[] = [];
  root.traverse((object) => {
    objects.push(object);
    if (object.name.length > 0 && !byName.has(object.name)) byName.set(object.name, object);
    if ((object as THREE.SkinnedMesh).isSkinnedMesh === true) skinnedMeshes.push(object as THREE.SkinnedMesh);
  });
  return { objects, byName, skinnedMeshes };
}

function resolveByName(byName: Map<string, THREE.Object3D>, name: string | null): THREE.Object3D | null {
  if (name === null || name.length === 0) return null;
  return byName.get(name) ?? null;
}

function findExact(objects: CollectedObjects, aliases: readonly string[]): THREE.Object3D | null {
  const byNormalized = new Map<string, THREE.Object3D>();
  for (const object of objects.objects) {
    if (object.name.length === 0) continue;
    const normalized = normalizeBoneName(object.name);
    if (!byNormalized.has(normalized)) byNormalized.set(normalized, object);
  }
  for (const alias of aliases) {
    const match = byNormalized.get(alias);
    if (match !== undefined) return match;
  }
  return null;
}

function sideOf(normalized: string): "left" | "right" | null {
  if (normalized.includes("left")) return "left";
  if (normalized.includes("right")) return "right";
  if (normalized.endsWith("l")) return "left";
  if (normalized.endsWith("r")) return "right";
  return null;
}

function findSideBone(
  objects: CollectedObjects,
  side: "left" | "right",
  aliases: readonly string[],
  partTokens: readonly string[],
  forbiddenTokens: readonly string[],
): THREE.Object3D | null {
  const byNormalized = new Map<string, THREE.Object3D>();
  for (const object of objects.objects) {
    if (object.name.length === 0) continue;
    const normalized = normalizeBoneName(object.name);
    if (!byNormalized.has(normalized)) byNormalized.set(normalized, object);
  }
  for (const alias of aliases) {
    const match = byNormalized.get(alias);
    if (match !== undefined) return match;
  }
  for (const [normalized, object] of byNormalized) {
    if (sideOf(normalized) !== side) continue;
    if (!partTokens.some((token) => normalized.includes(token))) continue;
    if (forbiddenTokens.some((token) => normalized.includes(token))) continue;
    return object;
  }
  return null;
}

const LEFT_ARM_ALIASES = [
  "leftupperarm",
  "upperarmleft",
  "upperarml",
  "lupperarm",
  "leftarm",
  "armleft",
  "arml",
];
const RIGHT_ARM_ALIASES = [
  "rightupperarm",
  "upperarmright",
  "upperarmr",
  "rupperarm",
  "rightarm",
  "armright",
  "armr",
];
const LEFT_THIGH_ALIASES = [
  "leftupleg",
  "leftupperleg",
  "leftthigh",
  "uplegleft",
  "upperlegleft",
  "thighleft",
  "uplegl",
  "thighl",
];
const RIGHT_THIGH_ALIASES = [
  "rightupleg",
  "rightupperleg",
  "rightthigh",
  "uplegright",
  "upperlegright",
  "thighright",
  "uplegr",
  "thighr",
];
const LEFT_CALF_ALIASES = [
  "leftlowerleg",
  "leftcalf",
  "leftshin",
  "lowerlegleft",
  "calfleft",
  "shinleft",
  "lowerlegl",
  "calfl",
  "shinl",
];
const RIGHT_CALF_ALIASES = [
  "rightlowerleg",
  "rightcalf",
  "rightshin",
  "lowerlegright",
  "calfright",
  "shinright",
  "lowerlegr",
  "calfr",
  "shinr",
];

/**
 * Resolve the fixed-weight COM model against the clone.
 * Missing groups are dropped; the remaining weights are renormalized per sample.
 */
function resolveComBones(
  objects: CollectedObjects,
  root: THREE.Object3D,
  hips: THREE.Object3D | null,
  feet: Record<Foot, THREE.Object3D>,
): ComBone[] {
  const bones: ComBone[] = [];
  const hipsObject = hips ?? root;
  bones.push({ object: hipsObject, weight: COM_WEIGHTS.hips });
  const spine = findExact(objects, ["spine", "chest", "upperchest", "spine1", "spine2", "torso"]);
  if (spine !== null) bones.push({ object: spine, weight: COM_WEIGHTS.spine });
  const head = findExact(objects, ["head", "neck"]);
  if (head !== null) bones.push({ object: head, weight: COM_WEIGHTS.head });
  const armWeight = COM_WEIGHTS.arms / 2;
  const armLeft = findSideBone(objects, "left", LEFT_ARM_ALIASES, ["arm"], ["forearm", "lowerarm", "hand"]);
  if (armLeft !== null) bones.push({ object: armLeft, weight: armWeight });
  const armRight = findSideBone(objects, "right", RIGHT_ARM_ALIASES, ["arm"], ["forearm", "lowerarm", "hand"]);
  if (armRight !== null) bones.push({ object: armRight, weight: armWeight });
  const thighWeight = COM_WEIGHTS.thighs / 2;
  const thighLeft = findSideBone(objects, "left", LEFT_THIGH_ALIASES, ["thigh", "upleg", "upperleg"], ["lower", "calf", "shin", "foot", "toe"]);
  if (thighLeft !== null) bones.push({ object: thighLeft, weight: thighWeight });
  const thighRight = findSideBone(objects, "right", RIGHT_THIGH_ALIASES, ["thigh", "upleg", "upperleg"], ["lower", "calf", "shin", "foot", "toe"]);
  if (thighRight !== null) bones.push({ object: thighRight, weight: thighWeight });
  const calfWeight = COM_WEIGHTS.calves / 2;
  const calfLeft = findSideBone(objects, "left", LEFT_CALF_ALIASES, ["calf", "shin", "lowerleg"], ["upper", "thigh", "foot", "toe"]);
  if (calfLeft !== null) bones.push({ object: calfLeft, weight: calfWeight });
  const calfRight = findSideBone(objects, "right", RIGHT_CALF_ALIASES, ["calf", "shin", "lowerleg"], ["upper", "thigh", "foot", "toe"]);
  if (calfRight !== null) bones.push({ object: calfRight, weight: calfWeight });
  const feetWeight = COM_WEIGHTS.feet / 2;
  for (const foot of FEET) bones.push({ object: feet[foot], weight: feetWeight });
  return bones;
}

/** True when the object belongs to the skeleton bone list. */
function asBone(object: THREE.Object3D | null): THREE.Bone | null {
  if (object === null) return null;
  return (object as THREE.Bone).isBone === true ? (object as THREE.Bone) : null;
}

/** Indices of the target bones inside one skeleton. */
function targetBoneIndices(skeleton: THREE.Skeleton, targets: ReadonlySet<THREE.Bone>): Set<number> {
  const indices = new Set<number>();
  for (let index = 0; index < skeleton.bones.length; index += 1) {
    const bone = skeleton.bones[index];
    if (bone !== undefined && targets.has(bone)) indices.add(index);
  }
  return indices;
}

function vertexBoneInfluence(
  skinIndex: THREE.BufferAttribute | THREE.InterleavedBufferAttribute,
  skinWeight: THREE.BufferAttribute | THREE.InterleavedBufferAttribute,
  vertex: number,
  indices: ReadonlySet<number>,
): boolean {
  const components = [skinIndex.getX(vertex), skinIndex.getY(vertex), skinIndex.getZ(vertex), skinIndex.getW(vertex)];
  const weights = [skinWeight.getX(vertex), skinWeight.getY(vertex), skinWeight.getZ(vertex), skinWeight.getW(vertex)];
  for (let slot = 0; slot < 4; slot += 1) {
    const weight = weights[slot] ?? 0;
    if (weight <= 1e-4) continue;
    const boneIndex = components[slot] ?? -1;
    if (indices.has(boneIndex)) return true;
  }
  return false;
}

interface SoleCandidate {
  meshIndex: number;
  entry: SkinnedSoleEntry;
  /** Bind-pose world position, cached for the probe split. */
  worldX: number;
  worldY: number;
  /** Bind-pose world height above the ground plane. */
  height: number;
  /** Position along the foot's forward axis, relative to the foot bone. */
  forward: number;
}

/** Vertices within this vertical band above the bind-pose sole belong to the sole surface. */
const SOLE_BAND_M = 0.015;

/**
 * Select the heel and toe probes and the supporting sole points.
 *
 * The heel probe is the lowest bind-pose vertex behind the foot's mid-line; the toe probe is the
 * lowest vertex in front of it. Both use the foot-to-toe direction when a toe bone exists. The
 * remaining lowest vertices fill the support/slip set. If one half has no vertices, the overall
 * lowest vertex backs it up so the caller always gets up to two probes.
 *
 * Vertices driven by the opposite foot or toe bone are never candidates. Both soles sit on the
 * same bind-pose ground band and are close together, so without this exclusion the proximity
 * fallback would borrow the other foot's sole vertices and every per-foot height would become the
 * lower of the two feet.
 */
function selectSkinnedSoleEntries(
  objects: CollectedObjects,
  footObject: THREE.Object3D,
  toeObject: THREE.Object3D | null,
  otherFootObject: THREE.Object3D | null,
  otherToeObject: THREE.Object3D | null,
  limit: number,
): SoleSelection {
  const targets = new Set<THREE.Bone>();
  const footBone = asBone(footObject);
  if (footBone !== null) targets.add(footBone);
  const toeBone = asBone(toeObject);
  if (toeBone !== null) targets.add(toeBone);
  const otherTargets = new Set<THREE.Bone>();
  for (const other of [asBone(otherFootObject), asBone(otherToeObject)]) {
    if (other !== null && !targets.has(other)) otherTargets.add(other);
  }
  const fallbackAnchor = { object: footObject, local: new THREE.Vector3() };
  if (targets.size === 0) return { entries: [], heelProbe: fallbackAnchor, toeProbe: fallbackAnchor, toeTipProbe: fallbackAnchor };
  const footPosition = footObject.getWorldPosition(new THREE.Vector3());
  const toePosition = toeObject === null ? null : toeObject.getWorldPosition(new THREE.Vector3());
  const segmentX = toePosition === null ? footPosition.x : toePosition.x;
  const segmentY = toePosition === null ? footPosition.y : toePosition.y;
  const segmentDx = segmentX - footPosition.x;
  const segmentDy = segmentY - footPosition.y;
  const segmentLengthSq = segmentDx * segmentDx + segmentDy * segmentDy;
  const candidates: SoleCandidate[] = [];
  const world = new THREE.Vector3();
  for (let meshIndex = 0; meshIndex < objects.skinnedMeshes.length; meshIndex += 1) {
    const mesh = objects.skinnedMeshes[meshIndex] as THREE.SkinnedMesh;
    const skeleton = mesh.skeleton;
    if (skeleton === undefined) continue;
    const indices = targetBoneIndices(skeleton, targets);
    const otherIndices = otherTargets.size > 0 ? targetBoneIndices(skeleton, otherTargets) : new Set<number>();
    const geometry = mesh.geometry;
    const position = geometry.getAttribute("position");
    const skinIndex = geometry.getAttribute("skinIndex");
    const skinWeight = geometry.getAttribute("skinWeight");
    if (position === undefined || skinIndex === undefined || skinWeight === undefined) continue;
    for (let vertex = 0; vertex < position.count; vertex += 1) {
      if (otherIndices.size > 0 && vertexBoneInfluence(skinIndex, skinWeight, vertex, otherIndices)) continue;
      const influenced = indices.size > 0 && vertexBoneInfluence(skinIndex, skinWeight, vertex, indices);
      const local = new THREE.Vector3(position.getX(vertex), position.getY(vertex), position.getZ(vertex));
      world.copy(local);
      mesh.applyBoneTransform(vertex, world);
      world.applyMatrix4(mesh.matrixWorld);
      if (!influenced) {
        // Heel and toe-tip vertices can be weighted to a neighbouring bone. Accept any vertex
        // close to the foot-toe segment so the calibrated probes reach the visible sole.
        const t = segmentLengthSq > 1e-12
          ? Math.max(0, Math.min(1, ((world.x - footPosition.x) * segmentDx + (world.y - footPosition.y) * segmentDy) / segmentLengthSq))
          : 0;
        const px = footPosition.x + t * segmentDx;
        const py = footPosition.y + t * segmentDy;
        if (Math.hypot(world.x - px, world.y - py) > 0.16) continue;
      }
      candidates.push({
        meshIndex,
        entry: { mesh, vertexIndex: vertex, local },
        worldX: world.x,
        worldY: world.y,
        height: world.z,
        forward: 0,
      });
    }
  }
  if (candidates.length === 0) return { entries: [], heelProbe: fallbackAnchor, toeProbe: fallbackAnchor, toeTipProbe: fallbackAnchor };
  // Ignore the upper foot and ankle: only vertices in the bottom band of the bind-pose foot are
  // sole candidates. Otherwise an ankle vertex can rotate below the visible sole during swing and
  // create a false ground contact.
  let lowestBind = Number.POSITIVE_INFINITY;
  for (const candidate of candidates) {
    if (candidate.height < lowestBind) lowestBind = candidate.height;
  }
  const soleCandidates = candidates.filter((candidate) => candidate.height <= lowestBind + SOLE_BAND_M);
  if (soleCandidates.length === 0) return { entries: [], heelProbe: fallbackAnchor, toeProbe: fallbackAnchor, toeTipProbe: fallbackAnchor };

  // Forward axis from the foot bone to the toe bone. A missing toe falls back to the longer
  // horizontal spread of the sole candidates, which still separates heel from toe.
  const forward = new THREE.Vector3();
  if (toePosition !== null) forward.copy(toePosition).sub(footPosition);
  forward.z = 0;
  if (forward.lengthSq() < 1e-8) {
    let minX = Number.POSITIVE_INFINITY;
    let maxX = Number.NEGATIVE_INFINITY;
    let minY = Number.POSITIVE_INFINITY;
    let maxY = Number.NEGATIVE_INFINITY;
    for (const candidate of soleCandidates) {
      minX = Math.min(minX, candidate.worldX);
      maxX = Math.max(maxX, candidate.worldX);
      minY = Math.min(minY, candidate.worldY);
      maxY = Math.max(maxY, candidate.worldY);
    }
    forward.set(maxX - minX >= maxY - minY ? 1 : 0, maxX - minX >= maxY - minY ? 0 : 1, 0);
  }
  forward.normalize();

  for (const candidate of soleCandidates) {
    candidate.forward =
      (candidate.worldX - footPosition.x) * forward.x +
      (candidate.worldY - footPosition.y) * forward.y;
  }
  const byHeight = (a: SoleCandidate, b: SoleCandidate): number =>
    a.height === b.height
      ? a.meshIndex === b.meshIndex
        ? a.entry.vertexIndex - b.entry.vertexIndex
        : a.meshIndex - b.meshIndex
      : a.height - b.height;
  const split =
    toePosition !== null
      ? toePosition.clone().sub(footPosition).dot(forward) / 2
      : (Math.min(...soleCandidates.map((candidate) => candidate.forward)) +
          Math.max(...soleCandidates.map((candidate) => candidate.forward))) /
        2;
  const rear = soleCandidates.filter((candidate) => candidate.forward <= split).sort(byHeight);
  const front = soleCandidates.filter((candidate) => candidate.forward > split).sort(byHeight);
  const maxPoints = Math.max(1, limit);
  const entries: SkinnedSoleEntry[] = [];
  const seen = new Set<string>();
  const addEntry = (candidate: SoleCandidate | null): void => {
    if (candidate === null || entries.length >= maxPoints) return;
    const key = candidate.meshIndex + ":" + String(candidate.entry.vertexIndex);
    if (seen.has(key)) return;
    seen.add(key);
    entries.push(candidate.entry);
  };
  addEntry(rear[0] ?? front[0] ?? null);
  addEntry(front[0] ?? rear[0] ?? null);
  for (const candidate of [...soleCandidates].sort(byHeight)) addEntry(candidate);

  // Calibrate two local 3D probes once, in bind pose:
  // - heel: the lowest rear sole vertex, expressed in the foot bone's local space;
  // - toe:  the lowest front sole vertex, expressed in the toe bone's local space.
  // Storing 3D local points keeps the heel behind the ankle and follows foot pitch/roll.
  const heelCandidate = rear[0] ?? soleCandidates[0] as SoleCandidate;
  const toeCandidate = front[0] ?? (soleCandidates[0] as SoleCandidate);
  // The toe tip is the forward-most 2 cm of the sole, keeping the lowest vertex of that slab.
  // It is a fallback for the last part of toe-off, where the ball probe has already lifted.
  const maxForward = Math.max(...soleCandidates.map((candidate) => candidate.forward));
  const tipBand = soleCandidates
    .filter((candidate) => candidate.forward >= maxForward - 0.02)
    .sort(byHeight);
  const tipCandidate = tipBand[0] ?? toeCandidate;
  const heelWorld = new THREE.Vector3(heelCandidate.worldX, heelCandidate.worldY, heelCandidate.height);
  const toeWorld = new THREE.Vector3(toeCandidate.worldX, toeCandidate.worldY, toeCandidate.height);
  const tipWorld = new THREE.Vector3(tipCandidate.worldX, tipCandidate.worldY, tipCandidate.height);
  const heelObject = footObject;
  const toeAnchorObject = toeObject ?? footObject;
  const heelProbe: ProbeAnchor = { object: heelObject, local: heelObject.worldToLocal(heelWorld) };
  const toeProbe: ProbeAnchor = { object: toeAnchorObject, local: toeAnchorObject.worldToLocal(toeWorld) };
  const toeTipProbe: ProbeAnchor = { object: toeAnchorObject, local: toeAnchorObject.worldToLocal(tipWorld) };
  return { entries, heelProbe, toeProbe, toeTipProbe };
}

/** Build the sole source for one foot, falling back to the bone offset when needed. */
function resolveSoleSource(
  foot: Foot,
  objects: CollectedObjects,
  sole: SoleReport,
  boneObjects: Record<Foot, THREE.Object3D>,
  toeObjects: Record<Foot, THREE.Object3D | null>,
): { source: SoleSource; method: "skinned-vertices" | "bone-offset"; pointCount: number; offsetM: number; bindLowestHeightM: number | null; note: string } {
  const estimate = sole[foot];
  const label = BONE_SLOT_LABEL[foot === "left" ? "leftFoot" : "rightFoot"];
  const requestedPoints = Number.isFinite(estimate.pointCount) ? Math.floor(estimate.pointCount) : 0;
  if (estimate.method === "skinned-vertices" && requestedPoints > 0) {
    const limit = Math.min(MAX_SOLE_POINTS, Math.max(1, requestedPoints));
    const other: Foot = foot === "left" ? "right" : "left";
    const selection = selectSkinnedSoleEntries(
      objects,
      boneObjects[foot],
      toeObjects[foot],
      boneObjects[other],
      toeObjects[other],
      limit,
    );
    const entries = selection.entries;
    if (entries.length > 0) {
      let lowest = Number.POSITIVE_INFINITY;
      for (const entry of entries) {
        const world = entry.local.clone();
        entry.mesh.applyBoneTransform(entry.vertexIndex, world);
        world.applyMatrix4(entry.mesh.matrixWorld);
        if (world.z < lowest) lowest = world.z;
      }
      const describeProbe = (anchor: ProbeAnchor): string =>
        anchor.object.name + " (" + anchor.local.x.toFixed(3) + ", " +
        anchor.local.y.toFixed(3) + ", " + anchor.local.z.toFixed(3) + " m)";
      return {
        source: {
          kind: "skinned",
          entries,
          heelProbe: selection.heelProbe,
          toeProbe: selection.toeProbe,
          toeTipProbe: selection.toeTipProbe,
        },
        method: "skinned-vertices",
        pointCount: entries.length,
        offsetM: 0,
        bindLowestHeightM: Number.isFinite(lowest) ? lowest : null,
        note: t("analysis-sample-sole-skinned-note", {
          heel: describeProbe(selection.heelProbe),
          toe: describeProbe(selection.toeProbe),
        }),
      };
    }
  }
  const reference = resolveByName(objects.byName, estimate.referenceBone) ?? boneObjects[foot];
  const toe = toeObjects[foot] ?? reference;
  const offsetM = Number.isFinite(estimate.offsetM) ? estimate.offsetM : 0;
  const verticalLocal = (object: THREE.Object3D): THREE.Vector3 => {
    // Express the studio-vertical offset in the bone local space used by the probe anchor.
    const world = object.getWorldPosition(new THREE.Vector3());
    world.z += offsetM;
    return object.worldToLocal(world);
  };
  const fallbackReason =
    estimate.method === "skinned-vertices"
      ? t("analysis-sample-sole-fallback-no-vertices")
      : t("analysis-sample-sole-fallback-used");
  return {
    source: {
      kind: "bone",
      points: [{ object: reference, offsetM }, { object: toe, offsetM }],
      heelProbe: { object: reference, local: verticalLocal(reference) },
      toeProbe: { object: toe, local: verticalLocal(toe) },
      toeTipProbe: { object: toe, local: verticalLocal(toe) },
    },
    method: "bone-offset",
    pointCount: 2,
    offsetM,
    bindLowestHeightM: null,
    note: t("analysis-sample-sole-fallback-note", {
      label,
      reason: fallbackReason,
      heel: reference.name,
      toe: toe.name,
      offset: offsetM.toFixed(3),
    }),
  };
}

/**
 * Sample the clip on a private clone between 0 and the clip duration.
 * Yields to the main thread every few milliseconds and honors the abort signal.
 */
export async function sampleClip(input: SampleClipInput): Promise<RawSampledClip> {
  const duration = input.clip.duration;
  if (!(duration > 0)) throw new Error(t("analysis-clip-zero-duration"));
  throwIfAborted(input.signal);
  input.onProgress({ phase: "preparing", ratio: 0.02, message: t("analysis-sample-progress-clone") });

  const clone = cloneSkeleton(input.root);
  const objects = collectObjects(clone);
  const byName = objects.byName;
  const boneObjects: Record<BoneSlot, THREE.Object3D | null> = {
    root: resolveByName(byName, input.boneNames.root),
    hips: resolveByName(byName, input.boneNames.hips),
    leftFoot: resolveByName(byName, input.boneNames.leftFoot),
    rightFoot: resolveByName(byName, input.boneNames.rightFoot),
    leftToe: resolveByName(byName, input.boneNames.leftToe),
    rightToe: resolveByName(byName, input.boneNames.rightToe),
  };
  const missingBones: BoneSlot[] = [];
  for (const slot of BONE_SLOTS) {
    const requested = input.boneNames[slot];
    if (requested === null || boneObjects[slot] === null) missingBones.push(slot);
  }
  const missingRequired = missingBones.filter((slot) => REQUIRED_BONE_SLOTS.includes(slot));
  if (missingRequired.length > 0) {
    throw new Error(
      t("analysis-sample-missing-required", {
        bones: missingRequired.map((slot) => BONE_SLOT_LABEL[slot]).join(t("analysis-list-separator")),
      }),
    );
  }
  const rootObject = boneObjects.root as THREE.Object3D;
  const feetObjects: Record<Foot, THREE.Object3D> = {
    left: boneObjects.leftFoot as THREE.Object3D,
    right: boneObjects.rightFoot as THREE.Object3D,
  };
  const toeObjects: Record<Foot, THREE.Object3D | null> = {
    left: boneObjects.leftToe,
    right: boneObjects.rightToe,
  };

  // Bind-pose selection: reset every skeleton, then evaluate the influenced vertices once.
  for (const mesh of objects.skinnedMeshes) mesh.skeleton?.pose();
  clone.updateMatrixWorld(true);
  throwIfAborted(input.signal);
  input.onProgress({ phase: "preparing", ratio: 0.04, message: t("analysis-sample-progress-probes") });

  const soleSources: Record<Foot, ReturnType<typeof resolveSoleSource>> = {
    left: resolveSoleSource("left", objects, input.sole, feetObjects, toeObjects),
    right: resolveSoleSource("right", objects, input.sole, feetObjects, toeObjects),
  };
  const comBones = resolveComBones(objects, rootObject, boneObjects.hips, feetObjects);

  const keyTimes = new Float32Array(
    [...new Set(
      input.clip.tracks.flatMap((track) => {
        const values: number[] = [];
        for (let index = 0; index < track.times.length; index += 1) {
          const time = track.times[index];
          if (time === undefined || !Number.isFinite(time) || time < 0 || time > duration + 1e-6) continue;
          values.push(Math.round(time * 1e6) / 1e6);
        }
        return values;
      }),
    )].sort((left, right) => left - right),
  );

  const rate = Number.isFinite(input.sampleRateHz) && input.sampleRateHz > 0 ? input.sampleRateHz : 120;
  const sampleCount = Math.max(2, Math.round(duration * rate) + 1);
  const effectiveSampleRateHz = (sampleCount - 1) / duration;
  const times = new Float32Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) times[index] = index / effectiveSampleRateHz;

  const rootPosition = new Float32Array(sampleCount * 3);
  const rootYaw = new Float32Array(sampleCount);
  const hipsPosition = new Float32Array(sampleCount * 3);
  const comPosition = new Float32Array(sampleCount * 3);
  const solePoints: Record<Foot, Float32Array> = {
    left: new Float32Array(sampleCount * soleSources.left.pointCount * 3),
    right: new Float32Array(sampleCount * soleSources.right.pointCount * 3),
  };
  const heelProbe: Record<Foot, Float32Array> = {
    left: new Float32Array(sampleCount * 3),
    right: new Float32Array(sampleCount * 3),
  };
  const toeProbe: Record<Foot, Float32Array> = {
    left: new Float32Array(sampleCount * 3),
    right: new Float32Array(sampleCount * 3),
  };
  const toeTipProbe: Record<Foot, Float32Array> = {
    left: new Float32Array(sampleCount * 3),
    right: new Float32Array(sampleCount * 3),
  };
  const toePosition: Record<Foot, Float32Array | null> = {
    left: toeObjects.left === null ? null : new Float32Array(sampleCount * 3),
    right: toeObjects.right === null ? null : new Float32Array(sampleCount * 3),
  };

  const mixer = new THREE.AnimationMixer(clone);
  const temp = new THREE.Vector3();
  const tempQuaternion = new THREE.Quaternion();
  const forward = new THREE.Vector3();
  // glTF skeleton spaces point forward along +Z; Z-up source skeletons use +X.
  const localForward = input.sourceUpAxis === "Z"
    ? new THREE.Vector3(1, 0, 0)
    : new THREE.Vector3(0, 0, 1);
  const chunkBudgetMs = 8;
  let chunkStart = performance.now();
  try {
    const action = mixer.clipAction(input.clip);
    action.setLoop(THREE.LoopOnce, 1);
    action.clampWhenFinished = true;
    action.enabled = true;
    action.setEffectiveWeight(1);
    action.play();
    mixer.setTime(0);
    clone.updateMatrixWorld(true);
    input.onProgress({ phase: "sampling", ratio: 0.05, message: t("analysis-sample-progress-sample", { index: 1, count: sampleCount }) });

    for (let index = 0; index < sampleCount; index += 1) {
      throwIfAborted(input.signal);
      mixer.setTime(times[index] ?? 0);
      clone.updateMatrixWorld(true);

      rootObject.getWorldPosition(temp);
      rootPosition[index * 3] = temp.x;
      rootPosition[index * 3 + 1] = temp.y;
      rootPosition[index * 3 + 2] = temp.z;
      const hipsObject = boneObjects.hips ?? rootObject;
      const hipsWorld = hipsObject.matrixWorld.elements;
      hipsPosition[index * 3] = hipsWorld[12] ?? 0;
      hipsPosition[index * 3 + 1] = hipsWorld[13] ?? 0;
      hipsPosition[index * 3 + 2] = hipsWorld[14] ?? 0;
      rootObject.getWorldQuaternion(tempQuaternion);
      forward.copy(localForward).applyQuaternion(tempQuaternion);
      rootYaw[index] = Math.atan2(forward.y, forward.x);

      let comX = 0;
      let comY = 0;
      let comZ = 0;
      let totalWeight = 0;
      for (const bone of comBones) {
        bone.object.getWorldPosition(temp);
        comX += temp.x * bone.weight;
        comY += temp.y * bone.weight;
        comZ += temp.z * bone.weight;
        totalWeight += bone.weight;
      }
      if (totalWeight > 0) {
        comPosition[index * 3] = comX / totalWeight;
        comPosition[index * 3 + 1] = comY / totalWeight;
        comPosition[index * 3 + 2] = comZ / totalWeight;
      } else {
        comPosition[index * 3] = rootPosition[index * 3] ?? 0;
        comPosition[index * 3 + 1] = rootPosition[index * 3 + 1] ?? 0;
        comPosition[index * 3 + 2] = rootPosition[index * 3 + 2] ?? 0;
      }

      for (const foot of FEET) {
        const source = soleSources[foot].source;
        const target = solePoints[foot];
        if (source.kind === "skinned") {
          const pointCount = soleSources[foot].pointCount;
          for (let point = 0; point < pointCount; point += 1) {
            const entry = source.entries[point] as SkinnedSoleEntry;
            temp.copy(entry.local);
            entry.mesh.applyBoneTransform(entry.vertexIndex, temp);
            temp.applyMatrix4(entry.mesh.matrixWorld);
            const base = (index * pointCount + point) * 3;
            target[base] = temp.x;
            target[base + 1] = temp.y;
            target[base + 2] = temp.z;
          }
        } else {
          const pointCount = soleSources[foot].pointCount;
          for (let point = 0; point < pointCount; point += 1) {
            const sourcePoint = source.points[point] as BoneSolePoint;
            sourcePoint.object.getWorldPosition(temp);
            const base = (index * pointCount + point) * 3;
            target[base] = temp.x;
            target[base + 1] = temp.y;
            target[base + 2] = temp.z + sourcePoint.offsetM;
          }
        }

        // Probes: two calibrated local points transformed by their bones. This is the whole
        // per-frame probe cost regardless of mesh complexity.
        temp.copy(source.heelProbe.local);
        source.heelProbe.object.localToWorld(temp);
        const heelBase = index * 3;
        heelProbe[foot][heelBase] = temp.x;
        heelProbe[foot][heelBase + 1] = temp.y;
        heelProbe[foot][heelBase + 2] = temp.z;
        temp.copy(source.toeProbe.local);
        source.toeProbe.object.localToWorld(temp);
        toeProbe[foot][heelBase] = temp.x;
        toeProbe[foot][heelBase + 1] = temp.y;
        toeProbe[foot][heelBase + 2] = temp.z;
        temp.copy(source.toeTipProbe.local);
        source.toeTipProbe.object.localToWorld(temp);
        toeTipProbe[foot][heelBase] = temp.x;
        toeTipProbe[foot][heelBase + 1] = temp.y;
        toeTipProbe[foot][heelBase + 2] = temp.z;

        const toe = toeObjects[foot];
        const toeTarget = toePosition[foot];
        if (toe !== null && toeTarget !== null) {
          toe.getWorldPosition(temp);
          toeTarget[index * 3] = temp.x;
          toeTarget[index * 3 + 1] = temp.y;
          toeTarget[index * 3 + 2] = temp.z;
        }
      }

      if (performance.now() - chunkStart >= chunkBudgetMs) {
        input.onProgress({
          phase: "sampling",
          ratio: 0.05 + 0.7 * ((index + 1) / sampleCount),
          message: t("analysis-sample-progress-sample", { index: index + 1, count: sampleCount }),
        });
        await yieldToMainThread();
        throwIfAborted(input.signal);
        chunkStart = performance.now();
      }
    }
    input.onProgress({ phase: "sampling", ratio: 0.75, message: t("analysis-sample-progress-done", { count: sampleCount }) });
  } finally {
    // The clone shares geometry and materials with the live asset, so only the mixer is released.
    mixer.stopAllAction();
    mixer.uncacheRoot(clone);
  }

  const feet: Record<Foot, RawFootSamples> = {
    left: {
      solePoints: solePoints.left,
      pointCount: soleSources.left.pointCount,
      heelProbe: heelProbe.left,
      toeProbe: toeProbe.left,
      toeTipProbe: toeTipProbe.left,
      toePosition: toePosition.left,
    },
    right: {
      solePoints: solePoints.right,
      pointCount: soleSources.right.pointCount,
      heelProbe: heelProbe.right,
      toeProbe: toeProbe.right,
      toeTipProbe: toeTipProbe.right,
      toePosition: toePosition.right,
    },
  };

  return {
    durationS: duration,
    requestedSampleRateHz: rate,
    effectiveSampleRateHz,
    sampleCount,
    times,
    rootPosition,
    rootYaw,
    hipsPosition,
    comPosition,
    feet,
    soleMethod: { left: soleSources.left.method, right: soleSources.right.method },
    solePointCount: { left: soleSources.left.pointCount, right: soleSources.right.pointCount },
    soleOffsetM: { left: soleSources.left.offsetM, right: soleSources.right.offsetM },
    bindLowestHeightM: { left: soleSources.left.bindLowestHeightM, right: soleSources.right.bindLowestHeightM },
    soleNote: { left: soleSources.left.note, right: soleSources.right.note },
    missingBones,
    hipsAvailable: boneObjects.hips !== null,
    comBoneCount: comBones.length,
    keyTimes,
  };
}