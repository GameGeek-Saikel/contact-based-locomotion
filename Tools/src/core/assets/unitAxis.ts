import * as THREE from "three";
import type { AssetFormat, UpAxis } from "../../types/asset";
import type { Vec3 } from "../../types/common";
import { studioRotationFromYUp } from "../world/frame";
import { t } from "../../i18n";

/** Axis of the source file and the unit scale detected for it. */
export interface UnitAxisDetection {
  sourceUpAxis: UpAxis;
  /** Meters per source unit that detection infers. */
  detectedUnitScale: number;
  axisSource: "declared" | "loader-rotation" | "dimension-heuristic" | "format-default";
  unitSource: "declared" | "dimension-heuristic" | "format-default";
  /** Chinese evidence for the log tab. Empty when the format implies the answer. */
  note: string;
}

/** Inputs of the axis and unit detection. */
export interface UnitAxisInput {
  format: AssetFormat;
  /** Freshly parsed scene, before normalization. */
  scene: THREE.Object3D;
  /** Up axis parsed from file metadata, or null when the container does not store one. */
  declaredUpAxis: UpAxis | null;
  /** Meters per unit parsed from file metadata, or null when unknown. */
  declaredUnitScale: number | null;
  /** True when FBXLoader rotated a declared Z-up asset before the studio normalized it. */
  loaderRotatedZUp: boolean;
}

/** Axis-aligned bounding box in normalized world space. */
export interface AssetBounds {
  min: Vec3;
  max: Vec3;
  size: Vec3;
  center: Vec3;
}

/** A scene that has been moved into the studio frame: Z-up, meters, on the ground. */
export interface NormalizedScene {
  /** Wrapper group owned by the loader. It carries the normalization transform. */
  root: THREE.Group;
  sourceUpAxis: UpAxis;
  /** Meters per source unit actually applied to the wrapper scale. */
  appliedUnitScale: number;
  bounds: AssetBounds;
}

const tempVector = new THREE.Vector3();

function toVec3(vector: THREE.Vector3): Vec3 {
  return [vector.x, vector.y, vector.z];
}

/** Convert a three.js box into the serializable bounds shape. */
export function toBounds(box: THREE.Box3): AssetBounds {
  const size = box.getSize(new THREE.Vector3());
  const center = box.getCenter(new THREE.Vector3());
  return { min: toVec3(box.min), max: toVec3(box.max), size: toVec3(size), center: toVec3(center) };
}

/**
 * Measure a scene in world space. Bone positions are folded in so a skeleton-only asset,
 * such as a rigid animation test file, still has usable bounds.
 */
export function measureBox(root: THREE.Object3D): THREE.Box3 {
  root.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(root);
  root.traverse((object) => {
    if ((object as THREE.Bone).isBone === true) box.expandByPoint(object.getWorldPosition(tempVector));
  });
  return box;
}

/**
 * Put a normalized root back on the ground after its own transform changed, and return its new
 * bounds in parent space.
 *
 * The box ignores bone poses, so a playing clip never bobs the model. The current position is
 * subtracted before the new vertical offset is written, which keeps the call idempotent.
 */
export function regroundRoot(root: THREE.Object3D): AssetBounds {
  const parentOffset = new THREE.Vector3();
  if (root.parent !== null) {
    root.parent.updateWorldMatrix(true, false);
    root.parent.getWorldPosition(parentOffset);
  }
  root.updateMatrixWorld(true);
  const before = new THREE.Box3().setFromObject(root).translate(parentOffset.clone().negate());
  const currentZ = root.position.z;
  root.position.z = Number.isFinite(before.min.z) ? currentZ - before.min.z : 0;
  root.updateMatrixWorld(true);
  const after = new THREE.Box3().setFromObject(root).translate(parentOffset.clone().negate());
  return toBounds(after);
}

/**
 * Detect the source up axis and unit scale. Declared metadata wins; a bob dimension heuristic
 * covers binary FBX files that three.js does not expose. A standing character has its lowest
 * point on the origin plane of its up axis, so that replaces the bound-matching test.
 */
export function detectUnitAndAxis(input: UnitAxisInput): UnitAxisDetection {
  const box = measureBox(input.scene);
  const empty = box.isEmpty();
  const size = box.getSize(new THREE.Vector3());
  const min = box.min;
  const notes: string[] = [];
  let sourceUpAxis: UpAxis;
  let axisSource: UnitAxisDetection["axisSource"];
  if (input.declaredUpAxis !== null) {
    sourceUpAxis = input.declaredUpAxis;
    axisSource = "declared";
  } else if (input.loaderRotatedZUp) {
    sourceUpAxis = "Z";
    axisSource = "loader-rotation";
  } else if (!empty) {
    const yGrounded = Math.abs(min.y) <= Math.max(0.05 * size.y, 1e-6);
    const zGrounded = Math.abs(min.z) <= Math.max(0.05 * size.z, 1e-6);
    if (zGrounded && !yGrounded) {
      sourceUpAxis = "Z";
      axisSource = "dimension-heuristic";
      notes.push(t("unit-note-z-up"));
    } else {
      sourceUpAxis = "Y";
      axisSource = input.format === "fbx" ? "dimension-heuristic" : "format-default";
    }
  } else {
    sourceUpAxis = "Y";
    axisSource = "format-default";
    notes.push(t("unit-note-empty-y-up"));
  }
  let detectedUnitScale: number;
  let unitSource: UnitAxisDetection["unitSource"];
  if (input.declaredUnitScale !== null && Number.isFinite(input.declaredUnitScale) && input.declaredUnitScale > 0) {
    detectedUnitScale = input.declaredUnitScale;
    unitSource = "declared";
  } else if (input.format !== "fbx") {
    detectedUnitScale = 1;
    unitSource = "format-default";
  } else if (!empty) {
    const rawHeight = sourceUpAxis === "Y" ? size.y : size.z;
    let bestScale = 1;
    let bestError = Number.POSITIVE_INFINITY;
    for (const candidate of [1, 0.01, 0.001]) {
      const meters = rawHeight * candidate;
      if (meters < 0.8 || meters > 3.2) continue;
      const error = Math.abs(meters - 1.7);
      if (error < bestError) {
        bestScale = candidate;
        bestError = error;
      }
    }
    if (bestError === Number.POSITIVE_INFINITY) {
      detectedUnitScale = 1;
      unitSource = "format-default";
      notes.push(t("unit-note-fbx-unit-default"));
    } else {
      detectedUnitScale = bestScale;
      unitSource = "dimension-heuristic";
      notes.push(t("unit-note-fbx-unit", { height: rawHeight.toFixed(3), scale: bestScale }));
    }
  } else {
    detectedUnitScale = 1;
    unitSource = "format-default";
  }
  return { sourceUpAxis, detectedUnitScale, axisSource, unitSource, note: notes.join("") };
}

/**
 * Move a freshly parsed scene into the studio frame. The returned wrapper is the only object
 * that carries the normalization transform: raw scenes stay unmodified children. The wrapper
 * is named `normalized-root` because the runtime and the debug panel address it by role.
 */
export function normalizeScene(
  scene: THREE.Object3D,
  options: { sourceUpAxis: UpAxis; unitScale: number; ground?: boolean },
): NormalizedScene {
  const root = new THREE.Group();
  root.name = "normalized-root";
  // A Z-up source is already in the studio layout; a Y-up source rotates so glTF forward
  // becomes the studio +X, glTF right becomes +Y, and glTF up becomes +Z.
  if (options.sourceUpAxis === "Y") root.quaternion.copy(studioRotationFromYUp());
  root.scale.setScalar(options.unitScale);
  root.add(scene);
  root.updateMatrixWorld(true);
  let bounds = toBounds(measureBox(root));
  // Put the bind pose on the ground unless the asset already stands on the origin plane.
  if (options.ground !== false && Number.isFinite(bounds.min[2]) && Math.abs(bounds.min[2]) > 0.02) {
    root.position.z = -bounds.min[2];
    root.updateMatrixWorld(true);
    bounds = toBounds(measureBox(root));
  }
  return {
    root,
    sourceUpAxis: options.sourceUpAxis,
    appliedUnitScale: options.unitScale,
    bounds,
  };
}
