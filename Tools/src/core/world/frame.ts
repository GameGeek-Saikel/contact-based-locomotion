import * as THREE from "three";
import type { Vec3 } from "../../types/common";

/**
 * Studio world frame: +X forward, +Y right, +Z up.
 *
 * The studio uses the Unreal-style Z-up left-handed host convention. The WebGL scene graph
 * remains three.js right-handed; only the axis layout and every engine-facing value follow this
 * frame. The CBL profile stores character coordinates as forward, right, up, so exports need no
 * axis conversion.
 */
export const STUDIO_UP: Vec3 = [0, 0, 1];
export const STUDIO_FORWARD: Vec3 = [1, 0, 0];
export const STUDIO_RIGHT: Vec3 = [0, 1, 0];

/** Vertical component index of a packed world-space vector. */
export const UP_INDEX = 2;
/** Horizontal forward component index of a packed world-space vector. */
export const FORWARD_INDEX = 0;
/** Horizontal right component index of a packed world-space vector. */
export const RIGHT_INDEX = 1;

const Y_UP_TO_STUDIO = new THREE.Matrix4().makeBasis(
  new THREE.Vector3(0, 1, 0),
  new THREE.Vector3(0, 0, 1),
  new THREE.Vector3(1, 0, 0),
);

/**
 * Rotation from the glTF Y-up frame to the studio frame.
 *
 * glTF is +X right, +Y up, +Z forward. The studio is +X forward, +Y right, +Z up, so local X
 * becomes world Y, local Y becomes world Z, and local Z becomes world X.
 */
export function studioRotationFromYUp(): THREE.Quaternion {
  return new THREE.Quaternion().setFromRotationMatrix(Y_UP_TO_STUDIO);
}

/** Local forward axis of a source skeleton, in the skeleton own space. */
export function sourceForwardAxis(upAxis: "Y" | "Z"): Vec3 {
  return upAxis === "Z" ? [1, 0, 0] : [0, 0, 1];
}
