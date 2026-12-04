import * as THREE from "three";
import { ORIGINAL_ANIMATION_GHOST_NAME } from "./originalAnimationGhost";

interface BoneSegment {
  head: THREE.Bone;
  tail: THREE.Bone;
}

function isBone(object: THREE.Object3D | null): object is THREE.Bone {
  return object !== null && (object as THREE.Bone).isBone === true;
}

/**
 * Blender-style octahedral bone overlay.
 *
 * Every connected parent-child bone pair becomes a diamond. Leaf bones and the root bone span
 * are intentionally omitted: leaf tips look noisy, and the root-to-hip segment is much longer
 * than a display bone.
 */
export class BoneOverlay extends THREE.Mesh {
  private readonly segments: BoneSegment[] = [];
  private readonly positions: Float32Array;
  private readonly tmpHead = new THREE.Vector3();
  private readonly tmpTail = new THREE.Vector3();
  private readonly axisY = new THREE.Vector3();
  private readonly axisX = new THREE.Vector3();
  private readonly axisZ = new THREE.Vector3();
  private readonly ring = new THREE.Vector3();
  private readonly basisUp = new THREE.Vector3();

  constructor(root: THREE.Object3D) {
    const bones: THREE.Bone[] = [];
    // The original-animation ghost is a second skeleton under the same holder. Drawing its bones
    // would duplicate the live skeleton at the authored pose and hide the pose actually shown.
    const collectBones = (object: THREE.Object3D): void => {
      if (object.name === ORIGINAL_ANIMATION_GHOST_NAME) return;
      if (isBone(object)) bones.push(object);
      for (const child of object.children) collectBones(child);
    };
    collectBones(root);
    const segments: BoneSegment[] = [];
    for (const bone of bones) {
      const parent = bone.parent;
      if (!isBone(parent)) continue;
      // Skip the root-to-hip span: its parent is the armature root, and it is much longer than
      // a regular display bone.
      if (!isBone(parent.parent)) continue;
      segments.push({ head: parent, tail: bone });
    }

    const vertexCount = Math.max(1, segments.length) * 6;
    const geometry = new THREE.BufferGeometry();
    const positions = new Float32Array(vertexCount * 3);
    const colors = new Float32Array(vertexCount * 3);
    const indices: number[] = [];
    const headColor = new THREE.Color(0x67e8f9);
    const ringColor = new THREE.Color(0xbae6fd);
    const tailColor = new THREE.Color(0x0ea5e9);
    for (let segment = 0; segment < segments.length; segment += 1) {
      const base = segment * 6;
      const palette = [headColor, ringColor, ringColor, ringColor, ringColor, tailColor];
      for (let vertex = 0; vertex < 6; vertex += 1) {
        const color = palette[vertex] as THREE.Color;
        colors[(base + vertex) * 3] = color.r;
        colors[(base + vertex) * 3 + 1] = color.g;
        colors[(base + vertex) * 3 + 2] = color.b;
      }
      indices.push(
        base + 0, base + 2, base + 3,
        base + 0, base + 3, base + 4,
        base + 0, base + 4, base + 5,
        base + 0, base + 5, base + 2,
        base + 1, base + 3, base + 2,
        base + 1, base + 4, base + 3,
        base + 1, base + 5, base + 4,
        base + 1, base + 2, base + 5,
      );
    }
    const positionAttribute = new THREE.BufferAttribute(positions, 3);
    positionAttribute.setUsage(THREE.DynamicDrawUsage);
    geometry.setAttribute("position", positionAttribute);
    geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
    geometry.setIndex(indices);
    const material = new THREE.MeshBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: 0.92,
      depthTest: false,
      depthWrite: false,
      side: THREE.DoubleSide,
      toneMapped: false,
    });
    super(geometry, material);
    this.segments.push(...segments);
    this.positions = positions;
    this.name = "character-bones";
    this.matrixAutoUpdate = false;
    this.frustumCulled = false;
    this.renderOrder = 7;
    this.update();
  }

  /** Redraw every diamond from the current bone world transforms. */
  update(): void {
    for (let segment = 0; segment < this.segments.length; segment += 1) {
      const pair = this.segments[segment];
      if (pair === undefined) continue;
      pair.head.getWorldPosition(this.tmpHead);
      pair.tail.getWorldPosition(this.tmpTail);
      this.axisY.copy(this.tmpTail).sub(this.tmpHead);
      const length = this.axisY.length();
      const base = segment * 18;
      if (length < 1e-5) {
        for (let index = 0; index < 6; index += 1) {
          this.positions[base + index * 3] = this.tmpHead.x;
          this.positions[base + index * 3 + 1] = this.tmpHead.y;
          this.positions[base + index * 3 + 2] = this.tmpHead.z;
        }
        continue;
      }
      this.axisY.divideScalar(length);
      this.basisUp.set(Math.abs(this.axisY.y) < 0.9 ? 0 : 1, Math.abs(this.axisY.y) < 0.9 ? 1 : 0, 0);
      this.axisX.crossVectors(this.basisUp, this.axisY).normalize();
      this.axisZ.crossVectors(this.axisY, this.axisX).normalize();
      const radius = Math.max(0.007, length * 0.14);
      this.ring.copy(this.tmpHead).addScaledVector(this.axisY, length * 0.16);
      const write = (offset: number, point: THREE.Vector3): void => {
        this.positions[base + offset] = point.x;
        this.positions[base + offset + 1] = point.y;
        this.positions[base + offset + 2] = point.z;
      };
      write(0, this.tmpHead);
      write(3, this.tmpTail);
      write(6, this.ring.clone().addScaledVector(this.axisX, radius));
      write(9, this.ring.clone().addScaledVector(this.axisZ, radius));
      write(12, this.ring.clone().addScaledVector(this.axisX, -radius));
      write(15, this.ring.clone().addScaledVector(this.axisZ, -radius));
    }
    this.geometry.getAttribute("position").needsUpdate = true;
  }

  /** Release the geometry and material. */
  override dispose(): void {
    this.removeFromParent();
    this.geometry.dispose();
    (this.material as THREE.Material).dispose();
  }
}
