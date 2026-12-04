import * as THREE from "three";
import { computeBodyVelocity } from "../debug/bodyVelocity";
import type { BodyVelocityVector } from "../debug/bodyVelocity";
import type { DebugLabel } from "./debugLabels";
import { formatUnit } from "../../lib/format";
import type { Vec3 } from "../../types/common";

/** Body speed uses the root-speed data token. */
const BODY_VELOCITY_COLOR = 0x5b9ff0;
const SHAFT_RADIUS_M = 0.014;
const HEAD_RADIUS_M = 0.032;
const HEAD_LENGTH_M = 0.07;

/** One world-space arrow whose length encodes the CBL body speed. */
export class BodyVelocityPreview {
  readonly group = new THREE.Group();
  private readonly material: THREE.MeshBasicMaterial;
  private readonly shaft: THREE.Mesh;
  private readonly head: THREE.Mesh;
  private readonly up = new THREE.Vector3(0, 1, 0);
  private readonly direction = new THREE.Vector3();

  constructor() {
    this.group.name = "debug-body-velocity";
    this.group.visible = false;
    this.material = new THREE.MeshBasicMaterial({
      color: BODY_VELOCITY_COLOR,
      transparent: true,
      opacity: 0.96,
      depthTest: false,
      depthWrite: false,
      toneMapped: false,
    });
    const shaftGeometry = new THREE.CylinderGeometry(1, 1, 1, 16, 1, true);
    shaftGeometry.translate(0, 0.5, 0);
    this.shaft = new THREE.Mesh(shaftGeometry, this.material);
    const headGeometry = new THREE.ConeGeometry(1, 1, 20);
    headGeometry.translate(0, 0.5, 0);
    this.head = new THREE.Mesh(headGeometry, this.material);
    this.group.add(this.shaft, this.head);
    this.group.renderOrder = 8;
  }

  /** Place the arrow and return its speed label; hide for a standing body. */
  update(
    active: boolean,
    origin: Vec3 | null,
    velocity: readonly [number, number] | null,
  ): DebugLabel[] {
    if (!active) {
      this.group.visible = false;
      return [];
    }
    const vector = computeBodyVelocity({ origin, velocity });
    if (vector === null) {
      this.group.visible = false;
      return [];
    }
    this.set(vector);
    const tip: [number, number, number] = [
      vector.origin[0] + vector.direction[0] * (vector.bodyLengthM + HEAD_LENGTH_M * 0.5),
      vector.origin[1] + vector.direction[1] * (vector.bodyLengthM + HEAD_LENGTH_M * 0.5),
      vector.origin[2],
    ];
    return [{
      id: "body-velocity",
      text: formatUnit(vector.speedMps, "m/s", 2),
      world: tip,
      color: "#5b9ff0",
      offsetPx: [0, -22],
    }];
  }

  private set(vector: BodyVelocityVector): void {
    this.direction.set(vector.direction[0], vector.direction[1], vector.direction[2]);
    if (this.direction.lengthSq() < 1e-12) {
      this.group.visible = false;
      return;
    }
    this.direction.normalize();
    this.group.position.set(vector.origin[0], vector.origin[1], vector.origin[2]);
    this.group.quaternion.setFromUnitVectors(this.up, this.direction);
    const shaftLength = Math.max(1e-4, vector.bodyLengthM);
    this.shaft.scale.set(SHAFT_RADIUS_M, shaftLength, SHAFT_RADIUS_M);
    this.head.position.set(0, shaftLength, 0);
    this.head.scale.set(HEAD_RADIUS_M, HEAD_LENGTH_M, HEAD_RADIUS_M);
    this.group.visible = true;
  }

  /** Release the arrow geometry and material. */
  dispose(): void {
    this.shaft.geometry.dispose();
    this.head.geometry.dispose();
    this.material.dispose();
    this.group.removeFromParent();
  }
}
