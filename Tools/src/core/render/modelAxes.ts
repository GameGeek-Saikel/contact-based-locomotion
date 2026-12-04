import * as THREE from "three";

const AXIS_COLORS = {
  x: 0xff6b6b,
  y: 0x74e6a8,
  z: 0x6fa8ff,
} as const;

const AXES = [
  { direction: new THREE.Vector3(1, 0, 0), color: AXIS_COLORS.x },
  { direction: new THREE.Vector3(0, 1, 0), color: AXIS_COLORS.y },
  { direction: new THREE.Vector3(0, 0, 1), color: AXIS_COLORS.z },
] as const;

/**
 * Small 3D triad at the model centre.
 *
 * Shafts are cylinders and heads are cones, drawn through the character so the forward/right/up
 * directions stay obvious even when the body overlaps the centre.
 */
export class ModelAxes extends THREE.Group {
  constructor(size: number) {
    super();
    this.name = "model-axes";
    const shaftRadius = Math.max(size * 0.06, 0.012);
    const headLength = Math.max(size * 0.3, 0.05);
    const headRadius = Math.max(size * 0.13, 0.025);
    const shaftLength = Math.max(size - headLength, size * 0.4);
    const up = new THREE.Vector3(0, 1, 0);

    for (const axis of AXES) {
      const material = new THREE.MeshBasicMaterial({
        color: axis.color,
        transparent: true,
        opacity: 0.96,
        depthTest: false,
        depthWrite: false,
        toneMapped: false,
      });
      const rotation = new THREE.Quaternion().setFromUnitVectors(up, axis.direction);
      const shaft = new THREE.Mesh(
        new THREE.CylinderGeometry(shaftRadius, shaftRadius, shaftLength, 16, 1, false),
        material,
      );
      shaft.quaternion.copy(rotation);
      shaft.position.copy(axis.direction).multiplyScalar(shaftLength / 2);
      shaft.renderOrder = 5;
      this.add(shaft);

      const head = new THREE.Mesh(
        new THREE.ConeGeometry(headRadius, headLength, 20, 1, false),
        material.clone(),
      );
      head.quaternion.copy(rotation);
      head.position.copy(axis.direction).multiplyScalar(size - headLength / 2);
      head.renderOrder = 6;
      this.add(head);
    }

    const center = new THREE.Mesh(
      new THREE.SphereGeometry(shaftRadius * 1.5, 16, 12),
      new THREE.MeshBasicMaterial({
        color: 0xe8eef7,
        transparent: true,
        opacity: 0.9,
        depthTest: false,
        depthWrite: false,
        toneMapped: false,
      }),
    );
    center.renderOrder = 7;
    this.add(center);
  }

  /** Release every geometry and material owned by the triad. */
  override dispose(): void {
    this.removeFromParent();
    this.traverse((object) => {
      if (object instanceof THREE.Mesh === false) return;
      object.geometry.dispose();
      const material = object.material as THREE.Material | THREE.Material[];
      if (Array.isArray(material)) {
        for (const entry of material) entry.dispose();
      } else {
        material.dispose();
      }
    });
  }
}
