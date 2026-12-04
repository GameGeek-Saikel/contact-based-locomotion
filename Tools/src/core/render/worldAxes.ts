import * as THREE from "three";

/** World-axis colors: X forward red, Y right green, Z up blue. */
const AXIS_COLORS = {
  x: 0xff6b6b,
  y: 0x74e6a8,
  z: 0x6fa8ff,
} as const;

/** Arrowhead length as a fraction of the full axis length. */
const HEAD_LENGTH_RATIO = 0.1;
/** Arrowhead base width as a fraction of the full axis length. */
const HEAD_WIDTH_RATIO = 0.08;

interface AxisDefinition {
  name: string;
  direction: THREE.Vector3;
  color: number;
}

const AXES: readonly AxisDefinition[] = [
  { name: "world-axis-x", direction: new THREE.Vector3(1, 0, 0), color: AXIS_COLORS.x },
  { name: "world-axis-y", direction: new THREE.Vector3(0, 1, 0), color: AXIS_COLORS.y },
  { name: "world-axis-z", direction: new THREE.Vector3(0, 0, 1), color: AXIS_COLORS.z },
];

const WORLD_UP = new THREE.Vector3(0, 0, 1);

/**
 * Builds one flat triangle arrowhead pointing along an axis.
 *
 * The horizontal X and Y axes keep the triangle in the ground plane. The vertical Z axis builds
 * it in the XZ plane so {@link WorldAxes.faceCamera} can turn it toward the viewer.
 */
function createArrowGeometry(
  direction: THREE.Vector3,
  size: number,
  headLength: number,
  headWidth: number,
): THREE.BufferGeometry {
  const tip = direction.clone().multiplyScalar(size);
  const baseCenter = direction.clone().multiplyScalar(size - headLength);
  const side = direction.z !== 0
    ? new THREE.Vector3(1, 0, 0)
    : new THREE.Vector3().crossVectors(WORLD_UP, direction).normalize();
  const halfWidth = headWidth / 2;
  const left = baseCenter.clone().addScaledVector(side, halfWidth);
  const right = baseCenter.clone().addScaledVector(side, -halfWidth);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute([
    tip.x, tip.y, tip.z,
    left.x, left.y, left.z,
    right.x, right.y, right.z,
  ], 3));
  geometry.computeVertexNormals();
  return geometry;
}

/**
 * World-origin axis triad with flat arrowheads in the studio Z-up frame.
 *
 * Every material depth-tests and draws after the opaque pass, so the character hides the triad
 * instead of the triad showing through it. The floor and grid never write depth, so the triad
 * stays visible over open ground.
 */
export interface WorldAxesOptions {
  /** Scene-graph name for the triad. */
  name?: string;
  /** Prefix for each axis line and arrowhead. */
  axisPrefix?: string;
  /** Draw through scene geometry, for a model-origin overlay. */
  xray?: boolean;
}

export class WorldAxes extends THREE.Group {
  private readonly verticalHead: THREE.Mesh;
  private readonly tmpOrigin = new THREE.Vector3();
  private readonly cameraDirection = new THREE.Vector3();

  constructor(size: number, options: WorldAxesOptions = {}) {
    super();
    this.name = options.name ?? "world-axes";
    const axisPrefix = options.axisPrefix ?? "world-axis";
    const xray = options.xray === true;
    const headLength = Math.max(size * HEAD_LENGTH_RATIO, 0.02);
    const headWidth = Math.max(size * HEAD_WIDTH_RATIO, 0.015);
    const shaftLength = Math.max(size - headLength, size * 0.5);
    let verticalHead: THREE.Mesh | null = null;

    for (const axis of AXES) {
      const lineMaterial = new THREE.LineBasicMaterial({
        color: axis.color,
        transparent: true,
        opacity: 0.92,
        depthTest: !xray,
        depthWrite: false,
        toneMapped: false,
      });
      const lineGeometry = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0),
        axis.direction.clone().multiplyScalar(shaftLength),
      ]);
      const line = new THREE.Line(lineGeometry, lineMaterial);
      line.name = axisPrefix + axis.name.slice("world-axis".length);
      line.renderOrder = xray ? 5 : 3;
      this.add(line);

      const headMaterial = new THREE.MeshBasicMaterial({
        color: axis.color,
        transparent: true,
        opacity: 0.92,
        depthTest: !xray,
        depthWrite: !xray,
        side: THREE.DoubleSide,
        toneMapped: false,
      });
      const head = new THREE.Mesh(createArrowGeometry(axis.direction, size, headLength, headWidth), headMaterial);
      head.name = line.name + "-head";
      head.renderOrder = xray ? 6 : 4;
      this.add(head);
      if (axis.direction.z !== 0) verticalHead = head;
    }

    if (verticalHead === null) throw new Error("world axes require a vertical axis");
    this.verticalHead = verticalHead;
  }

  /**
   * Turns the vertical arrowhead around +Z so its flat face stays readable.
   *
   * The turn only yaws around the axis; the arrow keeps pointing up and stays on the origin.
   */
  faceCamera(camera: THREE.Camera): void {
    this.getWorldPosition(this.tmpOrigin);
    this.cameraDirection.copy(camera.position).sub(this.tmpOrigin);
    this.cameraDirection.z = 0;
    if (this.cameraDirection.lengthSq() < 1e-8) return;
    this.verticalHead.rotation.z = Math.atan2(-this.cameraDirection.x, this.cameraDirection.y);
  }
}

/** Releases the geometries and materials of a triad built by {@link WorldAxes}. */
export function disposeWorldAxes(group: THREE.Group): void {
  group.traverse((object) => {
    if (object instanceof THREE.Mesh === false && object instanceof THREE.Line === false) return;
    object.geometry.dispose();
    const material = object.material as THREE.Material | THREE.Material[];
    if (Array.isArray(material)) {
      for (const entry of material) entry.dispose();
    } else {
      material.dispose();
    }
  });
  group.removeFromParent();
}
