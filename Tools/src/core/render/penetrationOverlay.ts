import * as THREE from "three";

const VERTEX_SHADER = `
#include <common>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
varying vec3 vPenetrationWorld;
void main() {
  #include <begin_vertex>
  #include <morphtarget_vertex>
  #include <skinbase_vertex>
  #include <skinning_vertex>
  vPenetrationWorld = (modelMatrix * vec4(transformed, 1.0)).xyz;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(transformed, 1.0);
}
`;

const FRAGMENT_SHADER = `
uniform float uDepthThreshold;
varying vec3 vPenetrationWorld;
void main() {
  if (vPenetrationWorld.z > -uDepthThreshold) discard;
  gl_FragColor = vec4(0.94, 0.10, 0.10, 1.0);
}
`;

/** One source mesh, its stencil prepass, and the red clone that follows it. */
interface PenetrationEntry {
  source: THREE.Mesh;
  stencil: THREE.Mesh;
  clone: THREE.Mesh;
}

/**
 * Red overlay for every character fragment below the world ground plane.
 *
 * The red clone shares the source geometry and skeleton, so it follows the displayed pose. The
 * shader discards fragments above Z = 0. A stencil prepass marks the character pixels that are
 * in front of the floor; the red pass skips those pixels, so the visible body occludes the
 * submerged volume while the floor does not. Without the prepass every buried fragment showed
 * through the body and the penetration looked larger than it is.
 */
export class PenetrationOverlay {
  readonly group = new THREE.Group();
  private readonly material: THREE.ShaderMaterial;
  private readonly stencilMaterial: THREE.MeshBasicMaterial;
  private entries: PenetrationEntry[] = [];
  private lastRoot: THREE.Object3D | null = null;
  private lastRevision = -1;

  constructor() {
    this.group.name = "debug-floor-penetration";
    this.group.visible = false;
    this.material = new THREE.ShaderMaterial({
      vertexShader: VERTEX_SHADER,
      fragmentShader: FRAGMENT_SHADER,
      uniforms: {
        uDepthThreshold: { value: 0 },
      },
      // Show only the near-facing buried surface. DoubleSide also painted the far side of the
      // foot and made the red footprint look much larger than the exposed penetration.
      side: THREE.FrontSide,
      depthTest: false,
      depthWrite: false,
      transparent: false,
      toneMapped: false,
      // Keep red only where the visible body did not mark the stencil prepass.
      stencilWrite: true,
      stencilRef: 1,
      stencilFunc: THREE.NotEqualStencilFunc,
      stencilFail: THREE.KeepStencilOp,
      stencilZFail: THREE.KeepStencilOp,
      stencilZPass: THREE.KeepStencilOp,
    });
    this.stencilMaterial = new THREE.MeshBasicMaterial({
      colorWrite: false,
      depthTest: true,
      depthWrite: false,
      side: THREE.DoubleSide,
      transparent: false,
      toneMapped: false,
      stencilWrite: true,
      stencilRef: 1,
      stencilFunc: THREE.AlwaysStencilFunc,
      stencilFail: THREE.KeepStencilOp,
      stencilZFail: THREE.KeepStencilOp,
      stencilZPass: THREE.ReplaceStencilOp,
    });
  }

  /** Rebuild after an asset change, then keep every clone on its source world matrix. */
  update(
    active: boolean,
    assetRoot: THREE.Object3D | null,
    assetRevision: number,
    penetrationToleranceM = 0,
  ): void {
    const threshold = Number.isFinite(penetrationToleranceM) ? Math.max(0, penetrationToleranceM) : 0;
    this.material.uniforms.uDepthThreshold.value = threshold;
    if (assetRoot !== this.lastRoot || assetRevision !== this.lastRevision) {
      this.lastRoot = assetRoot;
      this.lastRevision = assetRevision;
      this.rebuild(assetRoot);
    }
    if (!active || this.entries.length === 0) {
      this.group.visible = false;
      return;
    }
    this.group.visible = true;
    for (const entry of this.entries) {
      entry.source.updateWorldMatrix(true, false);
      for (const clone of [entry.stencil, entry.clone]) {
        clone.matrix.copy(entry.source.matrixWorld);
        clone.matrixWorld.copy(entry.source.matrixWorld);
        clone.visible = entry.source.visible;
        if (entry.source.morphTargetInfluences !== undefined && clone.morphTargetInfluences !== undefined) {
          const influences = entry.source.morphTargetInfluences;
          for (let index = 0; index < influences.length; index += 1) {
            clone.morphTargetInfluences[index] = influences[index] ?? 0;
          }
        }
      }
    }
  }

  private rebuild(assetRoot: THREE.Object3D | null): void {
    this.group.clear();
    this.entries = [];
    if (assetRoot === null) return;
    assetRoot.traverse((object) => {
      if ((object as THREE.Mesh).isMesh !== true) return;
      const source = object as THREE.Mesh;
      const stencil = this.createClone(source, this.stencilMaterial, "penetration-stencil-", 9);
      const clone = this.createClone(source, this.material, "penetration-", 10);
      this.group.add(stencil, clone);
      this.entries.push({ source, stencil, clone });
    });
  }

  private createClone(
    source: THREE.Mesh,
    material: THREE.Material,
    prefix: string,
    renderOrder: number,
  ): THREE.Mesh {
    const clone = (source as THREE.SkinnedMesh).isSkinnedMesh === true
      ? this.createSkinnedClone(source as THREE.SkinnedMesh, material)
      : new THREE.Mesh(source.geometry, material);
    clone.name = prefix + (source.name || "mesh");
    if (source.morphTargetInfluences !== undefined) {
      clone.morphTargetInfluences = source.morphTargetInfluences.slice();
    }
    clone.matrixAutoUpdate = false;
    clone.matrixWorldAutoUpdate = false;
    clone.frustumCulled = false;
    clone.castShadow = false;
    clone.receiveShadow = false;
    clone.renderOrder = renderOrder;
    return clone;
  }

  private createSkinnedClone(source: THREE.SkinnedMesh, material: THREE.Material): THREE.SkinnedMesh {
    const clone = new THREE.SkinnedMesh(source.geometry, material);
    clone.skeleton = source.skeleton;
    clone.bindMode = source.bindMode;
    clone.bindMatrix.copy(source.bindMatrix);
    clone.bindMatrixInverse.copy(source.bindMatrixInverse);
    return clone;
  }

  /** Release the clones and shader. Source geometry and skeletons stay owned by the asset. */
  dispose(): void {
    this.group.clear();
    this.entries = [];
    this.group.removeFromParent();
    this.material.dispose();
    this.stencilMaterial.dispose();
    this.lastRoot = null;
    this.lastRevision = -1;
  }
}
