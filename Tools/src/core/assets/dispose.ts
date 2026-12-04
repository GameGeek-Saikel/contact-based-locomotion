import * as THREE from "three";

function disposeMaterial(material: THREE.Material | THREE.Material[] | undefined): void {
  if (material === undefined) return;
  const materials = Array.isArray(material) ? material : [material];
  for (const entry of materials) {
    for (const value of Object.values(entry)) {
      if (value instanceof THREE.Texture) value.dispose();
    }
    entry.dispose();
  }
}

/**
 * Release geometry, material, and texture GPU resources owned by a scene root.
 *
 * Only call this for a tree that owns its resources. The analysis clone shares geometry and
 * materials with the live asset and must never be disposed here.
 */
export function disposeObject3D(root: THREE.Object3D): void {
  root.traverse((object) => {
    const skinned = object as THREE.SkinnedMesh;
    if (skinned.isSkinnedMesh === true) {
      skinned.skeleton.dispose();
    }
    const mesh = object as THREE.Mesh;
    if (mesh.isMesh === true) {
      mesh.geometry.dispose();
      disposeMaterial(mesh.material);
    }
  });
  root.clear();
}
