import * as THREE from "three";
import type { BoneCatalog } from "../../types/rig";
import type { LoadedAsset } from "../../types/asset";
import { disposeObject3D } from "../assets/dispose";

/** Collect every bone owned by a scene root. */
export function collectBoneCatalog(root: THREE.Object3D): BoneCatalog {
  const bones: THREE.Bone[] = [];
  const byName = new Map<string, THREE.Bone>();
  const skeletons = new Set<THREE.Skeleton>();
  const skinnedMeshes: THREE.SkinnedMesh[] = [];
  root.traverse((object) => {
    if ((object as THREE.Bone).isBone === true) {
      const bone = object as THREE.Bone;
      bones.push(bone);
      if (!byName.has(bone.name)) byName.set(bone.name, bone);
    }
    if ((object as THREE.SkinnedMesh).isSkinnedMesh === true) {
      const mesh = object as THREE.SkinnedMesh;
      skinnedMeshes.push(mesh);
      if (mesh.skeleton !== undefined) skeletons.add(mesh.skeleton);
    }
  });
  return { bones, byName, skeletons: [...skeletons], skinnedMeshes };
}

/**
 * Holds the live asset outside React state.
 *
 * The renderer owns the scene graph; this registry only tracks the current asset and the
 * retired roots whose GPU resources still need releasing. The viewport removes a retired
 * root from the scene and then calls `disposeRetired`, so resources are never released
 * while they are still drawn.
 */
class AssetRuntime {
  private loaded: LoadedAsset | null = null;
  private catalog: BoneCatalog = { bones: [], byName: new Map(), skeletons: [], skinnedMeshes: [] };
  private retired: THREE.Object3D[] = [];
  private revisionValue = 0;
  private inPlaceValue = false;
  private listeners = new Set<() => void>();

  get revision(): number {
    return this.revisionValue;
  }

  get asset(): LoadedAsset | null {
    return this.loaded;
  }

  get bones(): BoneCatalog {
    return this.catalog;
  }

  get root(): THREE.Object3D | null {
    return this.loaded?.root ?? null;
  }

  get clips(): THREE.AnimationClip[] {
    return this.loaded?.clips ?? [];
  }

  /**
   * True when the last revision kept the same root in the scene, as a live settings edit does.
   * The viewport updates bounds without moving the camera in that case.
   */
  get updatedInPlace(): boolean {
    return this.inPlaceValue;
  }

  /** Replace the current asset. The previous root is retired, not disposed. */
  replace(asset: LoadedAsset): void {
    if (this.loaded !== null) this.retired.push(this.loaded.root);
    this.loaded = asset;
    this.catalog = collectBoneCatalog(asset.root);
    this.inPlaceValue = false;
    this.revisionValue += 1;
    for (const listener of this.listeners) listener();
  }

  /** Replace clips or metadata while the primary root stays in the scene. */
  update(asset: LoadedAsset): void {
    if (this.loaded === null || this.loaded.root !== asset.root) {
      this.replace(asset);
      return;
    }
    this.loaded = asset;
    this.inPlaceValue = true;
    this.revisionValue += 1;
    for (const listener of this.listeners) listener();
  }

  /** Subscribe to asset replacement. Returns the unsubscribe function. */
  subscribe(listener: () => void): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  /** Release every retired root. Call after the roots left the scene. */
  disposeRetired(): void {
    for (const root of this.retired) disposeObject3D(root);
    this.retired = [];
  }

  /** Release everything. Used on unmount and in tests. */
  disposeAll(): void {
    if (this.loaded !== null) this.retired.push(this.loaded.root);
    this.loaded = null;
    this.inPlaceValue = false;
    this.catalog = { bones: [], byName: new Map(), skeletons: [], skinnedMeshes: [] };
    this.disposeRetired();
    this.revisionValue += 1;
    for (const listener of this.listeners) listener();
  }

  /** Find a bone by exact name. */
  findBone(name: string | null | undefined): THREE.Bone | null {
    if (name === null || name === undefined) return null;
    return this.catalog.byName.get(name) ?? null;
  }
}

/** Live asset registry shared by the viewport and the analysis runner. */
export const assetRuntime = new AssetRuntime();
