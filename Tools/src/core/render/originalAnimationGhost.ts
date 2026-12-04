import * as THREE from "three";
import { clone as cloneWithSkeleton } from "three/addons/utils/SkeletonUtils.js";

const GHOST_COLOR = 0x7dd3fc;

/** Scene-graph name of the ghost container; the bone overlay must skip this subtree. */
export const ORIGINAL_ANIMATION_GHOST_NAME = "debug-original-animation-ghost";

/**
 * Semi-transparent clone that plays the authored clip independently of the preview.
 *
 * The clone shares geometry with the live asset but owns a skeleton and mixer. Its root follows
 * the live root; the caller offsets it by the measured reference, so the ghost and the CBL
 * replay character separate when the rows do not reproduce the clip.
 */
export class OriginalAnimationGhost {
  private readonly group = new THREE.Group();
  private readonly material = new THREE.MeshBasicMaterial({
    color: GHOST_COLOR,
    transparent: true,
    opacity: 0.22,
    depthWrite: false,
    depthTest: true,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
    toneMapped: false,
    side: THREE.DoubleSide,
  });
  private ghostRoot: THREE.Object3D | null = null;
  private mixer: THREE.AnimationMixer | null = null;
  private clips: readonly THREE.AnimationClip[] = [];
  private action: THREE.AnimationAction | null = null;
  private clipName: string | null = null;
  private loop = true;
  private lastRoot: THREE.Object3D | null = null;
  private lastRevision = -1;
  private offsetX = 0;
  private offsetY = 0;
  private readonly holder: THREE.Object3D;

  constructor(holder: THREE.Object3D) {
    this.holder = holder;
    this.group.name = ORIGINAL_ANIMATION_GHOST_NAME;
    this.group.visible = false;
    holder.add(this.group);
  }

  /**
   * Place the ghost independently of the CBL replay character.
   *
   * The ghost always plays the authored clip at the authored playback time. The offset is the
   * measured reference minus the replay displacement, so a row set that does not reproduce the
   * clip separates the ghost from the character instead of moving the comparison along.
   */
  setWorldOffset(x: number, y: number): void {
    this.offsetX = Number.isFinite(x) ? x : 0;
    this.offsetY = Number.isFinite(y) ? y : 0;
    this.group.position.set(this.offsetX, this.offsetY, 0);
  }

  /** Rebuild after an asset change, then bind and advance the authored clip. */
  update(
    active: boolean,
    liveRoot: THREE.Object3D | null,
    assetRevision: number,
    clips: readonly THREE.AnimationClip[],
    clipName: string | null,
    loop: boolean,
    time: number,
  ): void {
    if (this.group.parent !== this.holder) this.holder.add(this.group);
    if (liveRoot !== this.lastRoot || assetRevision !== this.lastRevision) {
      this.lastRoot = liveRoot;
      this.lastRevision = assetRevision;
      this.rebuild(liveRoot, clips);
    }
    if (!active || liveRoot === null || this.ghostRoot === null) {
      this.group.visible = false;
      return;
    }
    this.group.visible = true;
    this.group.position.set(this.offsetX, this.offsetY, 0);
    this.ghostRoot.matrix.copy(liveRoot.matrix);
    this.ghostRoot.matrixWorldNeedsUpdate = true;
    if (clipName !== this.clipName || loop !== this.loop) this.bindClip(clipName, loop);
    this.mixer?.setTime(time);
    this.group.visible = this.action !== null;
  }

  private rebuild(liveRoot: THREE.Object3D | null, clips: readonly THREE.AnimationClip[]): void {
    this.disposeGhost();
    this.clips = clips;
    if (liveRoot === null) return;
    const ghost = cloneWithSkeleton(liveRoot);
    ghost.name = "original-animation-ghost";
    ghost.traverse((object) => {
      if ((object as THREE.Mesh).isMesh !== true) return;
      const mesh = object as THREE.Mesh;
      mesh.material = this.material;
      mesh.castShadow = false;
      mesh.receiveShadow = false;
      mesh.frustumCulled = false;
      mesh.renderOrder = 3;
    });
    ghost.matrixAutoUpdate = false;
    this.ghostRoot = ghost;
    this.mixer = new THREE.AnimationMixer(ghost);
    this.group.add(ghost);
    this.clipName = null;
  }

  private bindClip(name: string | null, loop: boolean): void {
    if (this.mixer === null || this.ghostRoot === null) return;
    if (this.action !== null) {
      this.action.stop();
      this.mixer.uncacheAction(this.action.getClip());
      this.action = null;
    }
    this.clipName = name;
    this.loop = loop;
    if (name === null) return;
    const clip = this.clips.find((entry) => entry.name === name);
    if (clip === undefined) return;
    const action = this.mixer.clipAction(clip);
    action.setLoop(loop ? THREE.LoopRepeat : THREE.LoopOnce, loop ? Infinity : 1);
    action.clampWhenFinished = !loop;
    action.setEffectiveWeight(1);
    action.reset();
    action.play();
    this.action = action;
  }

  private disposeGhost(): void {
    if (this.mixer !== null) {
      this.mixer.stopAllAction();
      if (this.ghostRoot !== null) this.mixer.uncacheRoot(this.ghostRoot);
      this.mixer = null;
    }
    if (this.ghostRoot !== null) {
      this.ghostRoot.traverse((object) => {
        if ((object as THREE.SkinnedMesh).isSkinnedMesh === true) {
          (object as THREE.SkinnedMesh).skeleton.dispose();
        }
      });
      this.ghostRoot.removeFromParent();
      this.ghostRoot = null;
    }
    this.action = null;
    this.clipName = null;
  }

  /** Release the clone skeleton and the ghost material. Source geometry stays owned by the asset. */
  dispose(): void {
    this.disposeGhost();
    this.group.removeFromParent();
    this.material.dispose();
  }
}
