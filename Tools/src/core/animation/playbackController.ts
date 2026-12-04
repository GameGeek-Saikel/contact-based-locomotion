import * as THREE from "three";
import type { LoopMode, RootMotionMode } from "../../types/common";
import { clamp } from "../../lib/misc";

/** Configuration the preview applies while playing. */
export interface PlaybackConfig {
  speed: number;
  /** Base direction; the loop mode may flip it internally for ping-pong. */
  direction: 1 | -1;
  loopMode: LoopMode;
  rootMotionMode: RootMotionMode;
  rootMotionScale: number;
  /** Vertical preview offset applied to the whole character, m. */
  pelvisOffsetM: number;
}

/** Default configuration. */
export const DEFAULT_PLAYBACK_CONFIG: PlaybackConfig = {
  speed: 1,
  direction: 1,
  loopMode: "loop",
  rootMotionMode: "auto",
  rootMotionScale: 1,
  pelvisOffsetM: 0,
};

/** What the controller reports after each update. */
export interface PlaybackSnapshot {
  clipName: string | null;
  time: number;
  duration: number;
  playing: boolean;
  /** Authored horizontal root displacement over the clip, m. */
  authoredDisplacementM: number;
  /** Resolved root-motion classification used by the preview. */
  resolvedRootMotion: "root-motion" | "in-place";
}

/**
 * Drives one animation clip on the attached asset.
 *
 * The controller owns a holder group that carries the character. Root motion is displayed by
 * leaving the authored root translation in place (root-motion mode) or by counter-translating
 * the holder (in-place mode, and the scale correction in root-motion mode).
 */
class PlaybackController {
  /** Added to the scene once by the viewport. */
  readonly holder = new THREE.Group();

  private mixer: THREE.AnimationMixer | null = null;
  private actions = new Map<string, THREE.AnimationAction>();
  private clip: THREE.AnimationClip | null = null;
  private clipName: string | null = null;
  private rootBone: THREE.Bone | null = null;
  private time = 0;
  /** Unwrapped clip time, so the preview can accumulate loops without teleporting the body. */
  private absoluteTime = 0;
  private duration = 0;
  private playing = false;
  private previewOffsetX = 0;
  private previewOffsetY = 0;
  private config: PlaybackConfig = { ...DEFAULT_PLAYBACK_CONFIG };
  private pingpongSign: 1 | -1 = 1;
  private reference = new THREE.Vector3();
  private hasReference = false;
  private authoredDisplacement = 0;
  private resolvedRootMotion: "root-motion" | "in-place" = "in-place";
  private tempWorld = new THREE.Vector3();
  private poseDirty = true;

  constructor() {
    this.holder.name = "character-holder";
  }

  /** Attach a loaded asset and its clips. */
  attach(root: THREE.Object3D, clips: THREE.AnimationClip[], rootBoneName: string | null): void {
    this.detachAsset();
    this.holder.add(root);
    this.mixer = new THREE.AnimationMixer(root);
    for (const clip of clips) {
      const action = this.mixer.clipAction(clip);
      // The controller advances the clock itself and clamps it to the clip range. A repeating
      // action would wrap exactly at the duration, so the last authored frame of a one-shot
      // would evaluate as frame 0 (the classic last-frame bug). LoopOnce plus clamping keeps
      // `mixer.setTime(duration)` on the authored end pose.
      action.setLoop(THREE.LoopOnce, 1);
      action.clampWhenFinished = true;
      action.enabled = true;
      action.setEffectiveWeight(1);
      this.actions.set(clip.name, action);
    }
    this.rootBone = rootBoneName === null ? null : (root.getObjectByName(rootBoneName) as THREE.Bone | undefined) ?? null;
    this.clip = null;
    this.clipName = null;
    this.time = 0;
    this.absoluteTime = 0;
    this.duration = 0;
    this.playing = false;
    this.poseDirty = true;
  }

  /** Detach the current asset without disposing its resources. */
  detachAsset(): void {
    if (this.mixer !== null) {
      this.mixer.stopAllAction();
      this.mixer.uncacheRoot(this.mixer.getRoot() as THREE.Object3D);
    }
    this.mixer = null;
    this.actions.clear();
    while (this.holder.children.length > 0) {
      this.holder.remove(this.holder.children[0] as THREE.Object3D);
    }
    this.clip = null;
    this.clipName = null;
    this.time = 0;
    this.absoluteTime = 0;
    this.duration = 0;
    this.playing = false;
    this.hasReference = false;
    this.rootBone = null;
  }

  /** Bind a clip by name and reset the time. Returns false when the name is unknown. */
  setClip(name: string | null): boolean {
    if (name === null) {
      this.stopActions();
      this.clip = null;
      this.clipName = null;
      this.time = 0;
      this.absoluteTime = 0;
      this.duration = 0;
      this.playing = false;
      this.poseDirty = true;
      return true;
    }
    const clip = this.actions.has(name) ? this.actionClip(name) : null;
    if (clip === null) return false;
    this.stopActions();
    const action = this.actions.get(name);
    if (action === undefined) return false;
    // AnimationMixer only evaluates actions that are playing; setTime positions the clip but
    // does not activate it. Reset and play the bound action so the pose follows the time.
    action.reset();
    action.play();
    this.clip = clip;
    this.clipName = name;
    this.duration = clip.duration;
    this.time = 0;
    this.absoluteTime = 0;
    this.pingpongSign = 1;
    this.hasReference = false;
    this.applyTime(0);
    this.measureAuthoredMotion();
    // Measuring samples the authored end. A LoopOnce action finishes there and pauses itself,
    // which would leave the preview stuck on frame 0; restart the action after the measurement.
    action.stop();
    action.reset();
    action.play();
    this.hasReference = false;
    this.applyTime(0);
    this.poseDirty = true;
    return true;
  }

  private actionClip(name: string): THREE.AnimationClip | null {
    const action = this.actions.get(name);
    return action === undefined ? null : action.getClip();
  }

  private stopActions(): void {
    for (const action of this.actions.values()) action.stop();
  }

  /** Configure speed, loop mode, direction, and root-motion handling. */
  configure(config: Partial<PlaybackConfig>): void {
    const previousMode = this.config.rootMotionMode;
    const previousScale = this.config.rootMotionScale;
    this.config = { ...this.config, ...config };
    if (previousMode !== this.config.rootMotionMode || previousScale !== this.config.rootMotionScale) {
      this.poseDirty = true;
    }
    this.applyRootOffset();
  }

  getConfig(): PlaybackConfig {
    return { ...this.config };
  }

  play(): void {
    if (this.clip === null) return;
    this.playing = true;
  }

  pause(): void {
    this.playing = false;
  }

  isPlaying(): boolean {
    return this.playing;
  }

  getClipName(): string | null {
    return this.clipName;
  }

  getTime(): number {
    return this.time;
  }

  getDuration(): number {
    return this.duration;
  }

  /** Unwrapped playback time. A loop keeps counting across seams; a seek resets it. */
  getAbsoluteTime(): number {
    return this.absoluteTime;
  }

  /**
   * World XY offset the CBL preview adds to the character holder.
   *
   * The offset is independent of the authored root motion: the root counter-translation still
   * holds an in-place clip in the character frame, and the CBL simulation supplies the travel.
   */
  setPreviewOffset(x: number, y: number): void {
    const nextX = Number.isFinite(x) ? x : 0;
    const nextY = Number.isFinite(y) ? y : 0;
    if (nextX === this.previewOffsetX && nextY === this.previewOffsetY) return;
    this.previewOffsetX = nextX;
    this.previewOffsetY = nextY;
    this.applyRootOffset();
  }

  /** Jump to an absolute time in seconds. The value is clamped into the clip range. */
  seek(time: number): void {
    if (this.clip === null) return;
    this.time = clamp(time, 0, this.duration);
    this.absoluteTime = this.time;
    this.applyTime(this.time);
    this.poseDirty = true;
  }

  /** Move by a delta, clamped the same way as `seek`. */
  seekBy(deltaSeconds: number): void {
    this.seek(this.time + deltaSeconds);
  }

  /** Advance by `dt` seconds of wall time, honoring speed, direction, and the loop mode. */
  update(dt: number): void {
    if (!this.poseDirty && !this.playing) return;
    if (this.clip === null) {
      this.poseDirty = false;
      return;
    }
    if (this.playing && dt > 0) {
      const direction = this.effectiveDirection();
      const delta = dt * this.config.speed * direction;
      const next = this.time + delta;
      const wrapped = this.wrapTime(next);
      // The loop mode clamps or reverses at the ends; only a true loop keeps an unwrapped clock.
      if (this.config.loopMode === "loop") this.absoluteTime += delta;
      else this.absoluteTime = wrapped;
      this.time = wrapped;
    }
    this.applyTime(this.time);
    this.applyRootOffset();
    this.poseDirty = false;
  }

  private effectiveDirection(): number {
    return this.config.direction * this.pingpongSign;
  }

  private wrapTime(next: number): number {
    const duration = this.duration;
    if (!(duration > 0)) {
      this.playing = false;
      return 0;
    }
    if (this.config.loopMode === "once") {
      if (next >= duration) {
        this.playing = false;
        return duration;
      }
      if (next <= 0) {
        this.playing = false;
        return 0;
      }
      return next;
    }
    if (this.config.loopMode === "pingpong") {
      if (next >= duration) {
        const overshoot = next - duration;
        this.pingpongSign = -1;
        return Math.max(0, duration - overshoot);
      }
      if (next <= 0) {
        const overshoot = -next;
        this.pingpongSign = 1;
        return Math.min(duration, overshoot);
      }
      return next;
    }
    // Loop mode wraps in the direction of travel, so reverse playback also loops cleanly.
    const wrapped = ((next % duration) + duration) % duration;
    return wrapped;
  }

  private applyTime(time: number): void {
    if (this.mixer === null) return;
    // A LoopOnce action treats an evaluation exactly at the duration as finished and resets to
    // frame 0. Sampling a hair before the end preserves the authored final pose while the
    // timeline still reports the clip end.
    const sampleTime = Math.min(time, Math.max(0, this.duration - 1.0e-4));
    this.mixer.setTime(sampleTime);
  }

  private measureAuthoredMotion(): void {
    if (this.rootBone === null || this.clip === null || !(this.duration > 0)) {
      this.authoredDisplacement = 0;
      this.resolvedRootMotion = "in-place";
      this.hasReference = false;
      return;
    }
    const saved = this.time;
    const samples = 12;
    this.holder.position.set(0, 0, 0);
    this.holder.updateMatrixWorld(true);
    let minX = Number.POSITIVE_INFINITY;
    let maxX = Number.NEGATIVE_INFINITY;
    let minY = Number.POSITIVE_INFINITY;
    let maxY = Number.NEGATIVE_INFINITY;
    for (let index = 0; index <= samples; index += 1) {
      const sampleTime = (this.duration * index) / samples;
      this.mixer?.setTime(sampleTime);
      this.rootBone.updateWorldMatrix(true, false);
      this.rootBone.getWorldPosition(this.tempWorld);
      minX = Math.min(minX, this.tempWorld.x);
      maxX = Math.max(maxX, this.tempWorld.x);
      minY = Math.min(minY, this.tempWorld.y);
      maxY = Math.max(maxY, this.tempWorld.y);
    }
    const dx = maxX - minX;
    const dy = maxY - minY;
    this.authoredDisplacement = Math.hypot(dx, dy);
    this.resolvedRootMotion = this.authoredDisplacement > 0.05 ? "root-motion" : "in-place";
    this.mixer?.setTime(saved);
  }

  /**
   * Counter-translate the holder so the displayed root motion matches the mode and scale.
   * The offset is computed with the holder at rest, so it does not feed back into itself.
   */
  private applyRootOffset(): void {
    if (this.rootBone === null || this.clip === null) {
      this.holder.position.set(this.previewOffsetX, this.previewOffsetY, this.config.pelvisOffsetM);
      return;
    }
    this.holder.position.set(0, 0, 0);
    this.holder.updateMatrixWorld(true);
    this.rootBone.updateWorldMatrix(true, false);
    this.rootBone.getWorldPosition(this.tempWorld);
    if (!this.hasReference) {
      this.reference.copy(this.tempWorld);
      this.hasReference = true;
    }
    const deltaX = this.tempWorld.x - this.reference.x;
    const deltaY = this.tempWorld.y - this.reference.y;
    const rootMotion = this.resolveRootMotionMode();
    const scale = this.config.rootMotionScale;
    const factor = rootMotion === "in-place" ? -1 : -(scale - 1);
    this.holder.position.set(
      factor * deltaX + this.previewOffsetX,
      factor * deltaY + this.previewOffsetY,
      this.config.pelvisOffsetM,
    );
    this.holder.updateMatrixWorld(true);
  }

  private resolveRootMotionMode(): "root-motion" | "in-place" {
    const mode: RootMotionMode = this.config.rootMotionMode;
    if (mode === "root-motion") return "root-motion";
    if (mode === "in-place") return "in-place";
    return this.resolvedRootMotion;
  }

  /** Root-motion classification the preview currently uses. */
  getResolvedRootMotion(): "root-motion" | "in-place" {
    return this.resolveRootMotionMode();
  }

  /** Authored horizontal displacement measured at attach time. */
  getAuthoredDisplacement(): number {
    return this.authoredDisplacement;
  }

  getSnapshot(): PlaybackSnapshot {
    return {
      clipName: this.clipName,
      time: this.time,
      duration: this.duration,
      playing: this.playing,
      authoredDisplacementM: this.authoredDisplacement,
      resolvedRootMotion: this.resolveRootMotionMode(),
    };
  }

  /** True when the clip is bound and has a positive duration. */
  hasClip(): boolean {
    return this.clip !== null;
  }

  /** Force the next `update` to re-apply the current pose. */
  invalidate(): void {
    this.poseDirty = true;
  }
}

/** Shared playback controller. The viewport drives `update` from its render loop. */
export const playbackController = new PlaybackController();