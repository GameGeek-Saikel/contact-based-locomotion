import * as THREE from "three";
import { playbackController } from "../animation/playbackController";
import { assetRuntime } from "../runtime/assetRuntime";
import { usePlaybackStore } from "../../state/playbackStore";
import { useStudioStore } from "../../state/studioStore";
import { addAppListener } from "../../state/events";
import type { AnalysisResult } from "../../types/analysis";
import type { AnimationProfile } from "../../types/profile";
import { DebugPreviewOverlay } from "./debugPreviewOverlay";
import { DebugLabelLayer } from "./debugLabelLayer";
import { projectDebugLabels } from "./debugLabels";
import type { DebugLabel } from "./debugLabels";
import { interpolateVec3 } from "../analysis/series";
import {
  buildPreviewDriveTrack,
  previewDriveDisplacementBetween,
  samplePreviewDrive,
  type PreviewDriveTrack,
} from "../simulation/drivePreview";
import { resolvePreviewMotion } from "../simulation/previewMotion";
import { ViewportStage } from "./stage";

/** Options the React viewport passes to the runtime. */
export interface ViewportRuntimeOptions {
  /** Called when the GPU context is lost so the UI can show the fallback. */
  onContextLost?: () => void;
}

/** Compact key of the contact rows the CBL preview reads. */
function animationRowsKey(animation: AnimationProfile | null): string {
  if (animation === null) return "none";
  return animation.id + "|" + animation.contacts.map((contact) => [
    contact.part,
    contact.contactIndex,
    contact.onset,
    contact.impulse[0],
    contact.impulse[1],
    contact.impulse[2],
    contact.shape.join("/"),
  ].join(",")).join(";");
}

/**
 * Wires the render stage, the character holder, and the playback controller.
 *
 * One runtime lives per viewport mount. Every per-frame store read happens here, so React
 * never re-renders for the render loop.
 */
export class ViewportRuntime {
  private readonly stage: ViewportStage;
  private readonly debugPreview = new DebugPreviewOverlay(playbackController.holder);
  private readonly labelLayer: DebugLabelLayer;
  private readonly disposeFns: Array<() => void> = [];
  private pendingLabels: DebugLabel[] = [];
  private lastAssetRevision = -1;
  private lastTravelAnalysis: AnalysisResult | null = null;
  private driveAnalysis: AnalysisResult | null = null;
  private driveRowsKey = "none";
  private driveMassKg = 0;
  private driveTickRateHz = 0;
  private driveTrack: PreviewDriveTrack | null = null;
  private driveTrackRevision = 0;
  private disposed = false;

  constructor(container: HTMLElement, options: ViewportRuntimeOptions = {}) {
    this.stage = new ViewportStage(container, { onContextLost: options.onContextLost });
    this.disposeFns.push(addAppListener("camera:fit", () => this.stage.fit()));
    this.disposeFns.push(addAppListener("camera:reset", () => this.stage.reset()));
    this.disposeFns.push(addAppListener("camera:reset-angle", () => this.stage.resetAngle()));
    this.disposeFns.push(addAppListener("camera:reset-distance", () => this.stage.resetDistance()));
    this.stage.scene.add(playbackController.holder);
    this.stage.scene.add(this.debugPreview.group);
    this.labelLayer = new DebugLabelLayer(container);
    this.stage.setPostFrameHandler(() => this.updateDebugLabels());
    this.stage.setFocusObject(playbackController.holder);
    this.stage.setFrameHandler(({ dt }) => this.tick(dt));

    // The loader normalizes the bind pose onto Z = 0; the ground plane never follows the feet.
    const preview = useStudioStore.getState().preview;
    this.stage.setGroundHeight(0);
    this.stage.setAxesVisible(preview.showWorldAxes);
    this.stage.setModelAxesVisible(preview.showModelAxes);
    this.stage.setGridCellSize(preview.gridCellSizeM);
    this.stage.setGridVisible(preview.showGroundGrid);
    this.stage.setUnlit(preview.unlitRendering);
    this.stage.setBonesVisible(preview.showBones);
    if (assetRuntime.asset !== null) this.stage.setModelBounds(assetRuntime.asset.bounds);
    this.stage.setOrthographicView(preview.orthographicView);
    this.stage.start();
  }

  private tick(dt: number): void {
    if (this.disposed) return;
    const studio = useStudioStore.getState();
    const preview = studio.preview;
    this.stage.setAxesVisible(preview.showWorldAxes);
    this.stage.setModelAxesVisible(preview.showModelAxes);
    this.stage.setGridCellSize(preview.gridCellSizeM);
    this.stage.setGridVisible(preview.showGroundGrid);
    this.stage.setUnlit(preview.unlitRendering);
    this.stage.setBonesVisible(preview.showBones);
    this.stage.setOrthographicView(preview.orthographicView);
    playbackController.update(dt);
    this.syncAsset();
    const ready = studio.analysis.status === "ready" ? studio.analysis.result : null;
    // Never use a result from a clip other than the displayed one.
    const analysis = ready !== null && ready.clipName === studio.clip.name ? ready : null;
    this.updateTravelExtent(analysis);
    const animation = studio.profile.animations.find((entry) => entry.id === studio.activeAnimationId) ?? null;
    this.updateDrivePreview(analysis, animation, studio.profile.character.mass, studio.tuning.tickRateHz);
    const previewMotion = this.applyDrivePreview();
    playbackController.holder.updateMatrixWorld(true);
    this.pendingLabels = this.debugPreview.update({
      previews: studio.ui.debugPreviews,
      analysis,
      clipName: studio.clip.name,
      loop: studio.clip.loop,
      time: playbackController.getTime(),
      profile: studio.profile,
      activeAnimationId: studio.activeAnimationId,
      modelHeightM: this.stage.getModelHeight(),
      assetRoot: assetRuntime.root,
      assetClips: assetRuntime.clips,
      assetRevision: assetRuntime.revision,
      rigMapping: studio.rig.mapping,
      worldOffset: previewMotion.worldOffset,
      bodyVelocity: previewMotion.bodyVelocity,
      modelCenterM: this.stage.getModelCenter(),
      viewSize: [this.stage.renderer.domElement.clientWidth, this.stage.renderer.domElement.clientHeight],
      groundTravelBetween: previewMotion.groundTravelBetween,
      bodyOffsetAt: previewMotion.bodyOffsetAt,
      bodyMotionKey: previewMotion.bodyMotionKey,
      penetrationToleranceM: studio.settings.penetrationToleranceM,
    });
    usePlaybackStore.getState().syncFrame();
  }

  /** Poll the runtime registry so a replaced asset is released after the holder swap. */
  private syncAsset(): void {
    const revision = assetRuntime.revision;
    if (revision === this.lastAssetRevision) return;
    this.lastAssetRevision = revision;
    // importFlow replaces the asset before attaching the new root; by the next frame the old
    // root has left the holder, so the retired resources can be released safely.
    assetRuntime.disposeRetired();
    const asset = assetRuntime.asset;
    if (asset !== null) this.enableSceneShadows(asset.root);
    this.stage.setModelBounds(asset === null ? null : asset.bounds, !assetRuntime.updatedInPlace);
    this.stage.refreshSkeleton();
  }

  /** Let every mesh of the loaded asset cast a contact shadow onto the ground. */
  private enableSceneShadows(root: THREE.Object3D): void {
    root.traverse((object) => {
      const mesh = object as THREE.Mesh;
      if (mesh.isMesh !== true) return;
      mesh.castShadow = true;
      // Self-shadowing a low-poly character produces acne; only the ground receives the shadow.
      mesh.receiveShadow = false;
    });
  }

  /** Rebuild the CBL replay track when the analysis, the authored rows, or the tuning changes. */
  private updateDrivePreview(
    analysis: AnalysisResult | null,
    animation: AnimationProfile | null,
    mass: number,
    tickRateHz: number,
  ): void {
    const rowsKey = animationRowsKey(animation);
    if (
      analysis === this.driveAnalysis &&
      rowsKey === this.driveRowsKey &&
      mass === this.driveMassKg &&
      tickRateHz === this.driveTickRateHz
    ) {
      return;
    }
    this.driveAnalysis = analysis;
    this.driveRowsKey = rowsKey;
    this.driveMassKg = mass;
    this.driveTickRateHz = tickRateHz;
    this.driveTrack = analysis !== null && animation !== null
      ? buildPreviewDriveTrack({ analysis, animation, mass, tickRateHz, periodic: true })
      : null;
    this.driveTrackRevision += 1;
  }

  /**
   * Apply the CBL replay to this frame.
   *
   * The floor stays fixed in world space, the character advances by the replay's simulated body
   * displacement, and the camera follows the character. The replay is the authored contact-row
   * model on the flat preview ground: it has no slope, friction cone, power budget, external
   * resistance, or transition brake. The grid recenters on whole meters so its lattice remains
   * world-locked. The CBL replay is the only visible body track: without one the character stays
   * at the origin, and a root-motion clip travels by its own authored root motion.
   */
  private applyDrivePreview(): {
    worldOffset: [number, number];
    bodyVelocity: [number, number] | null;
    groundTravelBetween?: (fromTime: number, toTime: number) => [number, number] | null;
    bodyOffsetAt?: (time: number) => [number, number] | null;
    bodyMotionKey: string;
  } {
    const track = this.driveTrack;
    const duration = track?.durationS ?? playbackController.getDuration();
    const loop = playbackController.getConfig().loopMode === "loop" &&
      duration > 1e-9 &&
      track?.loop === true;
    const absoluteTime = playbackController.getAbsoluteTime();
    const cycleIndex = loop ? Math.floor(absoluteTime / duration) : 0;
    const localTime = loop
      ? absoluteTime - cycleIndex * duration
      : Math.min(Math.max(playbackController.getTime(), 0), Math.max(0, duration));
    const driveSample = track === null ? null : samplePreviewDrive(track, localTime);
    const driveBase: [number, number] = track === null || !loop
      ? [0, 0]
      : [cycleIndex * track.cycleDisplacement[0], cycleIndex * track.cycleDisplacement[1]];
    const driveOffset: [number, number] | null = driveSample === null
      ? null
      : [driveBase[0] + driveSample.displacement[0], driveBase[1] + driveSample.displacement[1]];
    const motion = resolvePreviewMotion({ driveOffset });
    const worldOffset = motion.worldOffset;

    playbackController.setPreviewOffset(worldOffset[0], worldOffset[1]);
    // Follow in every mode. A clip switch resets the holder to the origin; the camera has to
    // carry that jump too, otherwise the new character starts off-screen.
    this.stage.setCameraFollow(true);
    this.stage.setGroundOffset(
      motion.source === "none" ? 0 : Math.round(worldOffset[0]),
      motion.source === "none" ? 0 : Math.round(worldOffset[1]),
    );

    // The body-speed arrow reads the replay velocity, not a frame difference: pausing the preview
    // must not hide the speed the CBL rows actually sustain. A root-motion clip has no replay, so
    // it falls back to the measured root velocity.
    let bodyVelocity: [number, number] | null = driveSample?.velocity ?? null;
    if (bodyVelocity === null && this.driveAnalysis !== null && this.driveAnalysis.rootMotionDetected === "root-motion") {
      const rootVelocity = interpolateVec3(this.driveAnalysis.series.rootVelocity, this.driveAnalysis.series, localTime);
      bodyVelocity = [rootVelocity[0], rootVelocity[1]];
    }

    if (motion.source === "none") {
      return {
        worldOffset,
        bodyVelocity,
        bodyMotionKey: "none",
      };
    }
    const groundTravelBetween = (fromTime: number, toTime: number): [number, number] | null => {
      if (track === null) return null;
      const travel = previewDriveDisplacementBetween(track, fromTime, toTime);
      return travel === null ? null : [-travel[0], -travel[1]];
    };
    const bodyOffsetAt = (time: number): [number, number] | null => {
      if (track === null) return null;
      const sample = samplePreviewDrive(track, time);
      return sample === null
        ? null
        : [driveBase[0] + sample.displacement[0], driveBase[1] + sample.displacement[1]];
    };
    return {
      worldOffset,
      bodyVelocity,
      groundTravelBetween,
      bodyOffsetAt,
      bodyMotionKey: motion.source + ":" + this.driveTrackRevision + ":" + cycleIndex,
    };
  }

  /** Size the ground from the analyzed root travel so long clips do not leave the grid. */
  private updateTravelExtent(analysis: AnalysisResult | null): void {
    if (analysis === this.lastTravelAnalysis) return;
    this.lastTravelAnalysis = analysis;
    if (analysis === null) {
      this.stage.setTravelExtent(0);
      return;
    }
    const series = analysis.series;
    const step = Math.max(1, Math.floor(series.sampleCount / 240));
    let furthestM = 0;
    for (let index = 0; index < series.sampleCount; index += step) {
      const x = series.rootPosition[index * 3] ?? 0;
      const y = series.rootPosition[index * 3 + 1] ?? 0;
      const radius = Math.hypot(x, y);
      if (radius > furthestM) furthestM = radius;
    }
    this.stage.setTravelExtent(furthestM * 2.2 + 6);
  }

  /** Project the labels after the camera settles, so they do not lag the follow motion. */
  private updateDebugLabels(): void {
    const camera = this.stage.camera;
    camera.updateMatrixWorld();
    const canvas = this.stage.renderer.domElement;
    this.labelLayer.update(
      projectDebugLabels(this.pendingLabels, camera, canvas.clientWidth, canvas.clientHeight),
    );
  }

  /** True while the render loop is running, used by tests and diagnostics. */
  isRunning(): boolean {
    return !this.disposed && this.stage.isRunning();
  }

  /** Release the renderer and every listener. The asset stays in its runtime. */
  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.stage.setFrameHandler(null);
    this.stage.setPostFrameHandler(null);
    for (const dispose of this.disposeFns) dispose();
    this.disposeFns.length = 0;
    this.debugPreview.dispose();
    this.labelLayer.dispose();
    playbackController.holder.removeFromParent();
    this.stage.dispose();
  }
}
