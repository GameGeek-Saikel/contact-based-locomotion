import * as THREE from "three";
import type { AnalysisResult } from "../../types/analysis";
import type { DebugPreviewKey } from "../../types/debug";
import type { LocomotionProfile } from "../../types/profile";
import type { RigMapping } from "../../types/rig";
import { DriveImpulsePreview } from "./impulseOverlay";
import { FootTrajectoryPreview } from "./footTrajectoryOverlay";
import { InitialContactDecalPreview } from "./initialContactDecals";
import { OriginalAnimationGhost } from "./originalAnimationGhost";
import { PenetrationOverlay } from "./penetrationOverlay";
import { SlipTrajectoryPreview } from "./slipTrajectoryOverlay";
import { BodyVelocityPreview } from "./bodyVelocityOverlay";
import type { DebugLabel } from "./debugLabels";

/** Everything the debug previews read for one frame. */
export interface DebugPreviewFrame {
  previews: Record<DebugPreviewKey, boolean>;
  analysis: AnalysisResult | null;
  clipName: string | null;
  loop: boolean;
  time: number;
  profile: LocomotionProfile;
  activeAnimationId: string | null;
  modelHeightM: number | null;
  assetRoot: THREE.Object3D | null;
  assetClips: readonly THREE.AnimationClip[];
  assetRevision: number;
  /** Mapped foot/toe bones used to select the posed foot mesh for touchdown projection. */
  rigMapping: RigMapping;
  /** World XY offset of the CBL replay character at this frame, m. */
  worldOffset?: [number, number] | null;
  /** CBL replay ground travel between two playback times, including the loop seam. */
  groundTravelBetween?: (fromTime: number, toTime: number) => [number, number] | null;
  /** CBL replay horizontal body velocity at this frame, world XY, m/s. */
  bodyVelocity?: readonly [number, number] | null;
  /** World model center, matching the model-direction axes anchor. */
  modelCenterM?: [number, number, number] | null;
  /** Drawing-buffer CSS size, used by screen-space-width preview lines. */
  viewSize?: readonly [number, number] | null;
  /** CBL replay world offset of the character at one authored clip time, m. */
  bodyOffsetAt?: (time: number) => [number, number] | null;
  /** Identity of the offset track, so the trajectory rebuilds when the replay changes. */
  bodyMotionKey?: string;
  /** Project penetration threshold; only deeper fragments are shown in red. */
  penetrationToleranceM: number;
}

/** Owns the seven debug preview layers and feeds each one the data it needs. */
export class DebugPreviewOverlay {
  /** World-space overlays; the original-animation ghost attaches under the character holder. */
  readonly group = new THREE.Group();
  private readonly initialContact = new InitialContactDecalPreview();
  private readonly footTrajectory = new FootTrajectoryPreview();
  private readonly slipTrajectory = new SlipTrajectoryPreview();
  private readonly penetration = new PenetrationOverlay();
  private readonly impulse = new DriveImpulsePreview();
  private readonly bodyVelocity = new BodyVelocityPreview();
  private readonly ghost: OriginalAnimationGhost;

  constructor(holder: THREE.Object3D) {
    this.group.name = "debug-preview-overlays";
    this.group.add(
      this.initialContact.group,
      this.footTrajectory.group,
      this.slipTrajectory.group,
      this.penetration.group,
      this.impulse.group,
      this.bodyVelocity.group,
    );
    this.ghost = new OriginalAnimationGhost(holder);
  }

  update(frame: DebugPreviewFrame): DebugLabel[] {
    this.initialContact.update(frame.previews.initialContactDecal, frame.analysis, {
      modelHeightM: frame.modelHeightM,
      assetRoot: frame.assetRoot,
      assetClips: frame.assetClips,
      assetRevision: frame.assetRevision,
      clipName: frame.clipName,
      rigMapping: frame.rigMapping,
      time: frame.time,
      worldOffset: frame.worldOffset,
      groundTravelBetween: frame.groundTravelBetween,
    });
    this.footTrajectory.update(
      frame.previews.footTrajectory,
      frame.analysis,
      frame.modelHeightM,
      frame.bodyMotionKey ?? "",
      frame.bodyOffsetAt,
    );
    const labels: DebugLabel[] = [];
    labels.push(...this.slipTrajectory.update(
      frame.previews.slipTrajectory,
      frame.analysis,
      frame.time,
      frame.bodyMotionKey ?? "",
      frame.bodyOffsetAt,
      frame.viewSize,
    ));
    this.penetration.update(
      frame.previews.floorPenetration,
      frame.assetRoot,
      frame.assetRevision,
      frame.penetrationToleranceM,
    );
    labels.push(...this.impulse.update(
      frame.previews.driveImpulse,
      frame.analysis,
      frame.time,
      frame.profile,
      frame.activeAnimationId,
      frame.worldOffset ?? [0, 0],
    ));
    labels.push(...this.bodyVelocity.update(
      frame.previews.bodyVelocity,
      frame.modelCenterM ?? null,
      frame.bodyVelocity ?? null,
    ));
    // The ghost overlays the CBL replay character: the preview has one body track, so the ghost
    // differs from the character only by its pose.
    this.ghost.setWorldOffset(0, 0);
    this.ghost.update(
      frame.previews.originalAnimation,
      frame.assetRoot,
      frame.assetRevision,
      frame.assetClips,
      frame.clipName,
      frame.loop,
      frame.time,
    );
    return labels;
  }

  /** Release every preview resource. The live asset geometry stays owned by the asset runtime. */
  dispose(): void {
    this.initialContact.dispose();
    this.footTrajectory.dispose();
    this.slipTrajectory.dispose();
    this.penetration.dispose();
    this.impulse.dispose();
    this.bodyVelocity.dispose();
    this.ghost.dispose();
    this.group.removeFromParent();
  }
}
