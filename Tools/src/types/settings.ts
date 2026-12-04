import type { LoopMode, RootMotionMode } from "./common";
import type { UpAxis } from "./asset";

/** Settings that change how the analysis samples and classifies the clip. */
export interface AnalysisSettings {
  /** Displayed and used in force estimation, m/s². */
  gravityMps2: number;
  /** Probe height at or below this counts as touching the world ground plane, m. */
  contactHeightToleranceM: number;
  /** Sole depth below the ground plane above which the analysis reports penetration, m. */
  penetrationToleranceM: number;
  /** Consecutive samples required to enter or leave contact. */
  contactMinFrames: number;
  /** Exit threshold multiplier applied to the entry thresholds. */
  contactExitFactor: number;
  /** Both probes must touch for a force-bearing plant, or either probe for visual grounding. */
  contactMode: "both" | "any";
  /** Sampling rate of the analysis, Hz. */
  sampleRateHz: number;
  /** Moving-average window applied to velocities and accelerations, samples. */
  smoothingFrames: number;
  /** Slip distance above which a contact counts as sliding, m. */
  slipThresholdM: number;
  /** Multiplier applied to the loaded model, meters per source unit. */
  unitScale: number;
  /** Axis the model is rotated from. The scene is always Z-up (+X forward, +Y right, +Z up). */
  upAxis: UpAxis;
  /** Root motion handling for the analysis and the preview. */
  rootMotionMode: RootMotionMode;
}

/** Project tuning values copied from the CBL project. They drive the load checks only. */
export interface TuningSettings {
  /** Static friction coefficient of the project medium. */
  muStatic: number;
  /** Kinetic friction coefficient of the project medium. */
  muKinetic: number;
  /** Fixed physics tick rate, Hz. */
  tickRateHz: number;
  /** Speed below which the ladder returns to rest, m/s. */
  stopSpeedMps: number;
  /** Walkable step height, m. */
  maxStepHeightM: number;
  /** Walkable slope limit, degrees. */
  maxSlopeDeg: number;
  /** Project slip limit that releases the contact anchor, m. */
  slipLimitM: number;
}

/** Preview-only settings. They never reach the analysis or the profile file. */
export interface PreviewSettings {
  /** Scale applied to displayed root motion, 1 = authored. */
  rootMotionScale: number;
  /** Playback speed multiplier for the preview. */
  clipPlaybackScale: number;
  /** Vertical offset applied to the character in the preview, m. */
  pelvisOffsetM: number;
  /** Show the world-origin reference axes in the preview. */
  showWorldAxes: boolean;
  /** Show the model-center direction axes in the preview. */
  showModelAxes: boolean;
  /** Ground grid cell size in meters. */
  gridCellSizeM: number;
  /** Show the ground grid. */
  showGroundGrid: boolean;
  /** Use an orthographic free camera instead of a perspective one. */
  orthographicView: boolean;
  /** Render the character with flat, unlit shading. */
  unlitRendering: boolean;
  /** Show the character skeleton. */
  showBones: boolean;
}

/** Playback configuration that survives analysis and clip switches. */
export interface PlaybackSettings {
  loopMode: LoopMode;
  speed: number;
  /** 1 = forward, -1 = backward. */
  direction: 1 | -1;
  /** Frame rate used by frame stepping and timecode, Hz. */
  frameRate: number;
}

/** Designer-facing jump reference. It is not part of the CBL profile. */
export interface JumpDesign {
  heightM: number;
  takeoffSpeedMps: number;
  airControl: number;
  coyoteTimeS: number;
  jumpBufferS: number;
}

/** Designer-facing gait reference values that are not CBL profile fields. */
export interface GaitDesign {
  /** Maximum sole height during swing, m. */
  maxFootLiftM: number;
  /** Clearance the swing foot keeps above the ground, m. */
  footClearanceM: number;
}

/** Designer-facing foot and grounding reference values. */
export interface FootDesign {
  /** Contact threshold offset added to each foot, m. */
  leftContactOffsetM: number;
  rightContactOffsetM: number;
}

/** Everything the parameter panel can reference that is neither profile nor analysis. */
export interface DesignReferences {
  gait: GaitDesign;
  jump: JumpDesign;
  foot: FootDesign;
}

/** Defaults. Every value is also exposed in the UI; nothing here is a hidden constant. */
export function createDefaultAnalysisSettings(): AnalysisSettings {
  return {
    gravityMps2: 9.81,
    contactHeightToleranceM: 0.005,
    penetrationToleranceM: 0,
    contactMinFrames: 2,
    contactExitFactor: 1,
    contactMode: "any",
    sampleRateHz: 120,
    smoothingFrames: 5,
    slipThresholdM: 0.08,
    unitScale: 1,
    upAxis: "Y",
    rootMotionMode: "auto",
  };
}

export function createDefaultTuningSettings(): TuningSettings {
  return {
    muStatic: 1,
    muKinetic: 0.9,
    tickRateHz: 60,
    stopSpeedMps: 0.05,
    maxStepHeightM: 0.45,
    maxSlopeDeg: 45,
    slipLimitM: 0.08,
  };
}

export function createDefaultPreviewSettings(): PreviewSettings {
  return {
    rootMotionScale: 1,
    clipPlaybackScale: 1,
    pelvisOffsetM: 0,
    showWorldAxes: true,
    showModelAxes: false,
    gridCellSizeM: 0.5,
    showGroundGrid: true,
    orthographicView: false,
    unlitRendering: false,
    showBones: false,
  };
}

export function createDefaultPlaybackSettings(): PlaybackSettings {
  return { loopMode: "loop", speed: 1, direction: 1, frameRate: 30 };
}

export function createDefaultDesignReferences(): DesignReferences {
  return {
    gait: { maxFootLiftM: 0.3, footClearanceM: 0.03 },
    jump: { heightM: 0.6, takeoffSpeedMps: 3.4, airControl: 0.3, coyoteTimeS: 0.1, jumpBufferS: 0.12 },
    foot: { leftContactOffsetM: 0, rightContactOffsetM: 0 },
  };
}
