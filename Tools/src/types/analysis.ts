import type { ClipRole, Confidence, Foot } from "./common";
import type { BoneSlot, SoleReport } from "./rig";

/** Algorithm version. Bump when a change can move a metric. Exported with every result. */
export const ALGORITHM_VERSION = "cbl-analyzer/1.11.0";

/** Fixed per-sample series for one foot. */
export interface FootSeries {
  /** World-space sole position, 3 floats per sample. */
  position: Float32Array;
  /** Horizontal speed of the sole point, m/s. */
  speed: Float32Array;
  /** Height of the sole point above the world ground plane at Z = 0, m. */
  height: Float32Array;
  /** 1 while the foot is in contact. */
  contact: Uint8Array;
  /** Accumulated horizontal slip since the contact started, m. */
  slipDistance: Float32Array;
  /**
   * Packed sole sample points, sampleCount * solePointCount * 3. Optional for fixtures and
   * synthetic analyses; when present, preview slip is measured on the visible sole instead of
   * the single calibrated probe.
   */
  solePoints?: Float32Array;
  /** Sole points stored per foot per sample. */
  solePointCount?: number;
  /** World-space heel probe position, 3 floats per sample. */
  heelProbe?: Float32Array;
  /** World-space toe/ball probe position, 3 floats per sample. */
  toeProbe?: Float32Array;
  /**
   * World XY velocity of the most nearly planted grounded sole point, 2 floats per sample, m/s.
   *
   * This is the foot's translation witness: the pose yaw of the foot is removed, so a foot that
   * pivots in place reports no translation and a rolling foot reports its contact point. Optional
   * for fixtures; the generator falls back to the foot position when it is absent.
   */
  pivotVelocity?: Float32Array;
  /** Yaw rate of the foot about the world +Z axis, rad/s, one per sample. */
  yawRate?: Float32Array;
}

/** Per-sample series used by the readouts and the charts. */
export interface AnalysisSeries {
  sampleRate: number;
  sampleCount: number;
  /** Sample times in seconds, length = sampleCount. */
  times: Float32Array;
  /** Horizontal root position in world XY with Z = 0, 3 floats per sample. */
  rootPosition: Float32Array;
  /** Root velocity, m/s. */
  rootVelocity: Float32Array;
  /**
   * Hips world position, 3 floats per sample. This is the model center the CBL drive acts at:
   * it does not shift with the arms or the swinging leg, unlike the COM, and unlike the root it is
   * not pinned to the floor. Optional for fixtures that only exercise the analyzer.
   */
  hipsPosition?: Float32Array;
  /** Hips velocity, m/s, derived with the same smoothing as the COM. */
  hipsVelocity?: Float32Array;
  /** Hips acceleration, m/s². */
  hipsAcceleration?: Float32Array;
  /** Root acceleration, m/s². */
  rootAcceleration: Float32Array;
  /** Root yaw in radians around the studio +Z axis. */
  rootYaw: Float32Array;
  /** Root yaw rate, rad/s. */
  rootYawRate: Float32Array;
  /** Center of mass position, m. */
  comPosition: Float32Array;
  comVelocity: Float32Array;
  comAcceleration: Float32Array;
  feet: Record<Foot, FootSeries>;
  /** Estimated ground reaction force, N, 3 floats per sample. */
  grf: Float32Array;
  /** Required friction coefficient, unitless: |F_h| / (m g / grounded feet) on the CBL plant load. */
  frictionRequired: Float32Array;
  /** Support polygon area, m². */
  supportArea: Float32Array;
  /**
   * Convex hull of the contact points at each sample, at most 8 vertices of 3 floats each,
   * in the series coordinate space with Z = 0. Samples with fewer than 3 valid vertices are
   * degenerate and must not be drawn as a polygon.
   */
  supportHull: Float32Array;
  /** Valid hull vertex count per sample, 0..8. */
  supportHullCount: Uint8Array;
  /** 1 when the center-of-mass projection leaves the support polygon. */
  comOutsideSupport: Uint8Array;
}

/** One detected foot contact. */
export interface ContactInterval {
  foot: Foot;
  startTime: number;
  endTime: number;
  durationS: number;
  startIndex: number;
  endIndex: number;
  /** Mean sole height during the interval, m. */
  meanHeightM: number;
  /** Total horizontal travel of the sole during the interval, m. */
  slipDistanceM: number;
  /** Largest horizontal sole speed during the interval, m/s. */
  maxSlipSpeedMps: number;
  /** True when the slip stays under the configured threshold. */
  stable: boolean;
  /**
   * World XY velocity of the contact point that stays pinned, m/s.
   *
   * The fit differences the actual contact probe inside this interval and keeps the dominant
   * phase with a least-median-of-squares pass. A centroid chord is deliberately not used: a
   * rolling foot rotates about its contact point, so the centroid arcs and under-reports the
   * treadmill on backward and strafe plants.
   */
  pinVelocity?: [number, number];
  /** Median residual of the contact-point frame velocities around {@link pinVelocity}, m/s. */
  pinResidualMps?: number;
  /** True when enough contact frames constrained the contact-point velocity. */
  pinValid?: boolean;
  /**
   * Median foot yaw rate during the plant, rad/s. A yawing foot twists on the ground; that is a
   * rotation, not a linear displacement, so no contact impulse can remove it.
   */
  yawRateRadS?: number;
  /** Net foot yaw during the plant, rad. */
  yawRad?: number;
  /**
   * Loop clips only: both fragments of one stance that crosses the clip boundary share this id.
   * The fragment that ends at the clip end carries the real touchdown; the fragment that starts at
   * the clip start is its continuation into the next loop.
   */
  loopWrapGroup?: string;
  /** True for the loop continuation at the clip start; its touchdown is in the previous cycle. */
  loopWrapContinuation?: boolean;
}

/** Kind of event the timeline can mark. */
export type GaitEventKind =
  | "contact-start"
  | "contact-end"
  | "double-support"
  | "flight"
  | "jump-takeoff"
  | "jump-land"
  | "cycle"
  | "turn";

/** One event on the timeline. */
export interface GaitEvent {
  kind: GaitEventKind;
  time: number;
  /** Which foot the event belongs to, when it is one-sided. */
  foot?: Foot;
  label: string;
}

/** Center-of-mass segment weights. Fixed, documented, and shown in the UI. */
export interface ComWeights {
  /** Fraction assigned to each matched bone group; groups sum to 1. */
  hips: number;
  spine: number;
  head: number;
  arms: number;
  thighs: number;
  calves: number;
  feet: number;
}

/** Fixed COM model used by the analysis. */
export const COM_WEIGHTS: ComWeights = {
  hips: 0.2,
  spine: 0.22,
  head: 0.16,
  arms: 0.12,
  thighs: 0.14,
  calves: 0.14,
  feet: 0.02,
};

/** Root-motion and speed metrics. */
export interface RootMetrics {
  /** Horizontal displacement over the clip, m. */
  horizontalDisplacementM: number | null;
  /** Signed horizontal displacement along the travel direction, m. */
  forwardDisplacementM: number | null;
  meanSpeedMps: number | null;
  medianSpeedMps: number | null;
  p95SpeedMps: number | null;
  maxSpeedMps: number | null;
  /** Largest positive horizontal acceleration, m/s². */
  maxAccelerationMps2: number | null;
  /** Largest negative horizontal acceleration magnitude, m/s². */
  maxDecelerationMps2: number | null;
  meanAccelerationMps2: number | null;
  /** Largest absolute yaw rate, rad/s. */
  maxYawRateRadS: number | null;
  meanYawRateRadS: number | null;
  /** Direction of travel in world XY, or null when there is no displacement. */
  travelDirection: [number, number] | null;
}

/** Contact and stance metrics. */
export interface ContactMetrics {
  leftCount: number;
  rightCount: number;
  leftContactTimeS: number;
  rightContactTimeS: number;
  /** Contact time divided by clip duration, per foot. */
  leftStanceRatio: number | null;
  rightStanceRatio: number | null;
  /** Time with both feet down, s. */
  doubleSupportS: number;
  /** Time with neither foot down, s. */
  flightS: number;
  /** Fraction of samples with at least one contact. */
  groundedRatio: number;
}

/** Gait metrics. */
export interface GaitMetrics {
  /** Steps per minute, from mean spacing between contact starts. */
  stepFrequencySpm: number | null;
  /** Full cycles per minute, from the same events. */
  cycleFrequencyCpm: number | null;
  /** Two consecutive steps of the same foot, m. */
  strideLengthM: number | null;
  /** One step, m. */
  stepLengthM: number | null;
  /** Which definition produced the stride; shown with the value. */
  strideSource: "root-motion" | "in-place-estimate" | "unavailable";
  /** Support phase fraction used by the reach estimate. */
  stanceRatio: number | null;
  /** Absolute stance duration difference between feet, s. */
  stanceDurationDeltaS: number | null;
  /** Absolute step length difference between feet, m. */
  stepLengthDeltaM: number | null;
  /** Phase offset between the feet, fraction of the cycle. */
  phaseOffset: number | null;
}

/** Foot metrics. */
export interface FootMetrics {
  maxFootLiftM: number | null;
  /** Mean sole height while in contact, m. */
  contactHeightMeanM: number | null;
  contactHeightP95M: number | null;
  /** Largest slip distance over all contacts, m. */
  maxSlipDistanceM: number | null;
  /** Total slip distance over all contacts, m. */
  totalSlipDistanceM: number | null;
  /** Slip distance divided by stride length. */
  slipRatio: number | null;
  /** Largest slip speed, m/s. */
  maxSlipSpeedMps: number | null;
  /** Foot clearance over the world ground plane, m. */
  minClearanceM: number | null;
  /** Largest net foot yaw inside one plant, degrees. Null without yaw samples. */
  maxContactYawDeg: number | null;
  /** Largest median foot yaw rate inside one plant, deg/s. Null without yaw samples. */
  maxContactYawRateDegS: number | null;
}

/** Center-of-mass metrics. */
export interface ComMetrics {
  heightMinM: number | null;
  heightMaxM: number | null;
  heightMeanM: number | null;
  /** Largest COM acceleration magnitude, m/s². */
  maxAccelerationMps2: number | null;
  /** Fraction of samples with the COM projection outside the support polygon. */
  outsideSupportRatio: number | null;
}

/** Estimated force metrics. Never presented as measured. */
export interface ForceMetrics {
  maxVerticalGrfN: number | null;
  meanVerticalGrfN: number | null;
  maxResultantGrfN: number | null;
  maxFrictionRequired: number | null;
  meanFrictionRequired: number | null;
  /** Largest required friction over grounded samples only, on the CBL plant load. */
  maxFrictionRequiredGrounded: number | null;
}

/** Jump metrics. Every field is null when no jump is detected. */
export interface JumpMetrics {
  detected: boolean;
  takeoffTimeS: number | null;
  landTimeS: number | null;
  flightTimeS: number | null;
  peakComHeightM: number | null;
  jumpHeightM: number | null;
  takeoffSpeedMps: number | null;
}

/** Timings of one analysis run. */
export interface AnalysisTimings {
  samplingMs: number;
  processingMs: number;
  totalMs: number;
  sampledFrames: number;
  /** True when the post-processing ran in a worker. */
  usedWorker: boolean;
}

/** One grounded warning, mapped to a stable code. */
export type AnalysisWarningCode =
  | "missing-bones"
  | "no-stable-contact"
  | "foot-penetration"
  | "contact-slip"
  | "contact-yaw"
  | "com-outside-support"
  | "acceleration-spike"
  | "friction-high"
  | "clip-too-short"
  | "in-place-clip"
  | "root-motion-mismatch"
  | "sample-spike"
  | "unit-scale-suspect"
  | "degenerate-skeleton";

/** One analysis warning. */
export interface AnalysisWarning {
  code: AnalysisWarningCode;
  severity: "error" | "warn" | "info";
  message: string;
  detail?: string;
  /** Time range in seconds, when the warning is localized. */
  timeRange?: [number, number];
}

/** Confidence of the whole analysis. */
export interface AnalysisConfidence {
  level: Confidence;
  reasons: string[];
}

/** All metrics of one run, grouped the way the UI reads them. */
export interface AnalysisMetrics {
  durationS: number;
  sampleCount: number;
  effectiveSampleRateHz: number;
  root: RootMetrics;
  contact: ContactMetrics;
  gait: GaitMetrics;
  foot: FootMetrics;
  com: ComMetrics;
  force: ForceMetrics;
  jump: JumpMetrics;
}

/** A flat readout row for the metrics table. The order is the display order. */
export interface MetricReadout {
  id: string;
  /** Localized group label used to group the rows. */
  group: string;
  label: string;
  /** Formatted value, or "N/A". */
  display: string;
  /** Raw value for sorting and suggestions; null when N/A. */
  value: number | null;
  unit: string;
  /** How the value is computed and what limits it. */
  definition: string;
  /** Extra caveat, for example an estimate. */
  note?: string;
}

/** How a clip behaves at its ends. */
export type ClipLoopMode = "loop" | "once";

/** Where the effective loop mode came from. */
export type ClipLoopSource = "auto" | "manual";

/** Measurements the automatic loop classifier weighed. */
export interface ClipLoopFeatures {
  /** Pose distance across the seam divided by the clip pose amplitude; 0 is seamless. */
  poseRangeRatio: number | null;
  /** Pose distance across the seam divided by the median per-frame pose distance. */
  poseStepRatio: number | null;
  /** Absolute root yaw change across the seam, degrees. */
  rootYawDeltaDeg: number | null;
  /** Difference between start and end root horizontal speed, relative to the faster one. */
  rootSpeedChangeRatio: number | null;
  /** Strongest normalized autocorrelation of a foot-height signal, 0..1. */
  periodicity: number | null;
  /** Approximate number of gait periods the clip covers. */
  cycles: number | null;
  /** Most ground-contact runs that finish before the clip end on one foot. */
  completedContactRuns: number | null;
  /** Whether a foot touches the ground at both clip ends. */
  boundaryGrounded: "both" | "one" | "neither" | null;
  /** Difference between the two boundary foot heights, relative to the foot's motion range. */
  boundaryHeightRatio: number | null;
  /** Largest foot-height range in the clip, m. */
  footMotionRangeM: number | null;
  /** Weak name token hint. It never decides the mode on its own. */
  nameHint: "loop" | "once" | "none";
  durationS: number;
}

/** Automatic loop/one-shot classification and the manual correction applied to it. */
export interface ClipLoopClassification {
  /** Effective mode after the manual override. */
  mode: ClipLoopMode;
  /** Classifier mode before the manual override. */
  autoMode: ClipLoopMode;
  source: ClipLoopSource;
  /** Confidence of the effective mode. */
  confidence: Confidence;
  /** Automatic score, -1 (one-shot) to +1 (loop). */
  score: number;
  /** One-sentence reason for the effective mode. */
  reason: string;
  /** Short evidence lines for the hover tip. */
  evidence: string[];
  features: ClipLoopFeatures;
}

/** The full result of one analysis run. */
export interface AnalysisResult {
  clipName: string;
  clipRole: ClipRole;
  /** Loop versus one-shot classification used by this run. */
  loop: ClipLoopClassification;
  status: "ok" | "partial" | "failed";
  /** Set when the status is not ok. */
  statusReason?: string;
  metrics: AnalysisMetrics;
  readouts: MetricReadout[];
  series: AnalysisSeries;
  contacts: ContactInterval[];
  events: GaitEvent[];
  warnings: AnalysisWarning[];
  confidence: AnalysisConfidence;
  missingBones: BoneSlot[];
  sole: SoleReport;
  rootMotionDetected: "root-motion" | "in-place";
  /**
   * World-space horizontal velocity of the ground the planted feet follow, m/s.
   * Root-motion clips use [0, 0]; in-place clips use the measured virtual ground and null
   * when the support phase cannot constrain it.
   */
  groundVelocity: [number, number] | null;
  /**
   * True when {@link groundVelocity} was refined from the contact-mean probe speed rather than
   * read directly from the pin cluster. The generator must reuse that floor instead of re-solving.
   */
  groundVelocityRefined?: boolean;
  timings: AnalysisTimings;
  algorithmVersion: string;
  /** Hash of the settings and mapping the run used, for staleness detection. */
  settingsHash: string;
}

/** Progress reported while an analysis runs. */
export interface AnalysisProgress {
  phase: "preparing" | "sampling" | "processing" | "assembling" | "done";
  /** 0..1 */
  ratio: number;
  message: string;
}
