/**
 * Loop versus one-shot classification for one clip.
 *
 * The clip name is only a weak hint. The classifier prefers motion evidence: whether the pose
 * across the seam continues the motion rather than jumping to a different pose, whether the root
 * yaw and speed are continuous, whether the feet return to the same phase, and whether the ground
 * contact pattern is periodic. A manual override wins and is reported separately from the
 * automatic mode.
 */

import type { ClipLoopClassification, ClipLoopFeatures, ClipLoopMode, ContactInterval } from "../../types/analysis";
import type { Foot } from "../../types/common";
import { FEET } from "../../types/common";
import { t } from "../../i18n";

/** A keyframe track the classifier can read without a Three.js dependency. */
export interface ClipTrackLike {
  name: string;
  times: ArrayLike<number>;
  getValueSize(): number;
  /** Linear evaluation is enough to measure the seam ratio. */
  InterpolantFactoryMethodLinear(result?: unknown): { evaluate(time: number): ArrayLike<number> };
}

/** Inputs of the automatic loop classification. */
export interface ClassifyClipLoopInput {
  clipName: string;
  durationS: number;
  tracks: readonly ClipTrackLike[];
  rootPosition: Float32Array;
  rootYaw: Float32Array;
  feet: Record<Foot, { height: Float32Array; position: Float32Array }>;
  sampleCount: number;
  /** Root bone name, used to ignore its translation track when judging pose continuity. */
  rootBoneName: string | null;
  /** Contact entry tolerance used only for the boundary ground state. */
  groundToleranceM: number;
  /** Weak binding metadata from the demo set; the motion evidence outvotes it. */
  metadataHint?: boolean | null;
  /** User override; null or undefined means automatic. */
  override?: ClipLoopMode | null;
}

/** Lowest sole height per sample from the packed sole points. */
export function footHeightSeries(
  solePoints: Float32Array,
  pointCount: number,
  sampleCount: number,
): Float32Array {
  const points = Math.max(1, pointCount);
  const heights = new Float32Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    let minimum = Number.POSITIVE_INFINITY;
    for (let point = 0; point < points; point += 1) {
      const height = solePoints[(index * points + point) * 3 + 2];
      if (height !== undefined && height < minimum) minimum = height;
    }
    heights[index] = Number.isFinite(minimum) ? minimum : 0;
  }
  return heights;
}

/** One logical stance: a normal contact or the two fragments that cross a loop boundary. */
export interface LogicalContact {
  foot: Foot;
  /** Fragment that carries the real touchdown and the contact row. */
  anchor: ContactInterval;
  /** All fragments, anchor first. */
  fragments: ContactInterval[];
  /** Total stance duration, including both wrapped fragments, s. */
  durationS: number;
  /** End time in clip time after wrapping, s. Equals anchor.endTime for a normal stance. */
  endTime: number;
  /** True when the fragments cross the clip boundary. */
  wrapped: boolean;
}

/** Number of pose samples used to measure seam continuity. */
const POSE_SAMPLES = 33;
/** Quaternion motion below this angle is treated as a static track, degrees. */
const QUATERNION_STATIC_DEG = 2;
/**
 * Vector motion below this distance is treated as a static track, track units. Bone-local
 * translations are constant on a normal rig; a millimetre of finger or calf jitter must not
 * outvote the rotation seam in the per-track median, so the floor is a centimetre.
 */
const VECTOR_STATIC = 0.02;
/** Shortest periodic lag considered, s. */
const MIN_PERIOD_S = 0.12;
/** A period must repeat at least this many times to count as loop evidence. */
const MIN_PERIODIC_CYCLES = 1.5;

/** Loop-family tokens. Longer, more specific once tokens take precedence. */
const LOOP_TOKENS = [
  "loop",
  "cycle",
  "idle",
  "walk",
  "run",
  "jog",
  "sprint",
  "strafe",
  "trot",
  "gallop",
  "swim",
  "fly",
  "hover",
  "breathe",
] as const;

/** One-shot and transition-family tokens. */
const ONCE_TOKENS = [
  "enter",
  "exit",
  "start",
  "stop",
  "end",
  "transition",
  "jump",
  "land",
  "fall",
  "turn",
  "attack",
  "hit",
  "death",
  "die",
  "getup",
  "vault",
  "climb",
  "dodge",
  "roll",
  "equip",
  "reload",
  "open",
  "close",
  "pickup",
  "throw",
  "kick",
  "punch",
  "wave",
  "emote",
  "taunt",
  "spawn",
  "stagger",
  "stumble",
  "block",
  "parry",
  "celebrate",
  "victory",
  "defeat",
  "intro",
  "outro",
] as const;

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

function clamp01(value: number): number {
  return clamp(value, 0, 1);
}

function median(values: readonly number[]): number | null {
  if (values.length === 0) return null;
  const sorted = [...values].sort((a, b) => a - b);
  const middle = Math.floor(sorted.length / 2);
  return sorted.length % 2 === 0
    ? ((sorted[middle - 1] ?? 0) + (sorted[middle] ?? 0)) / 2
    : (sorted[middle] ?? 0);
}

function angleDifferenceRadians(a: number, b: number): number {
  const delta = a - b;
  return Math.abs(Math.atan2(Math.sin(delta), Math.cos(delta)));
}

/** Split a clip name into lower-case tokens at separators and camel-case boundaries. */
function nameTokens(name: string): string[] {
  const separated = name
    .replace(/([a-z0-9])([A-Z])/g, "$1_$2")
    .replace(/([A-Z]+)([A-Z][a-z])/g, "$1_$2");
  return separated.toLowerCase().split(/[^a-z0-9]+/).filter((token) => token.length > 0);
}

/** Weak name hint. One-shot tokens win because transition names often also contain a gait word. */
export function loopNameHint(name: string): ClipLoopFeatures["nameHint"] {
  const tokens = nameTokens(name);
  const matches = (list: readonly string[]): boolean =>
    tokens.some((token) => list.some((word) => token === word || token.startsWith(word)));
  if (matches(ONCE_TOKENS)) return "once";
  if (matches(LOOP_TOKENS)) return "loop";
  return "none";
}

function trackIsQuaternion(track: ClipTrackLike): boolean {
  return track.name.endsWith(".quaternion") || track.getValueSize() === 4;
}

/** Angle between two quaternion values, degrees. */
function quaternionAngleDegrees(a: ArrayLike<number>, b: ArrayLike<number>): number {
  const ax = a[0] ?? 0;
  const ay = a[1] ?? 0;
  const az = a[2] ?? 0;
  const aw = a[3] ?? 1;
  const bx = b[0] ?? 0;
  const by = b[1] ?? 0;
  const bz = b[2] ?? 0;
  const bw = b[3] ?? 1;
  const aLength = Math.hypot(ax, ay, az, aw) || 1;
  const bLength = Math.hypot(bx, by, bz, bw) || 1;
  const dot = Math.abs(
    (ax * bx + ay * by + az * bz + aw * bw) / (aLength * bLength),
  );
  return (2 * Math.acos(clamp01(dot)) * 180) / Math.PI;
}

function vectorDistance(a: ArrayLike<number>, b: ArrayLike<number>, size: number): number {
  let sum = 0;
  for (let index = 0; index < size; index += 1) {
    const delta = (a[index] ?? 0) - (b[index] ?? 0);
    sum += delta * delta;
  }
  return Math.sqrt(sum);
}

function trackDistance(track: ClipTrackLike, a: ArrayLike<number>, b: ArrayLike<number>): number {
  return trackIsQuaternion(track) ? quaternionAngleDegrees(a, b) : vectorDistance(a, b, track.getValueSize());
}

/** Pose continuity across the seam from the animation tracks. */
function poseContinuity(
  tracks: readonly ClipTrackLike[],
  durationS: number,
  rootBoneName: string | null,
): { rangeRatio: number | null; stepRatio: number | null; movingTracks: number } {
  if (!(durationS > 0) || tracks.length === 0) return { rangeRatio: null, stepRatio: null, movingTracks: 0 };
  const rangeRatios: number[] = [];
  const stepRatios: number[] = [];
  let movingTracks = 0;
  for (const track of tracks) {
    if (track.times.length < 2) continue;
    // Root translation carries the travel of a root-motion loop; comparing its endpoints would
    // label every forward loop as a one-shot. Rotations still describe the root pose.
    if (rootBoneName !== null && track.name.startsWith(rootBoneName + ".") && track.getValueSize() !== 4) continue;
    let interpolant: { evaluate(time: number): ArrayLike<number> };
    try {
      interpolant = track.InterpolantFactoryMethodLinear();
    } catch {
      continue;
    }
    const values: ArrayLike<number>[] = [];
    for (let index = 0; index < POSE_SAMPLES; index += 1) {
      const time = (durationS * index) / (POSE_SAMPLES - 1);
      // The interpolant reuses one result buffer; copy it or every sample aliases the last one.
      values.push(Array.from(interpolant.evaluate(time)));
    }
    const first = values[0] as ArrayLike<number>;
    const last = values[values.length - 1] as ArrayLike<number>;
    const seam = trackDistance(track, first, last);
    let amplitude = 0;
    for (const value of values) amplitude = Math.max(amplitude, trackDistance(track, first, value));
    const staticThreshold = trackIsQuaternion(track) ? QUATERNION_STATIC_DEG : VECTOR_STATIC;
    if (amplitude <= staticThreshold) continue;
    movingTracks += 1;
    rangeRatios.push(seam / amplitude);
    const steps: number[] = [];
    for (let index = 1; index < values.length; index += 1) {
      steps.push(trackDistance(track, values[index - 1] as ArrayLike<number>, values[index] as ArrayLike<number>));
    }
    const typical = median(steps);
    const stepScale = typical !== null && typical > 1e-9 ? typical : amplitude / (POSE_SAMPLES - 1);
    if (stepScale > 1e-9) stepRatios.push(seam / stepScale);
  }
  return {
    rangeRatio: median(rangeRatios),
    stepRatio: median(stepRatios),
    movingTracks,
  };
}

/** Root horizontal speed at the first and last sample. */
function boundaryRootSpeeds(rootPosition: Float32Array, sampleCount: number, dt: number): {
  start: number;
  end: number;
} | null {
  if (sampleCount < 2 || !(dt > 0)) return null;
  const startSpeed = Math.hypot(
    (rootPosition[3] ?? 0) - (rootPosition[0] ?? 0),
    (rootPosition[4] ?? 0) - (rootPosition[1] ?? 0),
  ) / dt;
  const last = sampleCount - 1;
  const endSpeed = Math.hypot(
    (rootPosition[last * 3] ?? 0) - (rootPosition[(last - 1) * 3] ?? 0),
    (rootPosition[last * 3 + 1] ?? 0) - (rootPosition[(last - 1) * 3 + 1] ?? 0),
  ) / dt;
  return { start: startSpeed, end: endSpeed };
}

/** Normalized autocorrelation of one foot-height signal at the best lag. */
function footPeriodicity(
  heights: Float32Array,
  sampleCount: number,
  durationS: number,
): { correlation: number; cycles: number } | null {
  if (sampleCount < 8 || !(durationS > 0)) return null;
  let min = Number.POSITIVE_INFINITY;
  let max = Number.NEGATIVE_INFINITY;
  for (let index = 0; index < sampleCount; index += 1) {
    const value = heights[index] ?? 0;
    if (value < min) min = value;
    if (value > max) max = value;
  }
  if (!(max - min > 0.01)) return null;
  const mean = (max + min) / 2;
  const centered = new Float32Array(sampleCount);
  let total = 0;
  for (let index = 0; index < sampleCount; index += 1) {
    const value = (heights[index] ?? 0) - mean;
    centered[index] = value;
    total += value * value;
  }
  if (!(total > 1e-9)) return null;
  const rate = (sampleCount - 1) / durationS;
  const minLag = Math.max(2, Math.round(MIN_PERIOD_S * rate));
  const maxLag = Math.max(minLag, Math.floor((sampleCount - 1) / MIN_PERIODIC_CYCLES));
  let best = { correlation: 0, lag: 0 };
  for (let lag = minLag; lag <= maxLag; lag += 1) {
    let numerator = 0;
    let left = 0;
    let right = 0;
    const count = sampleCount - lag;
    if (count < sampleCount * 0.5) continue;
    for (let index = 0; index < count; index += 1) {
      const a = centered[index] ?? 0;
      const b = centered[index + lag] ?? 0;
      numerator += a * b;
      left += a * a;
      right += b * b;
    }
    if (left <= 1e-12 || right <= 1e-12) continue;
    const correlation = numerator / Math.sqrt(left * right);
    if (correlation > best.correlation) best = { correlation, lag };
  }
  if (best.lag <= 0 || best.correlation <= 0) return null;
  return { correlation: clamp01(best.correlation), cycles: durationS / (best.lag / rate) };
}

/** Strongest periodic foot signal. */
function bestPeriodicity(
  feet: Record<Foot, { height: Float32Array }>,
  sampleCount: number,
  durationS: number,
): { correlation: number; cycles: number } | null {
  let best: { correlation: number; cycles: number } | null = null;
  for (const foot of FEET) {
    const found = footPeriodicity(feet[foot].height, sampleCount, durationS);
    if (found === null) continue;
    if (best === null || found.correlation > best.correlation) best = found;
  }
  return best;
}

/** Ground-contact runs per foot, and the largest foot-height range. */
function contactPattern(
  feet: Record<Foot, { height: Float32Array }>,
  sampleCount: number,
  groundToleranceM: number,
): { completedRuns: number; motionRange: number } {
  const tolerance = Math.max(0.001, groundToleranceM);
  let completedRuns = 0;
  let motionRange = 0;
  for (const foot of FEET) {
    const heights = feet[foot].height;
    let running = false;
    let runLength = 0;
    let footMin = Number.POSITIVE_INFINITY;
    let footMax = Number.NEGATIVE_INFINITY;
    let completed = 0;
    for (let index = 0; index <= sampleCount; index += 1) {
      const height = index < sampleCount ? (heights[index] ?? 0) : Number.POSITIVE_INFINITY;
      if (index < sampleCount) {
        if (height < footMin) footMin = height;
        if (height > footMax) footMax = height;
      }
      const grounded = index < sampleCount && height <= tolerance;
      if (grounded) {
        running = true;
        runLength += 1;
        continue;
      }
      // A one-sample blip is probe noise, not a plant; count runs that end before the last sample.
      if (running && runLength >= 2 && index < sampleCount) completed += 1;
      running = false;
      runLength = 0;
    }
    completedRuns = Math.max(completedRuns, completed);
    if (Number.isFinite(footMin) && Number.isFinite(footMax)) {
      motionRange = Math.max(motionRange, footMax - footMin);
    }
  }
  return { completedRuns, motionRange };
}

function boundaryFeatures(
  feet: Record<Foot, { height: Float32Array }>,
  sampleCount: number,
  groundToleranceM: number,
): { grounded: ClipLoopFeatures["boundaryGrounded"]; heightRatio: number | null } {
  if (sampleCount < 2) return { grounded: null, heightRatio: null };
  const last = sampleCount - 1;
  const tolerance = Math.max(0.001, groundToleranceM);
  let groundedFirst = false;
  let groundedLast = false;
  let maxDifference = 0;
  let maxRange = 0;
  for (const foot of FEET) {
    const heights = feet[foot].height;
    const first = heights[0] ?? 0;
    const end = heights[last] ?? 0;
    if (first <= tolerance) groundedFirst = true;
    if (end <= tolerance) groundedLast = true;
    maxDifference = Math.max(maxDifference, Math.abs(first - end));
    let min = Number.POSITIVE_INFINITY;
    let max = Number.NEGATIVE_INFINITY;
    for (let index = 0; index < sampleCount; index += 1) {
      const value = heights[index] ?? 0;
      if (value < min) min = value;
      if (value > max) max = value;
    }
    maxRange = Math.max(maxRange, max - min);
  }
  const grounded: ClipLoopFeatures["boundaryGrounded"] =
    groundedFirst && groundedLast ? "both" : groundedFirst || groundedLast ? "one" : "neither";
  return {
    grounded,
    heightRatio: maxRange > 1e-6 ? maxDifference / maxRange : null,
  };
}

/** Combine the features into a -1..1 score; positive means loop. */
function scoreFeatures(
  features: ClipLoopFeatures,
  movingTracks: number,
  metadataHint: boolean | null,
): { score: number; evidence: string[] } {
  const evidence: string[] = [];
  let score = 0;
  if (features.nameHint === "loop") {
    score += 0.15;
    evidence.push(t("analysis-loop-name-loop"));
  } else if (features.nameHint === "once") {
    score -= 0.25;
    evidence.push(t("analysis-loop-name-once"));
  }
  if (metadataHint === true) score += 0.05;
  else if (metadataHint === false) score -= 0.08;
  // A seamless loop returns to its starting heading. A large seam yaw is a visible snap, and the
  // per-track median hides it because every non-root bone returns to its own start value.
  const headingChanged = (features.rootYawDeltaDeg ?? 0) >= 20;

  if (features.poseRangeRatio !== null && movingTracks > 0) {
    const ratio = features.poseRangeRatio;
    if (ratio <= 0.15 && headingChanged) {
      evidence.push(t("analysis-loop-pose-heading", { degrees: Math.round(features.rootYawDeltaDeg ?? 0) }));
    } else if (ratio <= 0.15) {
      score += 0.45;
      evidence.push(t("analysis-loop-pose-range", { percent: Math.round(ratio * 100) }));
    } else if (ratio >= 0.55) {
      score -= 0.45;
      evidence.push(t("analysis-loop-pose-range", { percent: Math.round(ratio * 100) }));
    } else {
      score += 0.45 - ((ratio - 0.15) / 0.4) * 0.9;
      evidence.push(t("analysis-loop-pose-range", { percent: Math.round(ratio * 100) }));
    }
  }
  if (features.poseStepRatio !== null) {
    const ratio = features.poseStepRatio;
    if (ratio <= 2) score += 0.12;
    else if (ratio >= 6) score -= 0.18;
    else score += 0.12 - ((ratio - 2) / 4) * 0.3;
    evidence.push(t("analysis-loop-pose-step", { frames: ratio.toFixed(1) }));
  }
  // Feet can repeat inside a single pivot, so periodicity only supports a loop when the heading
  // is continuous across the seam.
  if (
    features.periodicity !== null &&
    features.cycles !== null &&
    features.cycles >= MIN_PERIODIC_CYCLES &&
    (features.completedContactRuns ?? 0) >= 2 &&
    !headingChanged
  ) {
    score += clamp01((features.periodicity - 0.5) / 0.5) * 0.3;
    evidence.push(t("analysis-loop-periodicity", {
      correlation: features.periodicity.toFixed(2),
      cycles: features.cycles.toFixed(1),
    }));
  }
  if (features.rootYawDeltaDeg !== null) {
    if (features.rootYawDeltaDeg >= 20) {
      score -= Math.min(0.35, ((features.rootYawDeltaDeg - 20) / 90) * 0.35);
      evidence.push(t("analysis-loop-yaw", { degrees: features.rootYawDeltaDeg.toFixed(1) }));
    } else if (features.rootYawDeltaDeg <= 8) {
      score += 0.03;
    }
  }
  if (features.rootSpeedChangeRatio !== null) {
    const ratio = features.rootSpeedChangeRatio;
    if (ratio <= 0.4) score += 0.06;
    else if (ratio >= 1) score -= 0.12;
    evidence.push(t("analysis-loop-root-speed", { percent: Math.round(ratio * 100) }));
  }
  if (features.boundaryHeightRatio !== null) {
    const ratio = features.boundaryHeightRatio;
    if (ratio <= 0.25) score += 0.05;
    else score -= Math.min(0.14, (ratio - 0.25) * 0.3);
  }
  if (features.boundaryGrounded === "both") score += 0.03;
  else if (features.boundaryGrounded === "one") score -= 0.06;
  // A clip with at most one completed plant cannot repeat inside its own length, so a loop shape
  // is only the pose seam returning to its start. A single-step turn does exactly that, and an
  // explicit transition name is then the stronger signal. Two or more completed plants still
  // outvote the name.
  const weakMotion = (features.completedContactRuns ?? 0) <= 1;
  if (weakMotion && features.nameHint === "once") {
    score -= 0.5;
    evidence.push(t("analysis-loop-weak-motion"));
  }
  // A clip that starts and ends in different contact phases, with no repeated plant inside, is a
  // transition segment rather than a repeating gait. This keeps a transition whose swing feet
  // happen to oscillate from passing the periodicity test.
  if (
    (features.completedContactRuns ?? 0) < 2 &&
    features.boundaryGrounded === "one" &&
    (features.footMotionRangeM ?? 0) > 0.08
  ) {
    score -= 0.3;
    evidence.push(t("analysis-loop-boundary-phase"));
  }

  if (evidence.length === 0) evidence.push(t("analysis-loop-no-evidence"));
  return { score: clamp(score, -1, 1), evidence };
}

/** Classify one clip as a seamless loop or a one-shot transition. */
export function classifyClipLoop(input: ClassifyClipLoopInput): ClipLoopClassification {
  const sampleCount = input.sampleCount;
  const dt = sampleCount >= 2 && input.durationS > 0 ? input.durationS / (sampleCount - 1) : 0;
  const pose = poseContinuity(input.tracks, input.durationS, input.rootBoneName);
  const speeds = boundaryRootSpeeds(input.rootPosition, sampleCount, dt);
  let speedChange: number | null = null;
  if (speeds !== null && Math.max(speeds.start, speeds.end) > 0.2) {
    speedChange = Math.abs(speeds.end - speeds.start) / Math.max(speeds.start, speeds.end);
  }
  const periodicity = bestPeriodicity(input.feet, sampleCount, input.durationS);
  const boundary = boundaryFeatures(input.feet, sampleCount, input.groundToleranceM);
  const pattern = contactPattern(input.feet, sampleCount, input.groundToleranceM);
  const yawDelta = sampleCount >= 2
    ? (angleDifferenceRadians(input.rootYaw[0] ?? 0, input.rootYaw[sampleCount - 1] ?? 0) * 180) / Math.PI
    : null;

  const features: ClipLoopFeatures = {
    poseRangeRatio: pose.rangeRatio,
    poseStepRatio: pose.stepRatio,
    rootYawDeltaDeg: yawDelta,
    rootSpeedChangeRatio: speedChange,
    periodicity: periodicity === null ? null : periodicity.correlation,
    cycles: periodicity === null ? null : periodicity.cycles,
    completedContactRuns: pattern.completedRuns,
    boundaryGrounded: boundary.grounded,
    boundaryHeightRatio: boundary.heightRatio,
    footMotionRangeM: pattern.motionRange,
    nameHint: loopNameHint(input.clipName),
    durationS: input.durationS,
  };
  const scored = scoreFeatures(features, pose.movingTracks, input.metadataHint ?? null);
  const autoMode: ClipLoopMode = scored.score >= 0 ? "loop" : "once";
  const margin = Math.abs(scored.score);
  const strongEvidence =
    (features.poseRangeRatio !== null && (features.poseRangeRatio <= 0.15 || features.poseRangeRatio >= 0.55)) ||
    (features.periodicity !== null && features.periodicity >= 0.7 && (features.cycles ?? 0) >= MIN_PERIODIC_CYCLES);
  const autoConfidence = margin >= 0.5 && strongEvidence ? "high" : margin >= 0.25 ? "medium" : "low";
  const autoLabel = t(autoMode === "loop" ? "analysis-loop-mode-loop" : "analysis-loop-mode-once");
  const autoReason = t("analysis-loop-auto-reason", { mode: autoLabel });

  if (input.override !== undefined && input.override !== null) {
    const manualLabel = t(input.override === "loop" ? "analysis-loop-mode-loop" : "analysis-loop-mode-once");
    return {
      mode: input.override,
      autoMode,
      source: "manual",
      confidence: "high",
      score: scored.score,
      reason: t("analysis-loop-manual-reason", { manual: manualLabel, auto: autoLabel }),
      evidence: scored.evidence,
      features,
    };
  }

  return {
    mode: autoMode,
    autoMode,
    source: "auto",
    confidence: autoConfidence,
    score: scored.score,
    reason: autoReason,
    evidence: scored.evidence,
    features,
  };
}

/** Group contacts into logical stances; wrapped loop fragments become one entry. */
export function logicalContacts(contacts: readonly ContactInterval[]): LogicalContact[] {
  const groups = new Map<string, ContactInterval[]>();
  const singles: ContactInterval[] = [];
  for (const contact of contacts) {
    const group = contact.loopWrapGroup;
    if (group === undefined) {
      singles.push(contact);
      continue;
    }
    const list = groups.get(group);
    if (list === undefined) groups.set(group, [contact]);
    else list.push(contact);
  }
  const result: LogicalContact[] = [];
  let clipDuration = 0;
  for (const contact of contacts) clipDuration = Math.max(clipDuration, contact.endTime);
  for (const contact of singles) {
    result.push({
      foot: contact.foot,
      anchor: contact,
      fragments: [contact],
      durationS: contact.durationS,
      endTime: contact.endTime,
      wrapped: false,
    });
  }
  for (const fragments of groups.values()) {
    const ordered = [...fragments].sort((a, b) => a.startTime - b.startTime);
    const anchor = ordered.find((fragment) => fragment.loopWrapContinuation !== true) ?? (ordered[ordered.length - 1] as ContactInterval);
    const total = ordered.reduce((sum, fragment) => sum + fragment.durationS, 0);
    const head = ordered.find((fragment) => fragment.loopWrapContinuation === true);
    const orderedForAnchor = head === undefined ? ordered : [anchor, ...ordered.filter((fragment) => fragment !== anchor)];
    const wrapped = ordered.length > 1;
    let endTime = anchor.startTime + total;
    // A one-fragment group is the tail left after a short seam fragment was dropped; it ends at
    // its own contact end. A real wrapped stance continues into the next copy of the clip, so a
    // sum past the clip length is reduced by whole cycles. An end exactly on the clip length is
    // frame 40, not frame 0.
    if (wrapped && clipDuration > 1e-9) {
      while (endTime > clipDuration + 1e-6) endTime -= clipDuration;
    }
    result.push({
      foot: anchor.foot,
      anchor,
      fragments: orderedForAnchor,
      durationS: total,
      endTime,
      wrapped,
    });
  }
  return result.sort((a, b) =>
    a.anchor.startTime === b.anchor.startTime
      ? (a.foot === "left" ? 0 : 1) - (b.foot === "left" ? 0 : 1)
      : a.anchor.startTime - b.anchor.startTime,
  );
}

/** Logical stances of one foot. */
export function logicalContactsForFoot(contacts: readonly ContactInterval[], foot: Foot): LogicalContact[] {
  return logicalContacts(contacts).filter((contact) => contact.foot === foot);
}
