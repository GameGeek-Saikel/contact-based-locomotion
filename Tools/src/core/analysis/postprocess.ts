/**
 * Post-processing pipeline: turns raw samples into contact intervals, gait, COM, force,
 * support, jump, warnings, confidence, readouts, and the packed series.
 *
 * Everything here is pure and platform independent so the same function runs in the
 * post-process worker and on the main thread. Identical inputs produce identical outputs.
 */

import type {
  AnalysisConfidence,
  AnalysisMetrics,
  AnalysisProgress,
  AnalysisSeries,
  AnalysisWarning,
  ComMetrics,
  ContactInterval,
  ContactMetrics,
  FootMetrics,
  FootSeries,
  ForceMetrics,
  GaitEvent,
  GaitEventKind,
  JumpMetrics,
  MetricReadout,
  RootMetrics,
} from "../../types/analysis";
import type { AnalysisSettings, TuningSettings } from "../../types/settings";
import type { Foot } from "../../types/common";
import { FEET } from "../../types/common";
import type { BoneSlot, SoleMethod } from "../../types/rig";
import { REQUIRED_BONE_SLOTS } from "../../types/rig";
import { computeComKinematics } from "./com";
import { flightStarts, doubleSupportStarts, type ContactRange } from "./contact";
import { gradeConfidence } from "./confidence";
import { computeForceMetrics, computeForceSeries } from "./force";
import { computeGait } from "./gait";
import { detectJump } from "./jump";
import {
  computeComMetrics,
  computeContactMetrics,
  computeFootMetrics,
  computeRootMetrics,
  minimumSoleHeight,
} from "./metrics";
import { buildReadouts } from "./readouts";
import { computeKinematics, derivativeAngle, isFiniteSeries, smoothScalar } from "./signal";
import {
  estimateContactPatchVelocity,
  estimateGroundVelocity,
  estimatePinnedPointVelocity,
  estimateSolePointMotion,
  horizontalVelocitySeries,
  measureRangeSlip,
  refineGroundVelocityFromContactMean,
  refineGroundVelocityWithSolePoints,
  solveSharedGround,
  type GroundVelocity,
  type GroundVelocityEstimate,
  type RangeSlip,
} from "./slip";
import {
  fitPivotSeries,
  integrateYawRate,
  measureProbeMotionSeries,
  measureSoleMotionSeries,
  medianYawRate,
  type FootMotionSeries,
} from "./rigid";
import { mean, median } from "./stats";
import { buildSupportPolygon, isInsideSupportPolygon, writeSupportHull } from "./support";
import { buildWarnings } from "./warnings";
import { t } from "../../i18n";

/** Maximum sole sample points per foot. Kept in sync with the sampler. */
export const MAX_SOLE_POINTS = 8;
/** The bridge only applies while the decision probe stays within this height above the ground. */
const CONTACT_HOVER_HEIGHT_M = 0.01;
/** Largest time gap across the loop boundary that still counts as one wrapped stance, s. */
const LOOP_BOUNDARY_GAP_S = 0.1;
/** Fixed number of convex hull vertices stored per sample. */
export const SUPPORT_HULL_CAPACITY = 8;

/** Raw per-foot samples produced by the sampler. */
export interface RawFootSamples {
  /** World-space sole sample points, packed as sampleCount * pointCount * 3. */
  solePoints: Float32Array;
  /** Number of sole sample points stored per sample. At least 1. */
  pointCount: number;
  /** World-space heel probe position per sample (3 floats each). */
  heelProbe: Float32Array;
  /** World-space toe probe position per sample (3 floats each). */
  toeProbe: Float32Array;
  /** World-space toe-tip probe position per sample (3 floats each). */
  toeTipProbe: Float32Array;
  /** World-space toe bone position per sample (3 floats each), or null when unmapped. */
  toePosition: Float32Array | null;
}

/** Everything the sampler measured on its private clone. */
export interface RawSampledClip {
  durationS: number;
  requestedSampleRateHz: number;
  /** Effective rate = (sampleCount - 1) / durationS. */
  effectiveSampleRateHz: number;
  sampleCount: number;
  /** Sample times, seconds. Uniformly spaced. */
  times: Float32Array;
  /** Root bone world positions, 3 floats per sample. */
  rootPosition: Float32Array;
  /** Root world yaw in radians around the studio +Z axis. */
  rootYaw: Float32Array;
  /** Hips world positions, 3 floats per sample; falls back to the root when absent. */
  hipsPosition?: Float32Array;
  /** Estimated COM world positions, 3 floats per sample. */
  comPosition: Float32Array;
  feet: Record<Foot, RawFootSamples>;
  /** Effective sole method the sampler used per foot. */
  soleMethod: Record<Foot, SoleMethod>;
  solePointCount: Record<Foot, number>;
  soleOffsetM: Record<Foot, number>;
  bindLowestHeightM: Record<Foot, number | null>;
  soleNote: Record<Foot, string>;
  missingBones: BoneSlot[];
  hipsAvailable: boolean;
  /** Number of skeleton bones that contributed to the COM estimate. */
  comBoneCount: number;
  /**
   * Sorted unique animation key times, seconds. Contact boundaries are snapped to the source
   * frame grid inferred from these times, never to an interpolated sample.
   */
  keyTimes?: Float32Array;
}

/** Settings and tuning values the post-process needs. */
export interface PostprocessOptions {
  settings: AnalysisSettings;
  tuning: TuningSettings;
  mass: number;
  contactOffsets: { left: number; right: number };
  unitScale: number;
  /** False for one-shot transitions; transition-specific expectations relax some warnings. */
  clipLoop: boolean;
}

/** Everything post-processing derives from the raw samples. */
export interface PostprocessResult {
  series: AnalysisSeries;
  contacts: ContactInterval[];
  events: GaitEvent[];
  metrics: AnalysisMetrics;
  readouts: MetricReadout[];
  warnings: AnalysisWarning[];
  confidence: AnalysisConfidence;
  rootMotionDetected: "root-motion" | "in-place";
  /** World ground velocity, [0, 0] for root-motion and null when an in-place clip is unknown. */
  groundVelocity: [number, number] | null;
  /** True when the contact-mean refinement rewrote {@link groundVelocity}. */
  groundVelocityRefined?: boolean;
}

/** Request message of the post-process worker. */
export interface PostprocessRequest {
  raw: RawSampledClip;
  options: PostprocessOptions;
  /** Active studio locale; the worker installs it before rendering any label. */
  locale: "en-US" | "zh-CN";
}

/** Root horizontal speed below which a COM outside the support polygon is unstable, m/s. */
const LOW_SPEED_MPS = 0.5;
/** |yaw rate| above which a turn event is placed, rad/s. */
const TURN_RATE_RAD_S = 0.8;
/** Minimum spacing between turn events, s. */
const TURN_MIN_SPACING_S = 0.15;
/** Maximum number of turn events kept per clip. */
const MAX_TURN_EVENTS = 100;

/** One contact range with its foot, in sample indices. */
interface FootContactRange extends ContactRange {
  foot: Foot;
}

/** Horizontal world velocity of every sole point, packed like the sole sample points. */
function pointVelocitySeries(foot: RawFootSamples, sampleCount: number, dt: number): Float32Array {
  const points = Math.max(1, foot.pointCount);
  const velocities = new Float32Array(sampleCount * points * 3);
  const step = Number.isFinite(dt) && dt > 0 ? dt : 0;
  for (let index = 0; index < sampleCount; index += 1) {
    const before = Math.max(0, index - 1);
    const after = Math.min(sampleCount - 1, index + 1);
    const span = (after - before) * step;
    if (span <= 0) continue;
    for (let point = 0; point < points; point += 1) {
      const base = (index * points + point) * 3;
      const beforeBase = (before * points + point) * 3;
      const afterBase = (after * points + point) * 3;
      velocities[base] = ((foot.solePoints[afterBase] ?? 0) - (foot.solePoints[beforeBase] ?? 0)) / span;
      velocities[base + 1] =
        ((foot.solePoints[afterBase + 1] ?? 0) - (foot.solePoints[beforeBase + 1] ?? 0)) / span;
    }
  }
  return velocities;
}

/**
 * Relative speed of the slowest sole point per sample, m/s.
 *
 * A planted foot rolls around one point that stays fixed on the ground, while a swinging foot
 * moves every point. Taking the slowest point keeps heel-to-toe roll at zero speed and rejects
 * low swing frames; it is the same point rule that the slip measurement uses. The series feeds
 * the contact speed gate and the charts.
 */
function slowestPointRelativeSpeedSeries(
  foot: RawFootSamples,
  pointVelocities: Float32Array,
  sampleCount: number,
  groundVelocity: GroundVelocity | null,
): Float32Array {
  const points = Math.max(1, foot.pointCount);
  const groundX = groundVelocity === null ? 0 : groundVelocity.x;
  const groundY = groundVelocity === null ? 0 : groundVelocity.y;
  const speeds = new Float32Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    let slowest = Number.POSITIVE_INFINITY;
    for (let point = 0; point < points; point += 1) {
      const base = (index * points + point) * 3;
      const speed = Math.hypot((pointVelocities[base] ?? 0) - groundX, (pointVelocities[base + 1] ?? 0) - groundY);
      if (speed < slowest) slowest = speed;
    }
    speeds[index] = Number.isFinite(slowest) ? slowest : 0;
  }
  return speeds;
}

function readVec3(array: Float32Array, index: number): [number, number, number] {
  const base = index * 3;
  return [array[base] ?? 0, array[base + 1] ?? 0, array[base + 2] ?? 0];
}

function writeVec3(array: Float32Array, index: number, x: number, y: number, z: number): void {
  const base = index * 3;
  array[base] = x;
  array[base + 1] = y;
  array[base + 2] = z;
}

/** Heel and toe probe heights plus the lower probe's XY position. */
function readProbePair(foot: RawFootSamples, sampleIndex: number): {
  heelY: number;
  toeY: number;
  tipY: number;
  minY: number;
  skinMinY: number;
  x: number;
  y: number;
} {
  const base = sampleIndex * 3;
  const heelY = foot.heelProbe[base + 2];
  const toeY = foot.toeProbe[base + 2];
  const tipY = foot.toeTipProbe[base + 2];
  const finiteHeel = heelY !== undefined && Number.isFinite(heelY) ? heelY : 0;
  const finiteToe = toeY !== undefined && Number.isFinite(toeY) ? toeY : 0;
  const finiteTip = tipY !== undefined && Number.isFinite(tipY) ? tipY : finiteToe;
  const minAll = Math.min(finiteHeel, finiteToe, finiteTip);
  const useHeel = finiteHeel <= Math.min(finiteToe, finiteTip);
  const source = useHeel ? foot.heelProbe : foot.toeProbe;
  let skinMinY = Number.POSITIVE_INFINITY;
  const points = Math.max(1, foot.pointCount);
  for (let point = 0; point < points; point += 1) {
    const height = foot.solePoints[(sampleIndex * points + point) * 3 + 2];
    if (height !== undefined && height < skinMinY) skinMinY = height;
  }
  return {
    heelY: finiteHeel,
    toeY: finiteToe,
    tipY: finiteTip,
    minY: minAll,
    skinMinY: Number.isFinite(skinMinY) ? skinMinY : minAll,
    x: source[base] ?? 0,
    y: source[base + 1] ?? 0,
  };
}


const EVENT_KIND_ORDER: Record<GaitEventKind, number> = {
  "contact-start": 0,
  "contact-end": 1,
  "double-support": 2,
  flight: 3,
  "jump-takeoff": 4,
  "jump-land": 5,
  cycle: 6,
  turn: 7,
};

function footLabel(foot: Foot): string {
  return foot === "left" ? t("analysis-foot-left") : t("analysis-foot-right");
}

function buildEvents(
  contacts: readonly ContactInterval[],
  leftContact: Uint8Array,
  rightContact: Uint8Array,
  times: Float32Array,
  yawRate: Float32Array,
  jump: JumpMetrics,
): GaitEvent[] {
  const events: GaitEvent[] = [];
  for (const contact of contacts) {
    // A loop-wrapped stance keeps only its two real boundaries: the touchdown of the fragment
    // that ends the clip and the lift-off of its continuation at the clip start.
    if (contact.loopWrapContinuation !== true) {
      events.push({
        kind: "contact-start",
        time: contact.startTime,
        foot: contact.foot,
        label: t("gait-event-contact-start", { foot: footLabel(contact.foot) }),
      });
    }
    if (contact.loopWrapGroup === undefined || contact.loopWrapContinuation === true) {
      events.push({
        kind: "contact-end",
        time: contact.endTime,
        foot: contact.foot,
        label: t("gait-event-contact-end", { foot: footLabel(contact.foot) }),
      });
    }
  }
  for (const index of doubleSupportStarts(leftContact, rightContact)) {
    events.push({ kind: "double-support", time: times[index] ?? 0, label: t("gait-event-double-support") });
  }
  for (const index of flightStarts(leftContact, rightContact)) {
    events.push({ kind: "flight", time: times[index] ?? 0, label: t("gait-event-flight") });
  }
  const firstStart = new Map<Foot, number>();
  for (const contact of contacts) {
    const seen = firstStart.get(contact.foot);
    if (seen === undefined) {
      firstStart.set(contact.foot, contact.startTime);
      continue;
    }
    if (contact.startTime > seen) {
      events.push({ kind: "cycle", time: contact.startTime, foot: contact.foot, label: t("gait-event-cycle") });
    }
  }
  const count = Math.min(times.length, yawRate.length);
  let lastTurn = Number.NEGATIVE_INFINITY;
  let turnCount = 0;
  for (let index = 1; index + 1 < count; index += 1) {
    const current = Math.abs(yawRate[index] ?? 0);
    if (current < TURN_RATE_RAD_S) continue;
    if (current < Math.abs(yawRate[index - 1] ?? 0) || current < Math.abs(yawRate[index + 1] ?? 0)) continue;
    const time = times[index] ?? 0;
    if (time - lastTurn < TURN_MIN_SPACING_S) continue;
    lastTurn = time;
    events.push({ kind: "turn", time, label: t("gait-event-turn") });
    turnCount += 1;
    if (turnCount >= MAX_TURN_EVENTS) break;
  }
  if (jump.detected && jump.takeoffTimeS !== null && jump.landTimeS !== null) {
    events.push({ kind: "jump-takeoff", time: jump.takeoffTimeS, label: t("gait-event-jump-takeoff") });
    events.push({ kind: "jump-land", time: jump.landTimeS, label: t("gait-event-jump-land") });
  }
  return events.sort((a, b) => (a.time === b.time ? EVENT_KIND_ORDER[a.kind] - EVENT_KIND_ORDER[b.kind] : a.time - b.time));
}

/**
 * Join the two fragments of a stance that crosses the clip boundary into one logical contact.
 *
 * A loop cut inside a stance shows a contact at the clip start and another at the clip end. They
 * are one plant in circular time: the fragment at the end carries the touchdown and the fragment
 * at the start is its continuation. Only loop clips get this treatment; a one-shot transition
 * keeps two separate contacts. Returns whether any pair was found.
 */
function markLoopWrappedContacts(
  contacts: ContactInterval[],
  sampleCount: number,
  times: Float32Array,
  dt: number,
): boolean {
  if (sampleCount < 2) return false;
  const gapLimit = Math.max(LOOP_BOUNDARY_GAP_S, dt * 3);
  const lastTime = times[sampleCount - 1] ?? 0;
  let found = false;
  for (const foot of FEET) {
    const ordered = contacts
      .filter((contact) => contact.foot === foot)
      .sort((a, b) => a.startTime - b.startTime);
    if (ordered.length < 2) continue;
    const head = ordered.find((contact) => contact.startIndex === 0);
    const tail = ordered.find((contact) => contact.endIndex === sampleCount - 1);
    if (head === undefined || tail === undefined || head === tail) continue;
    const gap = lastTime - tail.endTime + head.startTime;
    if (gap > gapLimit) continue;
    const group = "loop-" + foot;
    head.loopWrapGroup = group;
    head.loopWrapContinuation = true;
    tail.loopWrapGroup = group;
    found = true;
  }
  return found;
}

/** Round and join numbers into a stable string for hashing. */
export function stableHash(parts: readonly (string | number | boolean | null)[]): string {
  let hash = 2166136261;
  for (const part of parts) {
    const text = typeof part === "number" ? (Number.isFinite(part) ? String(part) : "NaN") : String(part);
    for (let index = 0; index < text.length; index += 1) {
      hash ^= text.charCodeAt(index);
      hash = Math.imul(hash, 16777619) >>> 0;
    }
    hash ^= 0x1f;
    hash = Math.imul(hash, 16777619) >>> 0;
  }
  return "fnv1a32:" + hash.toString(16).padStart(8, "0");
}

/** Collect the transferable buffers of the series for the worker response. */
export function collectSeriesTransferables(series: AnalysisSeries): ArrayBuffer[] {
  const buffers = new Set<ArrayBuffer>();
  const add = (array: Float32Array | Uint8Array): void => {
    const buffer = array.buffer;
    if (buffer instanceof ArrayBuffer && buffer.byteLength > 0) buffers.add(buffer);
  };
  add(series.times);
  add(series.rootPosition);
  add(series.rootVelocity);
  add(series.rootAcceleration);
  add(series.rootYaw);
  add(series.rootYawRate);
  if (series.hipsPosition !== undefined) add(series.hipsPosition);
  if (series.hipsVelocity !== undefined) add(series.hipsVelocity);
  if (series.hipsAcceleration !== undefined) add(series.hipsAcceleration);
  add(series.comPosition);
  add(series.comVelocity);
  add(series.comAcceleration);
  for (const foot of FEET) {
    const footSeries = series.feet[foot];
    add(footSeries.position);
    add(footSeries.speed);
    add(footSeries.height);
    add(footSeries.contact);
    add(footSeries.slipDistance);
    if (footSeries.pivotVelocity !== undefined) add(footSeries.pivotVelocity);
    if (footSeries.yawRate !== undefined) add(footSeries.yawRate);
  }
  add(series.grf);
  add(series.frictionRequired);
  add(series.supportArea);
  add(series.supportHull);
  add(series.supportHullCount);
  add(series.comOutsideSupport);
  return [...buffers];
}

/** Collect the transferable buffers of the raw samples (used when handing them to the worker). */
export function collectRawTransferables(raw: RawSampledClip): ArrayBuffer[] {
  const buffers = new Set<ArrayBuffer>();
  const add = (array: Float32Array | null): void => {
    if (array === null) return;
    const buffer = array.buffer;
    if (buffer instanceof ArrayBuffer && buffer.byteLength > 0) buffers.add(buffer);
  };
  add(raw.times);
  add(raw.rootPosition);
  add(raw.rootYaw);
  add(raw.hipsPosition ?? null);
  add(raw.comPosition);
  add(raw.keyTimes ?? null);
  for (const foot of FEET) {
    add(raw.feet[foot].solePoints);
    add(raw.feet[foot].heelProbe);
    add(raw.feet[foot].toeProbe);
    add(raw.feet[foot].toePosition);
  }
  return [...buffers];
}

/** Vertical speed below which a sampled start is treated as settled rather than early, m/s. */

/**
 * Infer the source frame interval from the animation key times.
 *
 * Exported clips are baked at a fixed source rate, so nearly every key-time difference is one
 * frame. The dominant difference is the frame interval; sparse or irregular clips return null
 * and keep their sampled boundaries. The analysis sample rate is deliberately not used: it is a
 * measurement rate, not the animator's frame grid.
 */
function inferSourceFrameSeconds(keyTimes: Float32Array | undefined, sampleRateHz: number): number | null {
  if (keyTimes === undefined || keyTimes.length < 4) return null;
  const samples = new Map<number, number[]>();
  let differences = 0;
  for (let index = 1; index < keyTimes.length; index += 1) {
    const delta = (keyTimes[index] ?? 0) - (keyTimes[index - 1] ?? 0);
    if (!(delta > 1e-4) || delta > 0.2) continue;
    const bucket = Math.round(delta * 1000) / 1000;
    const list = samples.get(bucket);
    if (list === undefined) samples.set(bucket, [delta]);
    else list.push(delta);
    differences += 1;
  }
  let bestBucket = 0;
  let best = 0;
  for (const [bucket, list] of samples) {
    if (list.length > best) {
      best = list.length;
      bestBucket = bucket;
    }
  }
  if (best < Math.max(3, differences * 0.4)) return null;
  // The bucket only identifies the dominant interval. Use the exact median so 30 fps stays
  // 0.033333 s instead of the rounded 0.033 s, which would drift more than a frame over a loop.
  const frameSeconds = median(samples.get(bestBucket) ?? []) ?? 0;
  if (frameSeconds < 1 / Math.max(1, sampleRateHz * 2) || frameSeconds > 0.1) return null;
  return frameSeconds;
}

/** Nearest authored source-key time, or the quantized frame grid when keys are unavailable. */
function nearestSourceFrameTime(time: number, keyTimes: Float32Array | undefined, frameSeconds: number | null): number {
  if (keyTimes !== undefined && keyTimes.length > 0) {
    let best = keyTimes[0] ?? time;
    let bestDistance = Math.abs(best - time);
    for (let index = 1; index < keyTimes.length; index += 1) {
      const value = keyTimes[index] ?? best;
      const distance = Math.abs(value - time);
      if (distance < bestDistance) {
        best = value;
        bestDistance = distance;
      }
    }
    return best;
  }
  return frameSeconds === null ? time : Math.round(time / frameSeconds) * frameSeconds;
}

/** Height band of a stable ground contact, m. */
const STABLE_CONTACT_HEIGHT_M = 0.02;
/** Vertical motion between adjacent source frames that still counts as planted, m. */
const STABLE_CONTACT_JITTER_M = 0.004;
/** Stable runs separated by at most this many source frames are one stance. */
const STABLE_CONTACT_BRIDGE_FRAMES = 2;
/** Deep penetration below this is swing geometry, not a support candidate, m. */
const STABLE_PENETRATION_FLOOR_M = -0.04;
/** A rise above this after a below-ground frame starts the lift boundary, m. */
const STABLE_LIFT_HEIGHT_M = 0.002;
/** A sharp drop that enters a loop-boundary stance, m per source frame. */
const STABLE_TAIL_DROP_M = -0.006;
/** A below-floor frame descending by more than this is still the swing foot, m. */
const STABLE_SWING_DESCENT_M = -0.001;
/** Rise after a deep penetration that identifies a swing spike rather than a plant, m. */
const STABLE_SWING_REBOUND_M = 0.005;
/** Depth below which a penetration may be a swing spike, m. */
const STABLE_SWING_DEPTH_M = -0.008;
/** Fast contact whose leading sole speed is below this share of its run is still landing. */
const STABLE_LANDING_SKID_SHARE = 0.5;
/** Only contacts whose median sole speed reaches this are checked for a landing skid, m/s. */
const STABLE_FAST_CONTACT_MPS = 3;

/**
 * Trim swing penetration and lift rebound frames from one contact range.
 *
 * A fast foot can cross the floor before it plants. The deepest frame of that descent is not the
 * touchdown: the plant starts on the rebound, when the sole stops falling. The same geometry
 * appears at lift-off as a small rebound below the contact median; that frame is the lift
 * transition, not support. Both trims keep the stable core and remove the one-frame inflation
 * that makes a mirrored clip report a different plant.
 */
function refineStableContactRange(
  heights: readonly number[],
  startFrame: number,
  endFrame: number,
): [number, number] {
  let start = startFrame;
  let end = endFrame;
  while (
    start < end &&
    (heights[start] ?? 0) < STABLE_SWING_DESCENT_M &&
    (heights[start + 1] ?? 0) < (heights[start] ?? 0) - 0.0005
  ) {
    start += 1;
  }
  while (
    start < end &&
    (heights[start] ?? 0) < STABLE_SWING_DEPTH_M &&
    (heights[start + 1] ?? 0) - (heights[start] ?? 0) > STABLE_SWING_REBOUND_M
  ) {
    start += 1;
  }
  if (end > start) {
    const contactMedian = median(heights.slice(start, end + 1)) ?? 0;
    if (
      (heights[end] ?? 0) > -STABLE_LIFT_HEIGHT_M &&
      (heights[end] ?? 0) > (heights[end - 1] ?? 0) + 0.0005 &&
      (heights[end] ?? 0) < contactMedian
    ) {
      end -= 1;
    }
  }
  return [start, end];
}

/**
 * Trim a landing skid frame from the start of a fast contact.
 *
 * A fast foot can reach the floor while still moving much slower than the treadmill. Height
 * cannot tell that frame from a plant, but horizontal sole speed can: a planted frame moves with
 * the run's median travel, while a landing frame lags behind it. The criterion is geometric
 * (speed and frame position), not a clip name or travel direction: Jog_Fwd keeps its first
 * stable frame because the sole already matches the run, while Jog_Bwd trims its skid frame
 * because it does not. The trim only runs on fast contacts, so a slow walk's heel pivot keeps
 * its boundary. One
 * source frame of a 5 m/s jog is 17 cm of sole travel; leaving it in the stance makes the whole
 * plant look like a slide that no CBL row can pin as a plant.
 */
function trimLandingSkid(
  speeds: readonly number[],
  startFrame: number,
  endFrame: number,
): number {
  if (startFrame <= 0 || endFrame - startFrame + 1 < 3) return startFrame;
  const speedsInRun = speeds.slice(startFrame, endFrame + 1).filter((value) => Number.isFinite(value));
  const medianSpeed = median(speedsInRun) ?? 0;
  if (medianSpeed < STABLE_FAST_CONTACT_MPS) return startFrame;
  let start = startFrame;
  // Keep at least two source frames of real support.
  while (
    start + 1 < endFrame &&
    (speeds[start] ?? Number.POSITIVE_INFINITY) < medianSpeed * STABLE_LANDING_SKID_SHARE &&
    (speeds[start + 1] ?? 0) > (speeds[start] ?? 0)
  ) {
    start += 1;
  }
  return start;
}

/**
 * Detect support from the sole height at source frames. A planted foot has a small height
 * change between adjacent keys; deep penetration is a swing artifact, not a lower contact.
 * The boundary is moved to the frame nearest the stable run, not to the deepest point.
 */
function detectStableContacts(
  raw: RawSampledClip,
  frameSeconds: number | null,
  dt: number,
  heights: Record<Foot, Float32Array>,
  enterHeights: Record<Foot, number>,
  contactMode: "any" | "both",
  clipLoop: boolean,
): FootContactRange[] {
  if (!(dt > 0)) return [];
  const frameStep = frameSeconds ?? 1 / raw.effectiveSampleRateHz;
  const lastFrame = Math.floor(raw.durationS / frameStep + 1e-6);
  if (lastFrame < 1) return [];
  const ranges: FootContactRange[] = [];
  for (const foot of FEET) {
    const h: number[] = [];
    // Slowest sole-point travel per source frame, m/s, measured forward in time. A planted foot
    // moves with the treadmill; a landing frame lags behind it even when its height is already
    // inside the contact band.
    const speeds: number[] = [];
    const points = raw.feet[foot].solePoints;
    const pointCount = Math.max(1, raw.feet[foot].pointCount);
    for (let frame = 0; frame <= lastFrame; frame += 1) {
      const index = Math.min(raw.sampleCount - 1, Math.max(0, Math.round((frame * frameStep) / dt)));
      const next = Math.min(raw.sampleCount - 1, Math.max(0, Math.round(((frame + 1) * frameStep) / dt)));
      h.push(heights[foot][index] ?? 0);
      const seconds = (raw.times[next] ?? 0) - (raw.times[index] ?? 0);
      let smallest = Number.POSITIVE_INFINITY;
      if (frame < lastFrame && seconds > 1e-9) {
        for (let point = 0; point < pointCount; point += 1) {
          const base = (index * pointCount + point) * 3;
          const after = (next * pointCount + point) * 3;
          const dx = (points[after] ?? 0) - (points[base] ?? 0);
          const dy = (points[after + 1] ?? 0) - (points[base + 1] ?? 0);
          smallest = Math.min(smallest, Math.hypot(dx, dy));
        }
      }
      speeds.push(Number.isFinite(smallest) ? smallest / seconds : Number.POSITIVE_INFINITY);
    }
    // "both" must use the rigid probe height directly; "any" may use the 2 cm sole band.
    const heightBand = contactMode === "both" ? enterHeights[foot] : Math.max(enterHeights[foot], STABLE_CONTACT_HEIGHT_M);
    const stable = h.map((value, frame) => value <= heightBand && value >= STABLE_PENETRATION_FLOOR_M &&
      (frame === 0 || Math.abs(value - (h[frame - 1] ?? value)) <= STABLE_CONTACT_JITTER_M));
    const runs: Array<[number, number]> = [];
    let runStart = -1;
    for (let frame = 0; frame < stable.length; frame += 1) {
      if (stable[frame] === true && runStart < 0) runStart = frame;
      if ((stable[frame] !== true || frame === stable.length - 1) && runStart >= 0) {
        runs.push([runStart, stable[frame] === true ? frame : frame - 1]);
        runStart = -1;
      }
    }
    const merged: Array<[number, number]> = [];
    for (const run of runs) {
      const previous = merged[merged.length - 1];
      if (previous !== undefined && run[0] - previous[1] - 1 <= STABLE_CONTACT_BRIDGE_FRAMES) previous[1] = run[1];
      else merged.push([run[0], run[1]]);
    }
    const kept = merged.filter(([start, end]) => end - start + 1 >= 2);
    for (const run of kept) {
      // The frame before a stable run is the touchdown frame when it is still at or below the floor.
      if (run[0] > 0 && (h[run[0] - 1] ?? 0) <= 0) run[0] -= 1;
      // Keep extending while the sole is still at or below the floor; stop at the first lifted key.
      while (run[1] + 1 < h.length && (h[run[1] + 1] ?? 0) <= 0 && (h[run[1] + 1] ?? 0) >= STABLE_PENETRATION_FLOOR_M) run[1] += 1;
      // A first above-floor key followed by a clear rise is the lift frame, not a planted one.
      if (run[1] > 0 && (h[run[1]] ?? 0) > STABLE_LIFT_HEIGHT_M && (h[run[1] - 1] ?? 0) <= 0.001) run[1] -= 1;
    }
    if (clipLoop) {
      // A loop can enter a low tail through a sharp penetration step; that tail is the seam
      // continuation of the stance, not a new plant.
      const last = h.length - 1;
      let tailStart = -1;
      for (let frame = last; frame >= Math.max(1, last - 4); frame -= 1) {
        if ((h[frame] ?? 0) <= heightBand && (h[frame] ?? 0) - (h[frame - 1] ?? 0) < STABLE_TAIL_DROP_M) {
          tailStart = frame;
          break;
        }
      }
      if (tailStart >= 0 && last - tailStart + 1 >= 2 && !kept.some(([, end]) => end === last) &&
          (h[last] ?? 0) <= heightBand &&
          Math.min(...h.slice(tailStart)) < 0) {
        kept.push([tailStart, last]);
      }
    }
    const mergedKept: Array<[number, number]> = [];
    for (const run of kept.sort((left, right) => left[0] - right[0])) {
      const previous = mergedKept[mergedKept.length - 1];
      if (previous !== undefined && run[0] <= previous[1] + 1) previous[1] = Math.max(previous[1], run[1]);
      else mergedKept.push([run[0], run[1]]);
    }
    for (const [rawStartFrame, rawEndFrame] of mergedKept) {
      let [startFrame, endFrame] = refineStableContactRange(h, rawStartFrame, rawEndFrame);
      startFrame = trimLandingSkid(speeds, startFrame, endFrame);
      const startIndex = Math.min(raw.sampleCount - 1, Math.max(0, Math.round((startFrame * frameStep) / dt)));
      const endIndex = Math.min(raw.sampleCount - 1, Math.max(0, Math.round((endFrame * frameStep) / dt)));
      if (endIndex >= startIndex) ranges.push({ foot, startIndex, endIndex });
    }
  }
  return ranges.sort((left, right) => left.startIndex - right.startIndex);
}

/**
 * Per-sample ground velocity of a one-shot in-place clip.
 *
 * A one-shot is a sequence of plants, not one treadmill: the body speed changes with every
 * stance, so a single constant floor cannot describe it. Each loaded foot contributes the
 * velocity that would keep its pivot still, both feet are averaged during double support,
 * and flight holds the speed the body left with. Slip measured against this series is the
 * foot's real movement, not the acceleration the clip is meant to show.
 */
function buildOneShotGround(
  footMotion: Record<Foot, FootMotionSeries | null>,
  contactFlags: Record<Foot, Uint8Array>,
  sampleCount: number,
): Float32Array | null {
  const ground = new Float32Array(sampleCount * 2);
  const known = new Uint8Array(sampleCount);
  let measured = 0;
  let firstKnown = -1;
  for (let index = 0; index < sampleCount; index += 1) {
    let sumX = 0;
    let sumY = 0;
    let loaded = 0;
    for (const foot of FEET) {
      if (contactFlags[foot][index] !== 1) continue;
      const motion = footMotion[foot];
      if (motion === null) continue;
      const vx = motion.pivotVelocity[index * 2];
      const vy = motion.pivotVelocity[index * 2 + 1];
      if (vx === undefined || vy === undefined || !Number.isFinite(vx) || !Number.isFinite(vy)) continue;
      sumX += vx;
      sumY += vy;
      loaded += 1;
    }
    if (loaded === 0) continue;
    // A planted sole travels with the virtual ground, so the pivot velocity is the ground
    // velocity. Both feet are planted in double support, so their vectors are averaged.
    ground[index * 2] = sumX / loaded;
    ground[index * 2 + 1] = sumY / loaded;
    known[index] = 1;
    measured += 1;
    if (firstKnown < 0) firstKnown = index;
  }
  if (measured === 0) return null;
  let last = -1;
  for (let index = 0; index < sampleCount; index += 1) {
    if (known[index] === 1) {
      last = index;
      continue;
    }
    const source = last >= 0 ? last : firstKnown;
    ground[index * 2] = ground[source * 2] ?? 0;
    ground[index * 2 + 1] = ground[source * 2 + 1] ?? 0;
  }
  return ground;
}

/** Run the full post-processing pipeline. Pure and deterministic. */
export function runPostprocess(raw: RawSampledClip, options: PostprocessOptions): PostprocessResult {
  const settings = options.settings;
  const sampleCount = raw.sampleCount;
  const dt = sampleCount >= 2 ? raw.durationS / (sampleCount - 1) : 0;
  const smoothing = Math.max(1, Math.round(settings.smoothingFrames));

  const footPosition: Record<Foot, Float32Array> = {
    left: new Float32Array(sampleCount * 3),
    right: new Float32Array(sampleCount * 3),
  };
  const footLowestY: Record<Foot, Float32Array> = {
    left: new Float32Array(sampleCount),
    right: new Float32Array(sampleCount),
  };
  // The contact decision height is max(heel,toe) in "both" mode and min(heel,toe) in "any".
  const decisionHeight: Record<Foot, Float32Array> = {
    left: new Float32Array(sampleCount),
    right: new Float32Array(sampleCount),
  };
  for (const foot of FEET) {
    const samples = raw.feet[foot];
    for (let index = 0; index < sampleCount; index += 1) {
      const probe = readProbePair(samples, index);
      // The rigid probes can sit a few millimetres above the visible sole while the foot is
      // planted. In the shallow hover band let the skinned sole confirm the contact; do not use
      // skin below that band, where a deep swing penetration would open a false plant. The
      // confirmed height feeds both the position series and the "any" contact decision.
      const hoverMin =
        probe.minY > 0 &&
        probe.minY <= CONTACT_HOVER_HEIGHT_M &&
        probe.skinMinY >= -CONTACT_HOVER_HEIGHT_M &&
        probe.skinMinY < probe.minY
          ? probe.skinMinY
          : probe.minY;
      writeVec3(footPosition[foot], index, probe.x, probe.y, hoverMin);
      // Penetration metrics use the visible sole even when it is deeper than the contact band.
      footLowestY[foot][index] = Math.min(hoverMin, probe.skinMinY);
      decisionHeight[foot][index] = settings.contactMode === "both"
        ? Math.max(probe.heelY, probe.toeY)
        : hoverMin;
    }
  }

  // The loader normalizes the bind pose onto Z = 0, so the world ground plane is fixed. A foot
  // below it is authored penetration, not a reason to move the plane.
  const footHeight: Record<Foot, Float32Array> = { left: new Float32Array(sampleCount), right: new Float32Array(sampleCount) };
  for (const foot of FEET) {
    for (let index = 0; index < sampleCount; index += 1) {
      footHeight[foot][index] = footLowestY[foot][index] ?? 0;
    }
  }
  // Horizontal world velocity of the contact point, used by the virtual ground estimate and by
  // the relative contact speed.
  const worldVelocity: Record<Foot, Float32Array> = {
    left: horizontalVelocitySeries(footPosition.left, sampleCount, dt),
    right: horizontalVelocitySeries(footPosition.right, sampleCount, dt),
  };

  const rootPosition = new Float32Array(sampleCount * 3);
  const rootYaw = new Float32Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    const position = readVec3(raw.rootPosition, index);
    writeVec3(rootPosition, index, position[0], position[1], 0);
    rootYaw[index] = raw.rootYaw[index] ?? 0;
  }
  const rootKinematics = computeKinematics(rootPosition, dt, smoothing);
  const rootYawRate = smoothScalar(derivativeAngle(rootYaw, dt), smoothing);

  let rootDisplacement = 0;
  if (sampleCount >= 2) {
    rootDisplacement = Math.hypot(
      (rootPosition[(sampleCount - 1) * 3] ?? 0) - (rootPosition[0] ?? 0),
      (rootPosition[(sampleCount - 1) * 3 + 1] ?? 0) - (rootPosition[1] ?? 0),
    );
  }
  // Auto classification follows the specification: below 0.05 m of net root travel the clip
  // is treated as in place. Short clips already raise clip-too-short, so the 0.5 s guard does
  // not change the classification and avoids a second, contradictory branch.
  let rootMotionDetected: "root-motion" | "in-place";
  if (settings.rootMotionMode === "root-motion") rootMotionDetected = "root-motion";
  else if (settings.rootMotionMode === "in-place") rootMotionDetected = "in-place";
  else rootMotionDetected = rootDisplacement > 0.05 ? "root-motion" : "in-place";

  // The parameter panel defines a positive contact offset as a wider contact test, so the
  // offset is added to the height tolerance per foot.
  const contactFlags: Record<Foot, Uint8Array> = {
    left: new Uint8Array(sampleCount),
    right: new Uint8Array(sampleCount),
  };
  const sourceFrameSeconds = inferSourceFrameSeconds(raw.keyTimes, raw.effectiveSampleRateHz);
  const stableHeights = settings.contactMode === "both" ? decisionHeight : footHeight;
  const footRanges = detectStableContacts(raw, sourceFrameSeconds, dt, stableHeights, {
    left: settings.contactHeightToleranceM + options.contactOffsets.left,
    right: settings.contactHeightToleranceM + options.contactOffsets.right,
  }, settings.contactMode, options.clipLoop);
  for (const range of footRanges) {
    for (let index = range.startIndex; index <= range.endIndex; index += 1) contactFlags[range.foot][index] = 1;
  }
  footRanges.sort((a, b) => (a.startIndex === b.startIndex ? FEET.indexOf(a.foot) - FEET.indexOf(b.foot) : a.startIndex - b.startIndex));  footRanges.sort((a, b) => (a.startIndex === b.startIndex ? FEET.indexOf(a.foot) - FEET.indexOf(b.foot) : a.startIndex - b.startIndex));

  // Sole point velocities are shared by the ground estimate, the displayed speed, and slip.
  const pointVelocities: Record<Foot, Float32Array> = {
    left: pointVelocitySeries(raw.feet.left, sampleCount, dt),
    right: pointVelocitySeries(raw.feet.right, sampleCount, dt),
  };

  // Rotation-aware kinematics: the foot's pose yaw is separated from its translation. The pin, the
  // generator targets, and the slip metric then share one translation witness instead of reading a
  // heel or toe probe that arcs with the yaw.
  const footMotion: Record<Foot, FootMotionSeries | null> = { left: null, right: null };
  for (const foot of FEET) {
    const samples = raw.feet[foot];
    footMotion[foot] = samples.solePoints !== undefined
      ? measureSoleMotionSeries(samples.solePoints, samples.pointCount, sampleCount, dt)
      : samples.heelProbe !== undefined && samples.toeProbe !== undefined
        ? measureProbeMotionSeries(samples.heelProbe, samples.toeProbe, sampleCount, dt)
        : null;
  }

  // In-place clips need the virtual ground frame: a planted sole travels backward at the body
  // speed, so world velocity would fail the contact speed test on every stance frame. In a
  // root-motion clip a planted sole is static and world space already is the contact frame.
  let groundVelocity: GroundVelocity | null = null;
  let groundVelocityEstimate: GroundVelocityEstimate | null = null;
  let groundVelocityRefined = false;
  let slipAvailable = true;
  if (rootMotionDetected === "in-place") {
    const lowerProbe = estimateGroundVelocity({
      positions: footPosition,
      heights: footHeight,
      velocities: worldVelocity,
      sampleCount,
      sampleRateHz: raw.effectiveSampleRateHz,
      supportHeightLimitM: Math.max(
        0.02,
        (settings.contactHeightToleranceM +
          Math.max(0, options.contactOffsets.left, options.contactOffsets.right)) *
          2,
      ),
    });
    if (lowerProbe.velocity !== null) {
      groundVelocity = lowerProbe.velocity;
      groundVelocityEstimate = lowerProbe;
    } else {
      // A strafe can make the lower probe reject itself. Fall back to every sole point and
      // choose the points that stay planted instead of discarding the clip.
      const refined = refineGroundVelocityWithSolePoints({
        pointVelocities,
        pointCount: { left: raw.feet.left.pointCount, right: raw.feet.right.pointCount },
        contactFlags,
        sampleCount,
      });
      if (refined.velocity !== null) {
        groundVelocity = refined.velocity;
        groundVelocityEstimate = refined;
      } else {
        groundVelocityEstimate = refined;
      }
    }
    slipAvailable = groundVelocity !== null;
  }

  // The displayed speed is the slowest sole point relative to the ground, the same point rule as
  // the slip metric. It gates contact entry only; once a foot is down, rolling or sliding never
  // ends its contact range.
  const footSpeed: Record<Foot, Float32Array> = {
    left: new Float32Array(sampleCount),
    right: new Float32Array(sampleCount),
  };
  const slipSeries: Record<Foot, Float32Array> = { left: new Float32Array(sampleCount), right: new Float32Array(sampleCount) };
  const contacts: ContactInterval[] = [];
  for (const range of footRanges) {
    const heights = footHeight[range.foot].subarray(range.startIndex, range.endIndex + 1);
    const meanHeight = mean(heights);
    const rangeIndices: number[] = [];
    for (let index = range.startIndex; index <= range.endIndex; index += 1) rangeIndices.push(index);
    // The lowest skinned sole point is the material point on the floor. A heel or toe probe
    // hand-off inside the stance jumps the lower-probe series and overstates the floor on strafe
    // and backward plants, so the sole point owns the pin whenever it is available.
    const footSamples = raw.feet[range.foot];
    const solePin = footSamples.solePoints === undefined
      ? null
      : estimateSolePointMotion({
          solePoints: footSamples.solePoints,
          pointCount: footSamples.pointCount,
          indices: rangeIndices,
          dt,
        });
    const pointPin = estimatePinnedPointVelocity(footPosition[range.foot], rangeIndices, dt);
    const patch = estimateContactPatchVelocity({
      solePoints: footSamples.solePoints,
      pointCount: footSamples.pointCount,
      range,
      dt,
    });
    // The rotation-aware pivot is the authoritative pin: it is the velocity of the grounded sole
    // point that is most nearly stationary, so a yawing foot reports no translation and a rolling
    // foot reports its ball. The patch centroid, the lowest point, and the lower probe are
    // fallbacks in that order; a zero pivot is a valid plant and must not fall through.
    const motionSeries = footMotion[range.foot];
    const pivotFit = motionSeries === null ? null : fitPivotSeries(motionSeries, rangeIndices, dt);
    const pinSource = pivotFit?.velocity ?? patch.velocity ?? solePin?.pin.velocity ?? pointPin.velocity;
    const pin: [number, number] | null = pinSource === null
      ? null
      : Array.isArray(pinSource)
        ? pinSource
        : [pinSource.x, pinSource.y];
    const pinResidualMps = pivotFit?.velocity != null
      ? pivotFit.residualMps
      : patch.velocity !== null
        ? patch.residualMps
        : solePin?.pin.velocity != null
          ? solePin.pin.residualMps
          : pointPin.residualMps;
    const yawRateRadS = motionSeries === null ? undefined : medianYawRate(motionSeries, rangeIndices);
    const yawRad = motionSeries === null ? undefined : integrateYawRate(motionSeries, rangeIndices, dt);
    const rawStartTime = raw.times[range.startIndex] ?? 0;
    const rawEndTime = raw.times[range.endIndex] ?? 0;
    // A contact edge is an authored source key, never an interpolated sample time. Quantize the
    // reported times to the source frame grid inferred from the clip tracks.
    const startTime = nearestSourceFrameTime(rawStartTime, raw.keyTimes, sourceFrameSeconds);
    const endTime = nearestSourceFrameTime(rawEndTime, raw.keyTimes, sourceFrameSeconds);
    contacts.push({
      foot: range.foot,
      startTime,
      endTime,
      durationS: endTime - startTime,
      startIndex: range.startIndex,
      endIndex: range.endIndex,
      meanHeightM: meanHeight ?? 0,
      slipDistanceM: 0,
      maxSlipSpeedMps: 0,
      stable: true,
      ...(pin === null
        ? { pinValid: false }
        : {
            pinVelocity: pin,
            pinResidualMps: pinResidualMps ?? 0,
            pinValid: true,
            ...(yawRateRadS === undefined ? {} : { yawRateRadS }),
            ...(yawRad === undefined ? {} : { yawRad }),
          }),
    });
  }
  const loopWrapped = options.clipLoop
    ? markLoopWrappedContacts(contacts, sampleCount, raw.times, dt)
    : false;
  // A wrapped stance whose start-of-clip continuation lasts less than two source frames is a
  // seam artifact, not a second plant. The tail already covers the authored stance; drop the
  // fragment and its flags so the loop does not sprout an extra contact bar.
  if (sourceFrameSeconds !== null) {
    const minContinuationS = sourceFrameSeconds * 2;
    for (let index = contacts.length - 1; index >= 0; index -= 1) {
      const contact = contacts[index];
      if (contact === undefined || contact.loopWrapContinuation !== true || contact.durationS >= minContinuationS) continue;
      contactFlags[contact.foot].fill(0, contact.startIndex, contact.endIndex + 1);
      contacts.splice(index, 1);
    }
  }

  // The contact pins are the measured rivets. Resolve the one ground from them before measuring
  // slip: a lower-probe median can disagree with the actual pin on backward and strafe plants,
  // and measuring slip against a different vector would report a slide the preview does not show.
  if (rootMotionDetected !== "root-motion" && contacts.length > 0) {
    const pins = contacts
      .filter((contact) => contact.pinValid === true && contact.pinVelocity !== undefined)
      .map((contact) => {
        const velocity = contact.pinVelocity as [number, number];
        const speed = Math.hypot(velocity[0], velocity[1]);
        return {
          velocity,
          durationS: contact.durationS,
          pathM: speed * Math.max(0, contact.durationS),
          residualMps: contact.pinResidualMps ?? 0,
          stable: contact.stable,
        };
      });
    const shared = solveSharedGround(pins);
    if (shared.velocity !== null) {
      groundVelocity = shared.velocity;
      groundVelocityEstimate = {
        velocity: shared.velocity,
        candidateFrames: pins.length,
        residualMps: pins.length === 0
          ? null
          : median(pins.map((pin) => pin.residualMps)),
        reason: null,
      };
      slipAvailable = true;
    }
  }

  // Slip is measured against the resolved ground, so the timeline, the warnings, and the preview
  // share one floor. A foot that does not define the ground can still slide; that is authored.
  const applySlip = (ground: GroundVelocity | Float32Array | null): void => {
    for (const contact of contacts) {
      const range = { startIndex: contact.startIndex, endIndex: contact.endIndex };
      const length = range.endIndex - range.startIndex + 1;
      let measured: RangeSlip | null = null;
      if (slipAvailable) {
        measured = measureRangeSlip(
          raw.feet[contact.foot].solePoints,
          raw.feet[contact.foot].pointCount,
          range,
          dt,
          ground,
        );
      }
      if (measured !== null) {
        for (let offset = 0; offset < length; offset += 1) {
          slipSeries[contact.foot][range.startIndex + offset] = measured.perSample[offset] ?? 0;
        }
      }
      contact.slipDistanceM = measured === null ? 0 : measured.distanceM;
      contact.maxSlipSpeedMps = measured === null ? 0 : measured.maxSpeedMps;
      contact.stable = contact.slipDistanceM <= settings.slipThresholdM;
    }
  };
  // A loop is one treadmill and keeps the shared constant ground. A one-shot accelerates
  // through several plants, so its floor moves with the body and only a per-sample ground
  // can tell a real slide from the acceleration the clip is meant to show.
  const oneShotGround = rootMotionDetected === "in-place" && !options.clipLoop && contacts.length > 1
    ? buildOneShotGround(footMotion, contactFlags, sampleCount)
    : null;
  applySlip(oneShotGround ?? groundVelocity);

  // Every stance of a backward walk can read as unstable because the pin fit follows the probe
  // roll. When the whole cycle is unstable, search the treadmill speed that keeps the probes
  // nearest their touchdown and measure slip again. The generator uses the same refined floor;
  // keeping the analyzer on the pin value would report a slide the preview does not show.
  if (
    slipAvailable &&
    oneShotGround === null &&
    groundVelocity !== null &&
    contacts.length > 1 &&
    contacts.every((contact) => !contact.stable)
  ) {
    const refined = refineGroundVelocityFromContactMean({
      positions: footPosition,
      contacts,
      ground: groundVelocity,
      times: raw.times,
    });
    if (refined !== null) {
      groundVelocity = refined;
      groundVelocityRefined = true;
      groundVelocityEstimate = {
        velocity: refined,
        candidateFrames: contacts.length,
        residualMps: median(contacts.map((contact) => contact.pinResidualMps ?? 0)),
        reason: null,
      };
      applySlip(refined);
    }
  }

  // The displayed speed is the slowest sole point relative to the ground, the same point rule as
  // the slip metric. It gates contact entry only; once a foot is down, rolling or sliding never
  // ends its contact range.
  for (const foot of FEET) {
    const relative = slowestPointRelativeSpeedSeries(raw.feet[foot], pointVelocities[foot], sampleCount, groundVelocity);
    footSpeed[foot] = smoothScalar(relative, smoothing);
  }

  const grounded = new Uint8Array(sampleCount);
  const groundedFeet = new Uint8Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    const left = contactFlags.left[index] === 1 ? 1 : 0;
    const right = contactFlags.right[index] === 1 ? 1 : 0;
    groundedFeet[index] = left + right;
    grounded[index] = left + right > 0 ? 1 : 0;
  }

  const hipsPosition = raw.hipsPosition ?? raw.rootPosition;
  const hipsKinematics = computeComKinematics(hipsPosition, dt, smoothing);
  const comKinematics = computeComKinematics(raw.comPosition, dt, smoothing);

  const supportArea = new Float32Array(sampleCount);
  const supportHull = new Float32Array(sampleCount * SUPPORT_HULL_CAPACITY * 3);
  const supportHullCount = new Uint8Array(sampleCount);
  const comOutsideSupport = new Uint8Array(sampleCount);
  const supportPointCapacity = MAX_SOLE_POINTS * 2 + 2;
  const supportPoints = new Float32Array(supportPointCapacity * 2);
  let supportPolygonCount = 0;
  let outsideCount = 0;
  let lowSpeedOutsideCount = 0;
  let firstLowSpeedOutside = -1;
  let lastLowSpeedOutside = -1;
  // Support region per frame: all sole sample points of the feet the contact detector confirmed.
  // A swing foot never joins the polygon, so the timeline and the load checks use the same
  // contact standard. Frames without any contact stay degenerate.
  for (let index = 0; index < sampleCount; index += 1) {
    let hasContact = false;
    let used = 0;
    for (const foot of FEET) {
      const inContact = contactFlags[foot][index] === 1;
      if (inContact) hasContact = true;
      if (!inContact) continue;
      const samples = raw.feet[foot];
      const pointCount = Math.min(MAX_SOLE_POINTS, Math.max(1, samples.pointCount));
      for (let point = 0; point < pointCount && used < supportPointCapacity; point += 1) {
        const base = (index * samples.pointCount + point) * 3;
        supportPoints[used * 2] = samples.solePoints[base] ?? 0;
        supportPoints[used * 2 + 1] = samples.solePoints[base + 1] ?? 0;
        used += 1;
      }
      if (samples.toePosition !== null && used < supportPointCapacity) {
        supportPoints[used * 2] = samples.toePosition[index * 3] ?? 0;
        supportPoints[used * 2 + 1] = samples.toePosition[index * 3 + 1] ?? 0;
        used += 1;
      }
    }
    // Frames without any contact have no support; the pre-zeroed hull slots describe them.
    if (!hasContact) continue;
    const polygon = used >= 1 ? buildSupportPolygon(supportPoints.subarray(0, used * 2)) : null;
    // A null or degenerate polygon stays as N/A: the COM-outside test is not counted for it.
    if (polygon === null) continue;
    writeSupportHull(supportHull, supportHullCount, index, polygon, SUPPORT_HULL_CAPACITY);
    supportArea[index] = polygon.areaM2;
    if (polygon.degenerate) continue;
    supportPolygonCount += 1;
    const com = readVec3(raw.comPosition, index);
    const outside = !isInsideSupportPolygon(polygon, com[0], com[1]);
    if (outside) {
      comOutsideSupport[index] = 1;
      outsideCount += 1;
      // Stability uses the body speed relative to the ground. An in-place clip has a static root
      // but still moves at the virtual body speed, so the root speed alone would always read 0.
      const rootSpeed = Math.hypot(
        rootKinematics.velocity[index * 3] ?? 0,
        rootKinematics.velocity[index * 3 + 1] ?? 0,
      );
      const groundSpeed = groundVelocity === null ? 0 : Math.hypot(groundVelocity.x, groundVelocity.y);
      if (Math.max(rootSpeed, groundSpeed) < LOW_SPEED_MPS) {
        lowSpeedOutsideCount += 1;
        if (firstLowSpeedOutside < 0) firstLowSpeedOutside = index;
        lastLowSpeedOutside = index;
      }
    }
  }
  const outsideSupportRatio = supportPolygonCount > 0 ? outsideCount / supportPolygonCount : null;
  const outsideSupportLowSpeedS = lowSpeedOutsideCount * dt;
  const outsideSupportRange: [number, number] | null =
    firstLowSpeedOutside >= 0 && lastLowSpeedOutside >= firstLowSpeedOutside
      ? [raw.times[firstLowSpeedOutside] ?? 0, raw.times[lastLowSpeedOutside] ?? 0]
      : null;

  const forces = computeForceSeries(
    comKinematics.acceleration,
    sampleCount,
    options.mass,
    settings.gravityMps2,
    grounded,
    groundedFeet,
  );
  const jump = detectJump({ times: raw.times, comPosition: raw.comPosition, grounded, gravityMps2: settings.gravityMps2 });

  const feet: Record<Foot, FootSeries> = {
    left: {
      position: footPosition.left,
      speed: footSpeed.left,
      height: footHeight.left,
      contact: contactFlags.left,
      slipDistance: slipSeries.left,
      solePoints: raw.feet.left.solePoints,
      solePointCount: raw.feet.left.pointCount,
      heelProbe: raw.feet.left.heelProbe,
      toeProbe: raw.feet.left.toeProbe,
      ...(footMotion.left === null
        ? {}
        : { pivotVelocity: footMotion.left.pivotVelocity, yawRate: footMotion.left.yawRate }),
    },
    right: {
      position: footPosition.right,
      speed: footSpeed.right,
      height: footHeight.right,
      contact: contactFlags.right,
      slipDistance: slipSeries.right,
      solePoints: raw.feet.right.solePoints,
      solePointCount: raw.feet.right.pointCount,
      heelProbe: raw.feet.right.heelProbe,
      toeProbe: raw.feet.right.toeProbe,
      ...(footMotion.right === null
        ? {}
        : { pivotVelocity: footMotion.right.pivotVelocity, yawRate: footMotion.right.yawRate }),
    },
  };

  const events = buildEvents(contacts, contactFlags.left, contactFlags.right, raw.times, rootYawRate, jump);

  const series: AnalysisSeries = {
    sampleRate: raw.effectiveSampleRateHz,
    sampleCount,
    times: raw.times,
    rootPosition,
    rootVelocity: rootKinematics.velocity,
    rootAcceleration: rootKinematics.acceleration,
    rootYaw,
    rootYawRate,
    hipsPosition,
    hipsVelocity: hipsKinematics.velocity,
    hipsAcceleration: hipsKinematics.acceleration,
    comPosition: raw.comPosition,
    comVelocity: comKinematics.velocity,
    comAcceleration: comKinematics.acceleration,
    feet,
    grf: forces.grf,
    frictionRequired: forces.frictionRequired,
    supportArea,
    supportHull,
    supportHullCount,
    comOutsideSupport,
  };

  // Only a loop clip may join a stance across the seam. A one-shot transition that starts and
  // ends on the ground keeps two contacts and linear event statistics.
  const circularGait = options.clipLoop && loopWrapped;
  const gait = computeGait({
    durationS: raw.durationS,
    rootPosition,
    footPosition,
    intervals: contacts,
    mode: rootMotionDetected,
    groundVelocity,
    circular: circularGait,
    loop: options.clipLoop,
  });

  const rootMetrics: RootMetrics = computeRootMetrics(series);
  const contactMetrics: ContactMetrics = computeContactMetrics(series, contacts, raw.durationS);
  const footMetrics: FootMetrics = computeFootMetrics(series, contacts, gait.strideLengthM, slipAvailable, {
    left: settings.contactHeightToleranceM + options.contactOffsets.left,
    right: settings.contactHeightToleranceM + options.contactOffsets.right,
  });
  const comMetrics: ComMetrics = computeComMetrics(series, outsideSupportRatio);
  const forceMetrics: ForceMetrics = computeForceMetrics(series.grf, series.frictionRequired, grounded, sampleCount);

  const metrics: AnalysisMetrics = {
    durationS: raw.durationS,
    sampleCount,
    effectiveSampleRateHz: raw.effectiveSampleRateHz,
    root: rootMetrics,
    contact: contactMetrics,
    gait,
    foot: footMetrics,
    com: comMetrics,
    force: forceMetrics,
    jump,
  };

  let maxRootHorizontalAcceleration: number | null = null;
  for (let index = 0; index < sampleCount; index += 1) {
    const magnitude = Math.hypot(
      rootKinematics.acceleration[index * 3] ?? 0,
      rootKinematics.acceleration[index * 3 + 1] ?? 0,
    );
    if (maxRootHorizontalAcceleration === null || magnitude > maxRootHorizontalAcceleration) {
      maxRootHorizontalAcceleration = magnitude;
    }
  }
  let maxRootStepSpeed = 0;
  if (dt > 0) {
    for (let index = 1; index < sampleCount; index += 1) {
      const previous = readVec3(raw.rootPosition, index - 1);
      const current = readVec3(raw.rootPosition, index);
      const speed = Math.hypot(current[0] - previous[0], current[1] - previous[1]) / dt;
      if (speed > maxRootStepSpeed) maxRootStepSpeed = speed;
    }
  }

  const invalidSamples =
    !isFiniteSeries(raw.rootPosition) ||
    !isFiniteSeries(raw.comPosition) ||
    !isFiniteSeries(footPosition.left) ||
    !isFiniteSeries(footPosition.right) ||
    !isFiniteSeries(rootYaw);

  const soleDip = minimumSoleHeight(series);
  const penetrationM = soleDip.heightM;
  const penetrationTimeRange: [number, number] | null =
    soleDip.heightM !== null && soleDip.heightM < 0 && soleDip.foot !== null
      ? [
          raw.times[soleDip.index] ?? 0,
          raw.times[Math.min(sampleCount - 1, soleDip.index + 1)] ?? 0,
        ]
      : null;

  // A boundary-wrapped stance continues from before the clip, so its continuation is not a real
  // contact event and must not count toward the alternation evidence.
  const eventContacts = contacts.filter((contact) => contact.loopWrapContinuation !== true);
  let alternationCount = 0;
  const orderedContacts = [...eventContacts].sort((a, b) => (a.startTime === b.startTime ? a.startIndex - b.startIndex : a.startTime - b.startTime));
  for (let index = 1; index < orderedContacts.length; index += 1) {
    if ((orderedContacts[index - 1] as ContactInterval).foot !== (orderedContacts[index] as ContactInterval).foot) alternationCount += 1;
  }
  // A loop-wrapped stance shows one alternation in the visible order because its two fragments
  // sit at opposite clip ends; requiring two would mislabel a normal walk as non-alternating
  const requiredAlternations = circularGait ? 1 : 2;
  const alternatingContacts =
    contactMetrics.leftCount > 0 && contactMetrics.rightCount > 0 && alternationCount >= requiredAlternations;
  const requiredBonesResolved = REQUIRED_BONE_SLOTS.every((slot) => !raw.missingBones.includes(slot));

  const warnings = buildWarnings({
    durationS: raw.durationS,
    sampleCount,
    effectiveSampleRateHz: raw.effectiveSampleRateHz,
    requestedSampleRateHz: raw.requestedSampleRateHz,
    missingBones: raw.missingBones,
    contacts,
    metrics,
    settings,
    tuning: options.tuning,
    clipLoop: options.clipLoop,
    rootMotionDetected,
    penetrationM,
    penetrationTimeRange,
    maxRootHorizontalAccelerationMps2: maxRootHorizontalAcceleration,
    maxRootStepSpeedMps: maxRootStepSpeed,
    comMeanHeightM: comMetrics.heightMeanM,
    outsideSupportLowSpeedS,
    outsideSupportRange,
    comBoneCount: raw.comBoneCount,
    slipAvailable,
    invalidSamples,
    soleMethod: raw.soleMethod,
  });

  const confidence = gradeConfidence({
    missingBones: raw.missingBones,
    requiredBonesResolved,
    sampleCount,
    effectiveSampleRateHz: raw.effectiveSampleRateHz,
    durationS: raw.durationS,
    contacts,
    alternatingContacts,
    warnings,
    soleMethod: raw.soleMethod,
    comBoneCount: raw.comBoneCount,
    slipAvailable,
  });

  const strideNote =
    gait.strideLengthM !== null
      ? null
      : rootMotionDetected === "in-place" && groundVelocity === null
        ? t("analysis-note-stride-ground-unavailable")
        : t("analysis-note-stride-insufficient");
  const slipNote =
    slipAvailable
      ? null
      : t("analysis-note-slip-unavailable", {
          reason: groundVelocityEstimate?.reason ?? t("analysis-note-slip-reason-unknown"),
        });
  const supportNote =
    outsideSupportRatio !== null
      ? null
      : t("analysis-note-support-unavailable");
  const jumpNote = jump.detected ? null : t("analysis-note-jump-unavailable");

  const readouts = buildReadouts({
    metrics,
    strideNote,
    slipNote,
    supportNote,
    jumpNote,
    strideIsEstimate: gait.strideSource === "in-place-estimate",
    forceNote: t("analysis-note-force"),
  });

  const reportedGroundVelocity: [number, number] | null = rootMotionDetected === "root-motion"
    ? [0, 0]
    : groundVelocity === null
      ? null
      : [groundVelocity.x, groundVelocity.y];
  return {
    series,
    contacts,
    events,
    metrics,
    readouts,
    warnings,
    confidence,
    rootMotionDetected,
    groundVelocity: reportedGroundVelocity,
    groundVelocityRefined: groundVelocityRefined || undefined,
  };
}

/** Progress phases reported by the orchestrator and the worker. */
export const POSTPROCESS_PHASES: readonly AnalysisProgress["phase"][] = [
  "preparing",
  "sampling",
  "processing",
  "assembling",
  "done",
];
