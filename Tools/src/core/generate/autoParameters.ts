import type { AnalysisResult } from "../../types/analysis";
import { FEET } from "../../types/common";
import type { ClipRole } from "../../types/common";
import type { AnimationProfile, BindingMeasure, ContactSegment, DeliveryShape } from "../../types/profile";
import { createId } from "../../lib/misc";
import { createShape, shapeHasReverseLobe, shapeNetShare, validateShape } from "../profile/shape";
import { findParamSpec } from "../profile/params";
import { normalizeParamValue } from "../profile/paramAccess";
import { measureContactMotions, type ContactMotion } from "./contactMotion";
import { measurePinTravelDirection } from "./contactBody";
import { contactForceEnvelopeTicks, LOAD_MARGIN } from "../profile/derive";
import {
  buildReferenceBodyTrack,
  sampleReferenceBody,
  type ReferenceBodyTrack,
} from "../simulation/drivePreview";
import { buildSlipTargets, contactTargetKey, type SlipContactTarget } from "./contactFit";
import { fitSlipRows, type SlipFitReport, type SlipFitRowInput } from "./slipFit";
import { solveOneShotContacts } from "./oneShotSolve";
import { isPureAnimation } from "./pureAnimation";
import { MAX_ONSET_STANCE_SHARE } from "./plantFit";

/** Flat-ground gravity the generator uses for the CBL plant load, m/s². */
const GENERATOR_GRAVITY_MPS2 = 9.81;
/** Smallest whole-body displacement that counts as a measured travel, m. */
const MIN_TRAVEL_M = 0.02;

/** PCMF pattern regime the clip role presents. */
const PATTERN_BY_ROLE: Record<ClipRole, string> = {
  idle: "stop",
  walk: "walk",
  jog: "jog",
  run: "jog",
  jump: "walk",
  custom: "walk",
};

/** Inputs of the automatic contact calculation. */
export interface AutoParametersInput {
  analysis: AnalysisResult;
  role: ClipRole;
  mass: number;
  /** Current binding of the animation, used when a measurement is unavailable. */
  fallback: BindingMeasure;
  /** Character-frame travel direction from metadata; null measures it from the clip. */
  direction?: [number, number] | null;
}

/** One generated row before it is written into profile coordinates. */
interface GeneratedRow {
  motion: ContactMotion;
  onset: number;
  /** Character-frame impulse vector, N·s. */
  impulse: [number, number];
  shape: DeliveryShape;
}

/** Generated contact rows and the binding measures that match them. */
export interface AutoParametersResult {
  contacts: ContactSegment[];
  binding: BindingMeasure;
  /** Per-keyframe slip of the fit; null when the clip authored no measured rows. */
  fit: SlipFitReport | null;
}

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

function round(value: number, digits: number): number {
  const scale = 10 ** digits;
  return Math.round(value * scale) / scale;
}

/** Snap a generated value to the catalog step so the row reset can restore it exactly. */
function specValue(specId: string, value: number): number {
  const spec = findParamSpec(specId);
  return spec === undefined ? value : normalizeParamValue(spec, value);
}

/**
 * Guarantee a generated shape satisfies the profile contract.
 *
 * A requested reverse lobe is allowed only if every earlier sample stays below the last one. The
 * solver enforces that through its suffix floor; this guard covers a numerically degenerate row
 * that would otherwise reach the profile validator with a plateau or a non-positive net sample.
 */
function sanitizeGeneratedShape(shape: DeliveryShape): DeliveryShape {
  if (validateShape(shape) === null) return shape;
  const last = shape.length - 1;
  const final = shape[last] ?? 0;
  if (!(final > 1e-6)) return createShape();
  const candidate = shape.map((value, index) => {
    const clamped = clamp(value, -1, 1);
    if (index === last) return clamped;
    return Math.min(clamped, final - 1e-5 * (last - index));
  });
  return validateShape(candidate) === null ? candidate : createShape();
}

function normalize2(vector: readonly [number, number]): [number, number] | null {
  const length = Math.hypot(vector[0], vector[1]);
  if (!(length > 1e-9) || !Number.isFinite(length)) return null;
  return [vector[0] / length, vector[1] / length];
}

function dot(a: readonly [number, number], b: readonly [number, number]): number {
  return a[0] * b[0] + a[1] * b[1];
}

function median(values: readonly number[]): number | null {
  if (values.length === 0) return null;
  const sorted = [...values].sort((a, b) => a - b);
  const middle = Math.floor(sorted.length / 2);
  return sorted.length % 2 === 0
    ? ((sorted[middle - 1] ?? 0) + (sorted[middle] ?? 0)) / 2
    : (sorted[middle] ?? 0);
}

/** Mean root yaw over the clip, rad. */
function meanYaw(analysis: AnalysisResult): number {
  const { rootYaw, sampleCount } = analysis.series;
  if (sampleCount === 0) return 0;
  let total = 0;
  for (let index = 0; index < sampleCount; index += 1) total += rootYaw[index] ?? 0;
  return total / sampleCount;
}

/** Rotate a world XY vector into the average character frame. */
function worldToCharacter(vector: readonly [number, number], yaw: number): [number, number] {
  const cos = Math.cos(yaw);
  const sin = Math.sin(yaw);
  return [vector[0] * cos + vector[1] * sin, -vector[0] * sin + vector[1] * cos];
}

/** Rotate a character-frame XY vector into the average world frame. */
function characterToWorld(vector: readonly [number, number], yaw: number): [number, number] {
  const cos = Math.cos(yaw);
  const sin = Math.sin(yaw);
  return [vector[0] * cos - vector[1] * sin, vector[0] * sin + vector[1] * cos];
}

/** The stance with the longest foot travel; a stable plant wins over a sliding one. */
function dominantMotion(motions: readonly ContactMotion[]): ContactMotion | null {
  let best: ContactMotion | null = null;
  for (const motion of motions) {
    if (!motion.contact.anchor.stable) continue;
    if (best === null || motion.footPathM > best.footPathM) best = motion;
  }
  if (best !== null) return best;
  for (const motion of motions) {
    if (best === null || motion.footPathM > best.footPathM) best = motion;
  }
  return best;
}

/** Body travel direction of one stance: opposite its pivot pin; null for a pure pivot. */
function stanceBodyDirection(motion: ContactMotion): [number, number] | null {
  if (!motion.pinValid) return null;
  return normalize2([-motion.pinVelocity[0], -motion.pinVelocity[1]]);
}

/** Travel direction from the dominant stance, falling back to the duration-weighted mean. */
function aggregateMotionDirection(motions: readonly ContactMotion[]): [number, number] | null {
  const dominant = dominantMotion(motions);
  const dominantDirection = dominant === null ? null : normalize2(dominant.meanRelativeVelocity);
  if (dominantDirection !== null) return dominantDirection;
  let x = 0;
  let y = 0;
  for (const motion of motions) {
    const duration = Math.max(0, motion.durationS);
    x += motion.meanRelativeVelocity[0] * duration;
    y += motion.meanRelativeVelocity[1] * duration;
  }
  return normalize2([x, y]);
}

/** True when a packed 3-float series has horizontal motion. */
function hasHorizontalMotion(values: Float32Array, count: number): boolean {
  for (let index = 0; index < count; index += 1) {
    if (Math.hypot(values[index * 3] ?? 0, values[index * 3 + 1] ?? 0) > 1e-6) return true;
  }
  return false;
}

/** Sample index for a clip time, wrapping a loop and clamping a one-shot. */
function sampleIndexAt(analysis: AnalysisResult, timeS: number): number {
  const series = analysis.series;
  const count = series.sampleCount;
  if (count <= 0) return 0;
  const duration = series.times[count - 1] ?? 0;
  let time = Number.isFinite(timeS) ? timeS : 0;
  if (analysis.loop.mode === "loop" && duration > 0) {
    time = ((time % duration) + duration) % duration;
  }
  const rate = series.sampleRate > 0 ? series.sampleRate : 1;
  return Math.min(count - 1, Math.max(0, Math.round(time * rate)));
}

/**
 * Closest CBL plant normal load at a clip time, N.
 *
 * The contact budget divides the body weight among the loaded plants; on flat ground with equal
 * sole-point counts that is `m g / grounded feet`.
 */
function plantNormalLoadAt(
  analysis: AnalysisResult,
  mass: number,
  gravityMps2: number,
  timeS: number,
): number {
  if (!(mass > 0) || !(gravityMps2 > 0)) return 0;
  const series = analysis.series;
  const count = Math.min(series.sampleCount, series.feet.left.contact.length, series.feet.right.contact.length);
  if (count === 0) return mass * gravityMps2;
  const index = sampleIndexAt(analysis, timeS);
  const grounded =
    (series.feet.left.contact[index] === 1 ? 1 : 0) +
    (series.feet.right.contact[index] === 1 ? 1 : 0);
  return (mass * gravityMps2) / Math.max(1, grounded);
}

/**
 * Write each row friction, rounded up to two decimals.
 *
 * The row is solved first with the sole static; this pass derives the minimum from the solved
 * per-tick envelope and the plant CBL load share, and takes the larger of that and the analysis
 * demand. The 2% load margin is part of the division, so a generated row never warns.
 */
function finalizeFriction(
  contacts: ContactSegment[],
  analysis: AnalysisResult,
  mass: number,
  binding: BindingMeasure,
  role: ClipRole,
  motions: ReadonlyMap<string, ContactMotion>,
  demand: number,
): ContactSegment[] {
  return contacts.map((contact) => {
    const motion = motions.get(contact.part + ":" + contact.contactIndex);
    const stanceS = motion !== undefined && motion.durationS > 0 ? motion.durationS : binding.stanceWindowS;
    const startS = motion?.contact.anchor.startTime ?? 0;
    const animation: AnimationProfile = {
      id: "generated",
      animId: "generated",
      role,
      contacts,
      binding: { ...binding, stanceWindowS: stanceS },
      note: "",
    };
    const ticks = contactForceEnvelopeTicks(animation, contact, 60);
    let required = Number.isFinite(demand) && demand > 0 ? demand : 0;
    if (ticks !== null) {
      for (const tick of ticks) {
        const normalLoad = plantNormalLoadAt(analysis, mass, GENERATOR_GRAVITY_MPS2, startS + tick.timeS);
        if (normalLoad > 0) required = Math.max(required, tick.envelopeN / (LOAD_MARGIN * normalLoad));
      }
    }
    const rounded = Math.max(0.01, Math.ceil((required + 1e-9) * 100) / 100);
    return { ...contact, friction: rounded, requiredFriction: rounded };
  });
}

/**
 * Onset seed of one row, s.
 *
 * A loop opens at touchdown. A one-shot holds while the body is still relative to the ground and
 * starts the drive at the first movement, so the authored lead matches the animation instead of
 * front-loading the push.
 */
function measuredOnset(motion: ContactMotion, loop: boolean, maxOnset: number): number {
  if (loop) return 0;
  const speeds = motion.relativeVelocity.map((velocity) => Math.hypot(velocity[0], velocity[1]));
  const rest = 0.05;
  if (!((speeds[0] ?? 0) > rest)) {
    for (let index = 1; index < speeds.length; index += 1) {
      const speed = speeds[index] ?? 0;
      if (!(speed > rest)) continue;
      const previous = speeds[index - 1] ?? 0;
      const from = motion.relativeTimes[index - 1] ?? 0;
      const to = motion.relativeTimes[index] ?? from;
      const ratio = speed > previous ? (rest - previous) / (speed - previous) : 1;
      return clamp(from + (to - from) * clamp(ratio, 0, 1), 0, maxOnset);
    }
  }
  return 0;
}

/** Measured body velocity at the clip start, world XY, m/s. */
function initialBodyVelocityOf(
  analysis: AnalysisResult,
  reference: ReferenceBodyTrack | null,
): [number, number] {
  if (reference !== null) {
    // The viewport replays a loop from its measured cycle mean, so the inverse must use the same
    // steady speed. A one-shot has no cycle; its first measured speed is the entry speed.
    if (analysis.loop.mode === "loop") {
      const durationS = reference.durationS;
      if (durationS > 0) {
        return [
          reference.cycleDisplacement[0] / durationS,
          reference.cycleDisplacement[1] / durationS,
        ];
      }
    }
    const sample = sampleReferenceBody(reference, 0);
    if (sample !== null) return sample.velocity;
  }
  const ground = analysis.groundVelocity ?? [0, 0];
  const series = analysis.series;
  const count = Math.min(series.sampleCount, Math.floor(series.rootVelocity.length / 3));
  if (count > 0 && hasHorizontalMotion(series.rootVelocity, count)) {
    return [
      (series.rootVelocity[0] ?? 0) - (ground[0] ?? 0),
      (series.rootVelocity[1] ?? 0) - (ground[1] ?? 0),
    ];
  }
  return [-(ground[0] ?? 0), -(ground[1] ?? 0)];
}

/**
 * Build contact rows and binding measures from one analysis result.
 *
 * The inverse solve pins each grounded probe at its touchdown and solves one impulse curve per row
 * against every contact keyframe. A row is split into buckets; the bucket impulses are solved
 * together, and their suffix sums stay nonnegative so the authored shape ends at its maximum. Rows
 * are solved as one set: a loop shares one periodic orbit and one measured cycle displacement, and a
 * one-shot shares one body travel. Candidate bucket resolutions, onset shares, row axis signs, and
 * the legacy shape search are compared by the largest per-keyframe slip and then by the per-limb
 * spread, so one limb does not absorb the residual of the other. A clip with no measured
 * body-ground travel falls back to the binding cap.
 */
export function buildAutoParameters(input: AutoParametersInput): AutoParametersResult {
  const { analysis, role, mass, fallback } = input;
  const measuredDemand = analysis.metrics.force.maxFrictionRequiredGrounded;
  const demand = measuredDemand !== null && Number.isFinite(measuredDemand) && measuredDemand > 0
    ? measuredDemand
    : 0;
  const strideM = clamp(fallback.strideM, 0.1, 5);
  const cadenceMaxHz = clamp(fallback.cadenceMaxHz, 0.2, 6);
  const fallbackStance = clamp(fallback.stanceWindowS, 0.05, 2);
  const cap = strideM * cadenceMaxHz;
  const rootSpeed = analysis.rootMotionDetected === "root-motion"
    ? analysis.metrics.root.medianSpeedMps ?? analysis.metrics.root.meanSpeedMps
    : null;
  const fallbackTargetSpeed = clamp(rootSpeed ?? cap * 0.99, 0, cap * 0.99);
  const yaw = meanYaw(analysis);
  const metadataDirection = input.direction === undefined || input.direction === null
    ? null
    : normalize2(input.direction);
  const measuredMotion = role === "idle" ? [] : measureContactMotions(analysis);
  const pinPeak = measuredMotion.reduce((peak, motion) => (motion.pinValid
    ? Math.max(peak, Math.hypot(motion.pinVelocity[0], motion.pinVelocity[1]))
    : peak), 0);
  const rowDirectionOf = (motion: ContactMotion): [number, number] => {
    if (analysis.loop.mode !== "once") return travelWorldDirection;
    const own = stanceBodyDirection(motion);
    if (own === null) return travelWorldDirection;
    const pinSpeed = Math.hypot(motion.pinVelocity[0], motion.pinVelocity[1]);
    return pinPeak > 0 && pinSpeed >= pinPeak * 0.25 ? own : travelWorldDirection;
  };
  const pureAnimation = role === "idle" || isPureAnimation(analysis, measuredMotion);
  const activeMotions = pureAnimation ? [] : measuredMotion;
  const motionByStance = new Map<string, ContactMotion>();
  for (const foot of FEET) {
    activeMotions.filter((motion) => motion.contact.foot === foot).forEach((motion, index) => {
      motionByStance.set(foot + ":" + index, motion);
    });
  }

  const measuredStance = median(activeMotions.map((motion) => motion.durationS));
  const longestStance = activeMotions.reduce((longest, motion) => Math.max(longest, motion.durationS), 0);
  const stanceWindowS = measuredStance === null
    ? fallbackStance
    : clamp(round(analysis.loop.mode === "once" ? longestStance : measuredStance, 3), 0.05, 2);

  let measuredWorldDirection = aggregateMotionDirection(activeMotions);
  if (analysis.loop.mode === "once") {
    measuredWorldDirection = measurePinTravelDirection(analysis) ?? measuredWorldDirection;
  }
  if (analysis.rootMotionDetected === "root-motion") {
    const series = analysis.series;
    const last = Math.max(0, series.sampleCount - 1);
    const rootDirection = normalize2([
      (series.rootPosition[last * 3] ?? 0) - (series.rootPosition[0] ?? 0),
      (series.rootPosition[last * 3 + 1] ?? 0) - (series.rootPosition[1] ?? 0),
    ]);
    if (rootDirection !== null) measuredWorldDirection = rootDirection;
  }
  const measuredProfileDirection = measuredWorldDirection === null
    ? null
    : normalize2(worldToCharacter(measuredWorldDirection, yaw));
  let travelProfileDirection = metadataDirection ?? measuredProfileDirection ?? [1, 0];
  let travelWorldDirection = normalize2(characterToWorld(travelProfileDirection, yaw)) ?? [1, 0];
  if (
    measuredWorldDirection !== null &&
    (metadataDirection === null || dot(travelWorldDirection, measuredWorldDirection) < 0.5)
  ) {
    travelProfileDirection = measuredProfileDirection ?? [1, 0];
    travelWorldDirection = measuredWorldDirection;
  }
  if (measuredWorldDirection !== null) {
    let total = 0;
    let signed = 0;
    for (const motion of activeMotions) {
      const mean = motion.meanRelativeVelocity;
      total += Math.hypot(mean[0], mean[1]) * Math.max(0, motion.durationS);
      signed += dot(mean, travelWorldDirection) * Math.max(0, motion.durationS);
    }
    if (total > 0 && signed < 0) {
      travelProfileDirection = [-travelProfileDirection[0], -travelProfileDirection[1]];
      travelWorldDirection = [-travelWorldDirection[0], -travelWorldDirection[1]];
    }
  }
  const loopGround = analysis.loop.mode === "loop" ? (activeMotions[0]?.groundVelocity ?? null) : null;
  const loopBodyDirection: [number, number] | null = loopGround === null
    ? null
    : normalize2([-loopGround[0], -loopGround[1]]);
  if (loopBodyDirection !== null) {
    travelWorldDirection = loopBodyDirection;
    travelProfileDirection = normalize2(worldToCharacter(loopBodyDirection, yaw)) ?? travelProfileDirection;
  }

  const loop = analysis.loop.mode === "loop";
  const binding: BindingMeasure = {
    patternRegime: fallback.patternRegime.trim().length > 0 ? fallback.patternRegime : PATTERN_BY_ROLE[role],
    strideM: round(strideM, 3),
    cadenceMaxHz: round(cadenceMaxHz, 3),
    stanceWindowS,
    solePointCount: clamp(Math.round(fallback.solePointCount), 1, 4),
    contactIndices: {
      left: activeMotions.filter((motion) => motion.contact.foot === "left").map((_, index) => index),
      right: activeMotions.filter((motion) => motion.contact.foot === "right").map((_, index) => index),
    },
  };

  const profileDirectionOf = (motion: ContactMotion): [number, number] =>
    normalize2(worldToCharacter(rowDirectionOf(motion), yaw)) ?? travelProfileDirection;
  const maxOnsetOf = (motion: ContactMotion): number => {
    const window = Math.max(0, motion.durationS);
    if (loop) {
      // A decelerating loop stance opens at touchdown. A delayed reverse lobe would let the body
      // carry its momentum through the first part of the contact; the kernel has no friction to
      // slow it. An accelerating stance may still defer its push.
      const acceleration = motion.fit.acceleration;
      const along = (acceleration[0] * travelWorldDirection[0]) +
        (acceleration[1] * travelWorldDirection[1]);
      if (along < -0.05) return 0;
      return Math.max(0, Math.min(window, stanceWindowS) * MAX_ONSET_STANCE_SHARE);
    }
    return Math.max(0, window * 0.95);
  };

  const targets = buildSlipTargets(analysis);
  const targetByKey = new Map<string, SlipContactTarget>();
  for (const target of targets) targetByKey.set(contactTargetKey(target.foot, target.contactIndex), target);
  const rowInputs: SlipFitRowInput[] = [];
  for (const foot of FEET) {
    const footMotions = activeMotions.filter((motion) => motion.contact.foot === foot);
    footMotions.forEach((motion, contactIndex) => {
      const target = targetByKey.get(contactTargetKey(foot, contactIndex));
      if (target === undefined) return;
      const maxOnset = maxOnsetOf(motion);
      rowInputs.push({
        foot,
        contactIndex,
        target,
        axis: profileDirectionOf(motion),
        onset: clamp(measuredOnset(motion, loop, maxOnset), 0, maxOnset),
        maxOnset,
        shape: createShape(),
      });
    });
  }

  const reference = rowInputs.length > 0 ? buildReferenceBodyTrack(analysis, travelWorldDirection) : null;
  const cycleTarget: [number, number] | null = reference === null
    ? null
    : [reference.cycleDisplacement[0], reference.cycleDisplacement[1]];
  const travelLength = cycleTarget === null ? 0 : Math.hypot(cycleTarget[0], cycleTarget[1]);
  let fit: SlipFitReport | null = null;
  const generated: GeneratedRow[] = [];
  const canFit = rowInputs.length > 0 &&
    activeMotions.length > 0 &&
    analysis.rootMotionDetected === "in-place" &&
    travelLength >= MIN_TRAVEL_M;
  if (canFit) {
    const initialVelocity = initialBodyVelocityOf(analysis, reference);
    const result = loop
      ? fitSlipRows({
          analysis,
          mass,
          loop: true,
          rows: rowInputs,
          cycleTarget,
          initialVelocity,
          direction: travelWorldDirection,
          // The speed-smooth term is calibrated on the walk role; jog and one-shot rows keep the
          // slip-first score so their support/air phases are not reshaped by a body-speed term.
          speedSmooth: role === "walk",
        })
      : solveOneShotContacts({
          analysis,
          mass,
          rows: rowInputs,
          cycleTarget,
          initialVelocity,
          direction: travelWorldDirection,
        });
    if (result !== null) {
      fit = result.report;
      for (const row of result.rows) {
        const motion = motionByStance.get(row.foot + ":" + row.contactIndex);
        if (motion === undefined) continue;
        generated.push({ motion, onset: row.onset, impulse: row.impulse, shape: row.shape });
      }
    }
  }

  const fittedStrongest = generated.reduce(
    (peak, row) => Math.max(peak, Math.hypot(row.impulse[0], row.impulse[1])),
    0,
  );
  // A fit that collapses to almost nothing is a dead row, but a steady loop can carry most of its
  // speed in the periodic orbit and shape the probes with a small gross impulse. Keep that fit.
  const carryFloorN = 0.002 * mass * Math.max(0, fallbackTargetSpeed);
  if (generated.length > 0 && fittedStrongest < carryFloorN) generated.length = 0;
  if (generated.length === 0) {
    // No fitted row, or a fit that collapsed to nothing: a loop keeps the binding-cap seed with a
    // balanced lobe; a one-shot has no measured travel to drive, so its rows stay at rest. The
    // report describes the fit, not the seed, so it is dropped with the fitted rows.
    fit = null;
    for (const foot of FEET) {
      const footMotions = activeMotions.filter((motion) => motion.contact.foot === foot);
      footMotions.forEach((motion) => {
        const direction = profileDirectionOf(motion);
        const magnitude = loop ? fallbackTargetSpeed * mass : 0;
        generated.push({
          motion,
          onset: 0,
          impulse: [direction[0] * magnitude, direction[1] * magnitude],
          // A loop seed carries a reverse lobe so its leading frames take momentum back before
          // the push; a one-shot seed is a constant delivery.
          shape: loop ? [-0.35, -0.7, -0.95, -0.6, -0.25, 0.1, 0.45, 0.8] : createShape(),
        });
      });
    }
  }

  const rowByMotion = new Map<ContactMotion, GeneratedRow>();
  for (const row of generated) rowByMotion.set(row.motion, row);
  const contacts: ContactSegment[] = [];
  for (const foot of FEET) {
    const footMotions = activeMotions.filter((motion) => motion.contact.foot === foot);
    footMotions.forEach((motion, contactIndex) => {
      const row = rowByMotion.get(motion);
      if (row === undefined) return;
      const maxOnset = maxOnsetOf(motion);
      const impulse: [number, number, number] = [
        specValue("contact.impulseForward", row.impulse[0] === 0 ? 0 : row.impulse[0]),
        specValue("contact.impulseRight", row.impulse[1] === 0 ? 0 : row.impulse[1]),
        0,
      ];
      const direction = profileDirectionOf(motion);
      const netDot = ((impulse[0] * direction[0]) + (impulse[1] * direction[1])) * shapeNetShare(row.shape);
      // A reverse lobe or a net impulse that opposes the travel is the contact's only deceleration:
      // the kernel has no friction while the animation plays. Any onset would let the body carry
      // its momentum through the first part of the contact.
      const rawOnset = (loop && (shapeHasReverseLobe(row.shape) || netDot < 0)) ? 0 : clamp(row.onset, 0, maxOnset);
      const onset = specValue("contact.onset", rawOnset);
      contacts.push({
        id: createId("contact"),
        part: foot,
        contactIndex,
        onset,
        impulse,
        friction: 0.01,
        shape: sanitizeGeneratedShape(row.shape),
      });
    });
  }

  return {
    contacts: finalizeFriction(contacts, analysis, mass, binding, role, motionByStance, demand),
    binding,
    fit,
  };
}
