import type { TuningSettings } from "../../types/settings";
import type {
  AnimationDerived,
  AnimationProfile,
  ContactDerived,
  ContactSegment,
  LocomotionProfile,
} from "../../types/profile";
import { safeDivide } from "../../lib/misc";
import { shapeCumulative, shapeNetShare, shapePeakFactor } from "./shape";

/** 2% load margin the CBL load check applies to the plant normal load. */
export const LOAD_MARGIN = 0.98;

/** Inputs every derivation needs. Gravity comes from the analysis settings. */
export interface DeriveInput {
  profile: LocomotionProfile;
  tuning: TuningSettings;
  gravityMps2: number;
  /** Measured operating speed per animation id, when an analysis is available. */
  operatingSpeeds?: Record<string, number>;
}

/** Magnitude of a whole-body impulse vector, N·s. */
export function impulseMagnitude(impulse: readonly [number, number, number]): number {
  return Math.hypot(impulse[0], impulse[1], impulse[2]);
}

/** Delivery window `stance - onset delay`, s; null when the onset reaches the stance. */
export function deliveryWindowS(animation: AnimationProfile, contact: ContactSegment): number | null {
  const window = animation.binding.stanceWindowS - contact.onset;
  return window > 0 ? window : null;
}

/** One tick of the contact-force envelope. */
export interface ContactForceTick {
  /** Tick start relative to touchdown, s. */
  startS: number;
  /** Tick midpoint relative to touchdown, s. */
  timeS: number;
  /** Impulse delivered on this tick, N·s; negative during the brake lobe. */
  impulseNs: number;
  /** Absolute contact force on this tick, N. */
  envelopeN: number;
}

/**
 * Per-tick drive force of one plant, N.
 *
 * The curve can be negative: a `brake` row first pushes opposite the authored
 * impulse and then forward. The envelope is the absolute force the contact
 * carries. There is no transition brake in the drive window; the kernel brake is
 * a separate no-input/state-change model and is not a row value.
 */
export function contactForceEnvelopeTicks(
  animation: AnimationProfile,
  contact: ContactSegment,
  tickRateHz: number,
): ContactForceTick[] | null {
  const window = deliveryWindowS(animation, contact);
  if (window === null || !(tickRateHz > 0)) return null;
  const magnitude = impulseMagnitude(contact.impulse);
  const stepS = 1 / tickRateHz;
  const steps = Math.max(1, Math.round(animation.binding.stanceWindowS * tickRateHz));
  const onset = Math.max(0, contact.onset);
  let previousCumulative = 0;
  const ticks: ContactForceTick[] = [];
  for (let step = 0; step < steps; step += 1) {
    const start = step * stepS;
    const end = start + stepS;
    const u = Math.min(1, Math.max(0, (end - onset) / window));
    const cumulative = shapeCumulative(contact.shape, u);
    const impulse = magnitude * (cumulative - previousCumulative);
    previousCumulative = cumulative;
    ticks.push({
      startS: start,
      timeS: start + stepS * 0.5,
      impulseNs: impulse,
      envelopeN: Math.abs(impulse) / stepS,
    });
  }
  return ticks;
}

/** Peak contact force over one plant, N. Null when the row has no delivery window. */
export function peakForceN(animation: AnimationProfile, contact: ContactSegment, tickRateHz: number): number | null {
  const ticks = contactForceEnvelopeTicks(animation, contact, tickRateHz);
  if (ticks === null) return null;
  let maximum = 0;
  for (const tick of ticks) maximum = Math.max(maximum, tick.envelopeN);
  return maximum;
}

/** Mean absolute force over the delivery window, N. */
export function meanForceN(animation: AnimationProfile, contact: ContactSegment, tickRateHz: number): number | null {
  const window = deliveryWindowS(animation, contact);
  const ticks = contactForceEnvelopeTicks(animation, contact, tickRateHz);
  if (window === null || ticks === null) return null;
  let total = 0;
  for (const tick of ticks) total += Math.abs(tick.impulseNs);
  return safeDivide(total, window);
}

/** Peak force as a fraction of the row's nominal flat single-support capacity `friction * m * g`. */
export function coneUse(
  animation: AnimationProfile,
  contact: ContactSegment,
  mass: number,
  gravityMps2: number,
  tickRateHz = 60,
): number | null {
  const peak = peakForceN(animation, contact, tickRateHz);
  const cone = contact.friction * mass * gravityMps2;
  if (peak === null || !(cone > 0)) return null;
  return safeDivide(peak, cone);
}

/**
 * Minimum static friction coefficient the row needs on one plant load.
 *
 * `normalLoadN` defaults to the nominal flat single-support load `m g`. The
 * generator passes the row's actual per-tick CBL load share. The transition
 * brake is a kernel model, not a row value, so it is not part of this row check.
 */
export function requiredFriction(
  animation: AnimationProfile,
  contact: ContactSegment,
  gravityMps2: number,
  tickRateHz = 60,
  normalLoadN = 0,
): number | null {
  if (!(gravityMps2 > 0) || !(normalLoadN > 0) || !(animation.binding.stanceWindowS > 0)) return null;
  const peak = peakForceN(animation, contact, tickRateHz);
  if (peak === null || !(peak > 0)) return null;
  return peak / (LOAD_MARGIN * normalLoadN);
}

/** Drive work of one contact at a speed: net work plus the two-lobe kinetic term, J. */
export function driveWorkJ(
  forwardImpulse: number,
  reverseImpulse: number,
  speedMps: number,
  mass: number,
): number {
  if (!(mass > 0)) return 0;
  const net = forwardImpulse - reverseImpulse;
  return net * speedMps + (forwardImpulse * forwardImpulse - reverseImpulse * reverseImpulse) / (2 * mass);
}

/** Turn radius at a speed from the two CBL turn limits, m. */
export function turnRadiusM(
  speedMps: number | null,
  turnAccel: number,
  pivotRate: number,
): number | null {
  if (speedMps === null) return null;
  const omega = (pivotRate * Math.PI) / 180;
  const fromLat = turnAccel > 0 ? (speedMps * speedMps) / turnAccel : Number.POSITIVE_INFINITY;
  const fromPivot = omega > 0 ? speedMps / omega : Number.POSITIVE_INFINITY;
  const radius = Math.max(fromLat, fromPivot);
  return Number.isFinite(radius) ? radius : null;
}

/** Derived values for one contact segment. */
export function deriveContact(input: DeriveInput, animation: AnimationProfile, contact: ContactSegment): ContactDerived {
  const { profile, tuning, gravityMps2 } = input;
  const mass = profile.character.mass;
  const window = deliveryWindowS(animation, contact);
  const ticks = contactForceEnvelopeTicks(animation, contact, tuning.tickRateHz);
  const peak = peakForceN(animation, contact, tuning.tickRateHz);
  const mean = meanForceN(animation, contact, tuning.tickRateHz);
  const required = contact.requiredFriction ?? requiredFriction(
    animation,
    contact,
    gravityMps2,
    tuning.tickRateHz,
    mass > 0 ? mass * gravityMps2 : 0,
  );
  const cone = contact.friction * mass * gravityMps2;
  const coneRatio = peak === null || !(cone > 0) ? null : peak / cone;
  const forward = impulseMagnitude(contact.impulse);
  const netShare = shapeNetShare(contact.shape);
  const net = forward * netShare;
  const reverse = forward - net;
  const peakImpulse = forward * shapePeakFactor(contact.shape);
  void ticks;

  return {
    animationId: animation.id,
    contactId: contact.id,
    part: contact.part,
    contactIndex: contact.contactIndex,
    deliveryWindowS: window,
    netImpulseNs: net,
    peakImpulseNs: peakImpulse,
    reverseImpulseNs: reverse,
    deltaVPerPlantMps: mass > 0 ? net / mass : 0,
    meanForceN: mean,
    peakForceN: peak,
    requiredFriction: required,
    coneUsePeak: coneRatio,
    coneUseLimit: coneRatio === null ? null : coneRatio / LOAD_MARGIN,
    meanAccelerationMps2: window === null || mean === null ? null : mean / mass,
  };
}

/** Derived values for one animation, combining its contact rows. */
export function deriveAnimation(input: DeriveInput, animation: AnimationProfile): AnimationDerived {
  const { profile } = input;
  const mass = profile.character.mass;
  const contacts = animation.contacts.map((contact) => deriveContact(input, animation, contact));

  const average = (values: Array<number | null>): number | null => {
    const finite = values.filter((value): value is number => value !== null && Number.isFinite(value));
    if (finite.length === 0) return null;
    return finite.reduce((sum, value) => sum + value, 0) / finite.length;
  };

  let netX = 0;
  let netY = 0;
  let total = 0;
  for (const contact of animation.contacts) {
    const forward = impulseMagnitude(contact.impulse);
    if (forward <= 0) continue;
    const unitX = contact.impulse[0] / forward;
    const unitY = contact.impulse[1] / forward;
    const net = forward * shapeNetShare(contact.shape);
    netX += unitX * net;
    netY += unitY * net;
    total += forward;
  }
  const cycleNetImpulse = Math.hypot(netX, netY);
  const cap = animation.binding.strideM * animation.binding.cadenceMaxHz;
  const supplied = input.operatingSpeeds?.[animation.id];
  const operating = supplied !== undefined && Number.isFinite(supplied) && supplied > 0 ? supplied : null;
  const phaseRate = operating === null ? null : safeDivide(operating, animation.binding.strideM);
  const cycleTime = operating === null || !(operating > 0) || !(animation.binding.strideM > 0)
    ? null
    : animation.binding.strideM / operating;
  const peak = average(contacts.map((contact) => contact.peakForceN));
  const mean = average(contacts.map((contact) => contact.meanForceN));
  const cone = average(contacts.map((contact) => contact.coneUsePeak));
  const accel = average(contacts.map((contact) => contact.meanAccelerationMps2));

  const driveWork = operating === null || contacts.length === 0
    ? null
    : contacts.reduce((sum, contact, index) => {
        const row = animation.contacts[index];
        if (row === undefined) return sum;
        const forward = impulseMagnitude(row.impulse);
        return sum + driveWorkJ(forward, contact.reverseImpulseNs, operating, mass);
      }, 0) / contacts.length;
  const windowAverage = average(contacts.map((contact) => contact.deliveryWindowS));
  const power = driveWork !== null && windowAverage !== null && windowAverage > 0
    ? safeDivide(driveWork, windowAverage)
    : null;
  return {
    animationId: animation.id,
    animId: animation.animId,
    enabledContactCount: contacts.length,
    cycleNetImpulseNs: cycleNetImpulse,
    totalImpulseNs: total,
    speedCapMps: cap,
    operatingSpeedMps: operating,
    phaseRateHz: phaseRate,
    cycleTimeS: cycleTime,
    peakForceN: peak,
    meanForceN: mean,
    driveWorkJ: driveWork,
    powerDrawW: power,
    coneUsePeak: cone,
    turnRadiusM: turnRadiusM(operating, profile.character.turnAccel, profile.character.pivotRate),
    meanAccelerationMps2: accel,
    contacts,
  };
}

/** Derived values for every animation in the profile. */
export function deriveProfile(input: DeriveInput): Record<string, AnimationDerived> {
  const derived: Record<string, AnimationDerived> = {};
  for (const animation of input.profile.animations) {
    derived[animation.id] = deriveAnimation(input, animation);
  }
  return derived;
}

/** Speed cap `stride * cadence_max`. */
export function speedCapMps(animation: AnimationProfile): number {
  return animation.binding.strideM * animation.binding.cadenceMaxHz;
}
