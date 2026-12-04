import type { AnalysisResult } from "../../types/analysis";
import { logicalContacts } from "../analysis/loop";
import type { ContactMotion } from "./contactMotion";

/** Minimum measured foot path before a contact can be called motion at all. */
const MIN_FOOT_MOTION_MPS = 0.04;
/** Yaw change that identifies a turn rather than a straight travel loop, rad. */
const TURN_YAW_RAD = Math.PI / 6;
/** Smallest net body travel speed considered sustained translation, m/s. */
const MIN_SUSTAINED_TRAVEL_MPS = 0.1;
/** One-shot turn clips below this speed and stride are pivots, not travelling turns. */
const MAX_PIVOT_SPEED_MPS = 0.8;
const MAX_PIVOT_STRIDE_M = 0.6;
/** Net travel must be this share of the body path to count as translation rather than a turn. */
const TRAVEL_COHERENCE = 0.5;

/** Net horizontal root displacement over the sampled clip, m. */
function rootHorizontalDisplacement(analysis: AnalysisResult): number {
  const { rootPosition, sampleCount } = analysis.series;
  if (sampleCount < 2) return 0;
  return Math.hypot(
    (rootPosition[(sampleCount - 1) * 3] ?? 0) - (rootPosition[0] ?? 0),
    (rootPosition[(sampleCount - 1) * 3 + 1] ?? 0) - (rootPosition[1] ?? 0),
  );
}

function clipNameSuggestsTurn(name: string): boolean {
  return /(^|[^a-z])(turn|pivot|rotate|rotation)([^a-z]|$)/i.test(name);
}

/** Largest yaw change anywhere in the clip, rad. */
function yawChange(analysis: AnalysisResult): number {
  const yaw = analysis.series.rootYaw;
  const count = Math.min(analysis.series.sampleCount, yaw.length);
  if (count < 2) return 0;
  const first = yaw[0] ?? 0;
  let min = first;
  let max = first;
  for (let index = 1; index < count; index += 1) {
    const value = yaw[index] ?? first;
    if (value < min) min = value;
    if (value > max) max = value;
  }
  return Math.abs(max - min);
}

function normalize2(vector: readonly [number, number]): [number, number] | null {
  const length = Math.hypot(vector[0], vector[1]);
  if (!(length > 1e-6) || !Number.isFinite(length)) return null;
  return [vector[0] / length, vector[1] / length];
}

/**
 * True when an in-place clip turns the body without translating it.
 *
 * A turn rotates the character; the feet step around a circle, so their contact pins point in
 * different directions and their coherent apparent translation is the rotation, not body travel.
 * An in-place root with a large yaw change, a turn name, or two stance pins pointing opposite ways
 * has nothing to drive, nothing to scroll, and no place to move the preview character. A gait's
 * two pins are parallel; a travelling turn keeps its root displacement and is not caught here.
 */
export function isInPlaceTurn(analysis: AnalysisResult): boolean {
  if (analysis.rootMotionDetected !== "in-place") return false;
  const duration = Math.max(1e-6, analysis.metrics.durationS);
  if (rootHorizontalDisplacement(analysis) / duration >= MIN_SUSTAINED_TRAVEL_MPS) return false;
  if (yawChange(analysis) > TURN_YAW_RAD) return true;
  if (clipNameSuggestsTurn(analysis.clipName)) return true;
  const pins: Array<[number, number]> = [];
  for (const contact of logicalContacts(analysis.contacts)) {
    const pin = contact.anchor.pinVelocity;
    if (pin === undefined) continue;
    const unit = normalize2(pin);
    if (unit !== null) pins.push(unit);
  }
  for (let left = 0; left < pins.length; left += 1) {
    for (let right = left + 1; right < pins.length; right += 1) {
      const a = pins[left];
      const b = pins[right];
      if (a === undefined || b === undefined) continue;
      if (a[0] * b[0] + a[1] * b[1] < -0.5) return true;
    }
  }
  return false;
}

/**
 * True when the contacts only describe a body turning or gesturing in place.
 *
 * A normal in-place walk also has a static root, so root displacement alone is not enough:
 * the planted sole travels backward consistently and the COM gives the same forward travel on
 * every stance. A turn instead has a large yaw change, inconsistent apparent body direction, or
 * unstable contact slip while the body has no sustained translation. Those are pure animation
 * behaviour and must not drive the body. "Sustained" means net travel is coherent with the path,
 * not merely that the root bone moved.
 */
export function isPureAnimation(analysis: AnalysisResult, motions: readonly ContactMotion[]): boolean {
  // A turn in place is pure by the root alone: the feet rotate around the body and their pins
  // cannot name a treadmill. This guard runs before the contact means, so a stepping turn cannot
  // be read as sustained travel.
  if (isInPlaceTurn(analysis)) return true;
  if (motions.length === 0) return false;
  const totalDuration = motions.reduce((sum, motion) => sum + Math.max(0, motion.durationS), 0);
  if (!(totalDuration > 0)) return false;

  let footPath = 0;
  let bodyPath = 0;
  let travelX = 0;
  let travelY = 0;
  for (const motion of motions) {
    const duration = Math.max(0, motion.durationS);
    footPath += Math.max(0, motion.footPathM);
    bodyPath += Math.hypot(motion.meanRelativeVelocity[0], motion.meanRelativeVelocity[1]) * duration;
    travelX += motion.meanRelativeVelocity[0] * duration;
    travelY += motion.meanRelativeVelocity[1] * duration;
  }
  const footMotionSpeed = footPath / totalDuration;
  const bodyPathSpeed = bodyPath / totalDuration;
  const bodyTravelSpeed = Math.hypot(travelX, travelY) / totalDuration;
  const clipDuration = Math.max(1e-6, analysis.metrics.durationS);
  const rootTravelSpeed = rootHorizontalDisplacement(analysis) / clipDuration;
  const coherentTravel =
    bodyTravelSpeed > MIN_SUSTAINED_TRAVEL_MPS && bodyTravelSpeed >= bodyPathSpeed * TRAVEL_COHERENCE;
  const hasBodyTravel =
    coherentTravel ||
    (analysis.rootMotionDetected === "root-motion" && rootTravelSpeed > MIN_SUSTAINED_TRAVEL_MPS);

  const stride = analysis.metrics.gait.strideLengthM;
  if (
    clipNameSuggestsTurn(analysis.clipName) &&
    analysis.loop.mode === "once" &&
    bodyTravelSpeed < MAX_PIVOT_SPEED_MPS &&
    (stride === null || stride < MAX_PIVOT_STRIDE_M)
  ) {
    return true;
  }
  const turned = yawChange(analysis) > TURN_YAW_RAD;
  const hasIndependentGround =
    analysis.rootMotionDetected === "root-motion" ||
    (analysis.groundVelocity !== null && analysis.groundVelocity !== undefined);
  if (analysis.loop.mode === "once" && turned && !hasIndependentGround) return true;
  if (!(footMotionSpeed > MIN_FOOT_MOTION_MPS)) return false;
  return !hasBodyTravel;
}