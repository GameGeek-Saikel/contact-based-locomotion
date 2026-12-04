import type { AnalysisResult } from "../../types/analysis";
import { FEET } from "../../types/common";
import type { Foot, Vec3 } from "../../types/common";
import { contactAt, interpolateScalar, interpolateVec3 } from "../analysis/series";
import { logicalContactsForFoot } from "../analysis/loop";
import type { LocomotionProfile } from "../../types/profile";

/**
 * Arrow body length per newton-second of authored impulse, m/(N·s). The length stays linear over
 * the whole parameter range so the preview always shows the authored magnitude; the head is fixed.
 */
export const IMPULSE_ARROW_METERS_PER_NS = 0.005;

/** One impulse arrow resolved at the current playback time. */
export interface DriveImpulseVector {
  foot: Foot;
  /** Model center (root bone) at the current time, analysis world space, m. */
  origin: Vec3;
  /** Unit direction in analysis world space. */
  direction: Vec3;
  /** Authored impulse magnitude, N·s. */
  magnitudeNs: number;
  /** Arrow body (shaft) length, m. The renderer adds its fixed head on top. */
  bodyLengthM: number;
  /** Start of the delivery window, seconds. */
  onsetTimeS: number;
  /** End of the contact interval, seconds. */
  endTimeS: number;
}

/** Rotate a character-frame (forward, right, up) vector into studio world space. */
function rotateImpulseToWorld(impulse: Vec3, yawRad: number): Vec3 {
  const [forward, right, up] = impulse;
  const cos = Math.cos(yawRad);
  const sin = Math.sin(yawRad);
  return [forward * cos - right * sin, forward * sin + right * cos, up];
}

/**
 * Resolve the authored drive impulse of the contact segment active at one time.
 *
 * The profile stores impulse in character coordinates; the arrow rotates it by the analyzed
 * root yaw. Every arrow is anchored at the model center (root bone), never at the driving sole,
 * because the drive impulse moves the whole body. The arrow appears only inside the delivery window of the
 * matching contact row.
 */
export function computeDriveImpulses(input: {
  analysis: AnalysisResult | null;
  profile: LocomotionProfile;
  activeAnimationId: string | null;
  time: number;
}): DriveImpulseVector[] {
  const { analysis, profile, activeAnimationId, time } = input;
  if (analysis === null || activeAnimationId === null) return [];
  const animation = profile.animations.find((entry) => entry.id === activeAnimationId);
  if (animation === undefined) return [];
  const yaw = interpolateScalar(analysis.series.rootYaw, analysis.series, time);
  // CBL applies the force at the model center, which the rig exposes as the root bone. Use its
  // actual world position; do not shift it toward the COM, the hips, or a capsule center.
  const center = interpolateVec3(analysis.series.rootPosition, analysis.series, time);
  const impulses: DriveImpulseVector[] = [];
  for (const foot of FEET) {
    const interval = contactAt(analysis, foot, time);
    if (interval === null) continue;
    // Contact rows index logical stances. A loop-wrapped stance has two raw intervals that share
    // one row, and its drive belongs to the anchor fragment that carries the real touchdown.
    const stances = logicalContactsForFoot(analysis.contacts, foot);
    const stanceIndex = stances.findIndex((stance) => stance.fragments.includes(interval));
    if (stanceIndex < 0) continue;
    const stance = stances[stanceIndex];
    if (stance === undefined || interval !== stance.anchor) continue;
    const contactIndex = animation.binding.contactIndices[foot][stanceIndex] ?? stanceIndex;
    const contact = animation.contacts.find((entry) => entry.part === foot && entry.contactIndex === contactIndex);
    if (contact === undefined) continue;
    const onsetTimeS = stance.anchor.startTime + contact.onset;
    if (time < onsetTimeS || time > stance.anchor.endTime) continue;
    const [forward, right, up] = contact.impulse;
    const magnitudeNs = Math.hypot(forward, right, up);
    if (!(magnitudeNs > 1e-6)) continue;
    const world = rotateImpulseToWorld(contact.impulse, yaw);
    const bodyLengthM = magnitudeNs * IMPULSE_ARROW_METERS_PER_NS;
    impulses.push({
      foot,
      origin: center,
      direction: [world[0] / magnitudeNs, world[1] / magnitudeNs, world[2] / magnitudeNs],
      magnitudeNs,
      bodyLengthM,
      onsetTimeS,
      endTimeS: stance.anchor.endTime,
    });
  }
  return impulses;
}
