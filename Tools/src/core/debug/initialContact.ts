import type { AnalysisResult, ContactInterval } from "../../types/analysis";
import type { Foot } from "../../types/common";
import { logicalContacts } from "../analysis/loop";

/** One floor decal stamped at one logical foot plant. */
export interface InitialContactDecal {
  foot: Foot;
  /** Contact order for this foot in playback order, from 0. One wrapped plant counts once. */
  contactIndex: number;
  /** Time of the real touchdown, seconds. For a wrapped plant this is the tail plant. */
  startTime: number;
  /** End of the real tail fragment, seconds. */
  endTime: number;
  /** Sole position at the real touchdown in analysis world space, m. */
  position: [number, number, number];
  /** Root yaw at the real touchdown, radians around the studio +Z axis. */
  yawRad: number;
  /**
   * For a plant that crosses the loop seam: lift-off time of its continuation at the clip start.
   *
   * The tail fragment carries the real touchdown; the head fragment at the clip start is the same
   * plant one loop later. The footprint is therefore visible again in [0, seamEndTime] before the
   * clip-start continuation lifts, and the preview moves it by the ground distance between the
   * tail touchdown and the current time. It is not a second stamp.
   */
  seamEndTime?: number;
  /** Clip duration used to carry the footprint across the loop seam, s. */
  cycleDurationS?: number;
}

/**
 * Resolve one floor stamp per logical foot plant.
 *
 * A stance that crosses the loop seam is one contact in circular time, not two. The tail carries
 * the real touchdown and the head at the clip start is its continuation into the next loop, so
 * only the tail creates a footprint. The mark keeps the clip duration and the head lift-off so
 * the preview can show the same footprint again at the loop start at the position the ground has
 * carried it to.
 */
export function computeInitialContactDecals(
  analysis: Pick<AnalysisResult, "contacts" | "series"> | null,
): InitialContactDecal[] {
  if (analysis === null) return [];
  const { contacts, series } = analysis;
  if (series.sampleCount <= 0) return [];
  const duration = series.times[series.sampleCount - 1] ?? 0;
  const stances = [...logicalContacts(contacts)].sort((a, b) =>
    a.anchor.startTime === b.anchor.startTime
      ? (a.foot === "left" ? 0 : 1) - (b.foot === "left" ? 0 : 1)
      : a.anchor.startTime - b.anchor.startTime,
  );
  const perFootIndex: Record<Foot, number> = { left: 0, right: 0 };
  const decals: InitialContactDecal[] = [];
  for (const stance of stances) {
    // A lone continuation without its tail is malformed analysis data; never invent a touchdown.
    if (stance.anchor.loopWrapContinuation === true) continue;
    const contactIndex = perFootIndex[stance.foot];
    perFootIndex[stance.foot] += 1;
    const mark = decalForContact(stance.anchor, contactIndex, series);
    if (mark === null) continue;
    if (stance.wrapped) {
      const continuation = stance.fragments.find((fragment) => fragment.loopWrapContinuation === true);
      if (continuation !== undefined) {
        mark.seamEndTime = continuation.endTime;
        mark.cycleDurationS = duration;
      }
    }
    decals.push(mark);
  }
  return decals;
}

/** One mark from one real touchdown, or null when its sampled position is invalid. */
function decalForContact(
  contact: ContactInterval,
  contactIndex: number,
  series: Pick<AnalysisResult["series"], "sampleCount" | "feet" | "rootYaw" | "times">,
): InitialContactDecal | null {
  const rawIndex = Number.isFinite(contact.startIndex) ? Math.trunc(contact.startIndex) : 0;
  const index = Math.min(series.sampleCount - 1, Math.max(0, rawIndex));
  const positions = series.feet[contact.foot].position;
  const x = positions[index * 3] ?? 0;
  const y = positions[index * 3 + 1] ?? 0;
  const z = positions[index * 3 + 2] ?? 0;
  if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return null;
  return {
    foot: contact.foot,
    contactIndex,
    startTime: contact.startTime,
    endTime: contact.endTime,
    position: [x, y, z],
    yawRad: series.rootYaw[index] ?? 0,
  };
}
