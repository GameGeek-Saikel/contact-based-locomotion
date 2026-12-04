import type { AnalysisResult } from "../../types/analysis";
import { FEET } from "../../types/common";
import type { Foot } from "../../types/common";
import { logicalContacts } from "../analysis/loop";

/** Height band inside which a probe counts as grounded, m. */
export const PROBE_GROUND_BAND_M = 0.005;

/** Probe names a foot carries; the studio rig always has the heel and the toe. */
export type ProbeName = "heel" | "toe" | "sole";

/**
 * One grounded probe at one contact keyframe, measured against its own touchdown pin.
 *
 * The pin is the probe position at the keyframe the probe first touched down. The fit writes
 * the body displacement that keeps `probe + displacement` on the pin, so a residual is exactly
 * the horizontal slip the designer sees.
 */
export interface SlipProbeWitness {
  /** Probe the witness belongs to. */
  probe: ProbeName;
  /** Model-space probe position at this keyframe, m. */
  x: number;
  y: number;
  /** Model-space pin position captured at the probe touchdown, m. */
  pinX: number;
  pinY: number;
  /** Cycle time of the pin capture, s. */
  pinCycleS: number;
  /** 1 when the pin lives in the next copy of a loop, else 0. */
  pinOffset: 0 | 1;
  /** Cycle time of this keyframe, s. */
  cycleS: number;
  /** 1 when this keyframe belongs to the next copy of a loop, else 0. */
  offset: 0 | 1;
}

/** One analysis keyframe of one logical contact. */
export interface SlipKeyframe {
  /** Sample time in clip time, s. */
  timeS: number;
  /** 1 when this keyframe belongs to the next copy of a loop, else 0. */
  offset: 0 | 1;
  /** Grounded probes at this keyframe. */
  probes: SlipProbeWitness[];
}

/** Every keyframe of one logical contact, with the pin each grounded probe must hold. */
export interface SlipContactTarget {
  foot: Foot;
  /** Per-part contact segment order, matching the contact row index. */
  contactIndex: number;
  /** Touchdown of the logical stance, s. */
  startS: number;
  /** Logical stance duration, including both wrapped fragments, s. */
  durationS: number;
  keyframes: SlipKeyframe[];
  /**
   * Required body displacement since the first keyframe, world XY, one entry per keyframe.
   *
   * This is the measured ground-versus-root motion the inverse solve targets: it carries the body's
   * deceleration and re-acceleration through the contact, while the probe pins only supply the
   * tangent frame and the slip report. Null when the caller has no contact motion.
   */
  bodyDisplacement?: Array<[number, number]> | null;
}

/** Stable map key of one contact of one part. */
export function contactTargetKey(foot: Foot, contactIndex: number): string {
  return foot + ":" + contactIndex;
}

/** One probe position of one keyframe. */
interface ProbeSample {
  probe: ProbeName;
  x: number;
  y: number;
  height: number;
}

/** Probe positions of one keyframe; falls back to the foot point when the rig has no probes. */
function probeSamplesAt(analysis: AnalysisResult, foot: Foot, index: number): ProbeSample[] {
  const series = analysis.series.feet[foot];
  const heel = series.heelProbe;
  const toe = series.toeProbe;
  if (heel !== undefined && toe !== undefined) {
    return [
      { probe: "heel", x: heel[index * 3] ?? 0, y: heel[index * 3 + 1] ?? 0, height: heel[index * 3 + 2] ?? 0 },
      { probe: "toe", x: toe[index * 3] ?? 0, y: toe[index * 3 + 1] ?? 0, height: toe[index * 3 + 2] ?? 0 },
    ];
  }
  const position = series.position;
  return [{
    probe: "sole",
    x: position[index * 3] ?? 0,
    y: position[index * 3 + 1] ?? 0,
    height: series.height[index] ?? 0,
  }];
}

/**
 * Keep every probe inside the ground band.
 *
 * Each grounded probe is measured against its own pin, as the slip rule states. When neither probe
 * reads inside the band the lower one still defines the contact, so a keyframe cannot hide a slip
 * behind a missing measurement.
 */
function groundedProbes(samples: readonly ProbeSample[]): ProbeSample[] {
  const grounded = samples.filter((sample) => sample.height <= PROBE_GROUND_BAND_M);
  if (grounded.length > 0) return grounded;
  let lowest = samples[0];
  for (const sample of samples) {
    if (sample.height < (lowest?.height ?? Number.POSITIVE_INFINITY)) lowest = sample;
  }
  return lowest === undefined ? [] : [lowest];
}

/**
 * Build the per-keyframe slip targets of every logical contact.
 *
 * The touchdown pin is per probe, so a rolling foot hands the pin from the heel to the toe without
 * measuring the roll as slip. A wrapped stance plays its anchor fragment first and its head
 * fragment in the next cycle; the head keyframes therefore carry offset 1, and their body
 * displacement is one cycle ahead of the anchor.
 */
export function buildSlipTargets(
  analysis: AnalysisResult,
  motions?: readonly import("./contactMotion").ContactMotion[],
): SlipContactTarget[] {
  const series = analysis.series;
  const targets: SlipContactTarget[] = [];
  for (const stance of logicalContacts(analysis.contacts)) {
    const pins = new Map<ProbeName, { x: number; y: number; cycleS: number; offset: 0 | 1 }>();
    const keyframes: SlipKeyframe[] = [];
    stance.fragments.forEach((fragment, fragmentIndex) => {
      const offset: 0 | 1 = fragmentIndex === 0 ? 0 : 1;
      for (let index = fragment.startIndex; index <= fragment.endIndex; index += 1) {
        const cycleS = series.times[index] ?? 0;
        const samples = probeSamplesAt(analysis, stance.foot, index);
        const grounded = groundedProbes(samples);
        const present = new Set(grounded.map((sample) => sample.probe));
        for (const sample of samples) {
          if (!present.has(sample.probe)) pins.delete(sample.probe);
        }
        const witnesses: SlipProbeWitness[] = [];
        for (const sample of grounded) {
          let pin = pins.get(sample.probe);
          if (pin === undefined) {
            pin = { x: sample.x, y: sample.y, cycleS, offset };
            pins.set(sample.probe, pin);
          }
          witnesses.push({
            probe: sample.probe,
            x: sample.x,
            y: sample.y,
            pinX: pin.x,
            pinY: pin.y,
            pinCycleS: pin.cycleS,
            pinOffset: pin.offset,
            cycleS,
            offset,
          });
        }
        keyframes.push({ timeS: cycleS, offset, probes: witnesses });
      }
    });
    targets.push({
      foot: stance.foot,
      contactIndex: 0,
      startS: stance.anchor.startTime,
      durationS: stance.durationS,
      keyframes,
      bodyDisplacement: null,
    });
  }
  // Number the contacts per part in the same order the contact rows use.
  const counters = new Map<Foot, number>();
  for (const target of targets) {
    const next = counters.get(target.foot) ?? 0;
    target.contactIndex = next;
    counters.set(target.foot, next + 1);
  }
  if (motions !== undefined && motions.length > 0) attachBodyDisplacement(targets, motions);
  return targets;
}

/**
 * Integrate the measured ground-versus-root velocity over each contact's keyframes.
 *
 * The motion series is the body COM relative to the shared ground, one entry per keyframe in
 * playback order. The integral is the body displacement the rows must reproduce, so a stance that
 * slows the body and then pushes carries both phases into the fit instead of only its endpoints.
 */
function attachBodyDisplacement(
  targets: SlipContactTarget[],
  motions: readonly import("./contactMotion").ContactMotion[],
): void {
  const byKey = new Map<string, (typeof motions)[number]>();
  for (const foot of FEET) {
    motions.filter((motion) => motion.contact.foot === foot).forEach((motion, index) => {
      byKey.set(foot + ":" + index, motion);
    });
  }
  for (const target of targets) {
    const motion = byKey.get(target.foot + ":" + target.contactIndex);
    if (motion === undefined) continue;
    const count = Math.min(motion.indices.length, motion.relativeVelocity.length, target.keyframes.length);
    if (count < 2) continue;
    const displacement: Array<[number, number]> = [];
    let x = 0;
    let y = 0;
    let previous = motion.relativeVelocity[0] ?? [0, 0];
    displacement.push([0, 0]);
    for (let index = 1; index < count; index += 1) {
      const current = motion.relativeVelocity[index] ?? previous;
      const previousTime = motion.relativeTimes[index - 1] ?? 0;
      const currentTime = motion.relativeTimes[index] ?? previousTime;
      const step = currentTime - previousTime;
      x += (previous[0] + current[0]) * 0.5 * step;
      y += (previous[1] + current[1]) * 0.5 * step;
      displacement.push([x, y]);
      previous = current;
    }
    target.bodyDisplacement = displacement.slice(0, target.keyframes.length);
  }
}
