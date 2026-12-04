/**
 * Gait metrics from contact intervals.
 *
 * Step frequency uses consecutive contact starts. A stride is two consecutive contacts of the
 * same foot: root-motion clips measure the root travel between them; in-place clips place the
 * contacts on a virtual ground plane that moves at the estimated ground velocity. The in-place
 * value is an estimate and is labeled as such.
 *
 * A clip cut inside a stance (one foot is in contact both at the first and the last sample) is
 * a loop segment. For those clips the event statistics use circular time: the wrapped stance is
 * merged and the clip duration covers a whole number of cycles. Otherwise a boundary contact
 * would split into a fake extra step and a wrong stride.
 */

import type { ContactInterval, GaitMetrics } from "../../types/analysis";
import type { Foot } from "../../types/common";
import { FEET } from "../../types/common";
import { horizontalDistanceAt } from "./signal";
import type { GroundVelocity } from "./slip";
import { mean } from "./stats";

/** Everything the gait metrics need. */
export interface GaitInput {
  durationS: number;
  /** Packed root world positions, 3 floats per sample. */
  rootPosition: Float32Array;
  /** Packed sole world positions per foot, 3 floats per sample. */
  footPosition: Record<Foot, Float32Array>;
  intervals: readonly ContactInterval[];
  /** Root-motion classification used for the stride definition. */
  mode: "root-motion" | "in-place";
  /** Virtual ground velocity of an in-place clip, or null when unavailable. */
  groundVelocity: GroundVelocity | null;
  /** True when the clip was cut inside a stance and event statistics use circular time. */
  circular?: boolean;
  /**
   * True when the clip repeats and its event statistics may use circular time. A one-shot
   * in-place transition keeps linear event statistics. Defaults to true for older callers.
   */
  loop?: boolean;
}

interface Onset {
  time: number;
  index: number;
}

interface StanceSet {
  onsets: Onset[];
  durations: number[];
}

function footOrder(foot: Foot): number {
  return foot === "left" ? 0 : 1;
}

function sortIntervals(intervals: readonly ContactInterval[]): ContactInterval[] {
  return [...intervals].sort((a, b) =>
    a.startTime === b.startTime
      ? a.startIndex === b.startIndex
        ? footOrder(a.foot) - footOrder(b.foot)
        : a.startIndex - b.startIndex
      : a.startTime - b.startTime,
  );
}

function sortFootIntervals(intervals: readonly ContactInterval[], foot: Foot): ContactInterval[] {
  return sortIntervals(intervals.filter((interval) => interval.foot === foot));
}

/** Merge a stance that straddles the clip boundary back into one circular stance. */
function stanceSet(
  intervals: readonly ContactInterval[],
  foot: Foot,
  sampleCount: number,
  circular: boolean,
): StanceSet {
  const ordered = sortFootIntervals(intervals, foot);
  if (ordered.length === 0) return { onsets: [], durations: [] };
  const linear: StanceSet = {
    onsets: ordered.map((interval) => ({ time: interval.startTime, index: interval.startIndex })),
    durations: ordered.map((interval) => interval.durationS),
  };
  if (!circular || ordered.length < 2) return linear;
  const first = ordered[0] as ContactInterval;
  const last = ordered[ordered.length - 1] as ContactInterval;
  const wrapped = first.startIndex === 0 && last.endIndex === sampleCount - 1;
  if (!wrapped) return linear;
  const onsets = ordered.slice(1).map((interval) => ({ time: interval.startTime, index: interval.startIndex }));
  const durations = ordered.slice(1).map((interval, offset) =>
    offset === ordered.length - 2 ? interval.durationS + first.durationS : interval.durationS,
  );
  return { onsets, durations };
}

function meanStanceDuration(stances: StanceSet): number | null {
  return stances.durations.length === 0 ? null : mean(stances.durations);
}

function stanceRatioOf(stances: StanceSet, durationS: number): number | null {
  if (!(durationS > 0) || stances.durations.length === 0) return null;
  let total = 0;
  for (const duration of stances.durations) total += duration;
  return total / durationS;
}

/** Total horizontal path length of the root, m. */
function rootPathLength(rootPosition: Float32Array): number {
  const count = Math.floor(rootPosition.length / 3);
  let total = 0;
  for (let index = 1; index < count; index += 1) {
    total += horizontalDistanceAt(rootPosition, index - 1, rootPosition, index);
  }
  return total;
}

function linearStrideForFoot(
  foot: Foot,
  intervals: readonly ContactInterval[],
  input: GaitInput,
): number | null {
  const ordered = sortFootIntervals(intervals, foot);
  if (ordered.length < 2) return null;
  const positions = input.footPosition[foot];
  const strides: number[] = [];
  for (let index = 1; index < ordered.length; index += 1) {
    const previous = ordered[index - 1] as ContactInterval;
    const current = ordered[index] as ContactInterval;
    let distance = 0;
    if (input.mode === "root-motion") {
      distance = horizontalDistanceAt(input.rootPosition, previous.startIndex, input.rootPosition, current.startIndex);
    } else {
      if (input.groundVelocity === null) return null;
      const ground = input.groundVelocity;
      // Ground-frame plant position = world position - groundVelocity * time.
      const previousX = (positions[previous.startIndex * 3] ?? 0) - ground.x * previous.startTime;
      const previousY = (positions[previous.startIndex * 3 + 1] ?? 0) - ground.y * previous.startTime;
      const currentX = (positions[current.startIndex * 3] ?? 0) - ground.x * current.startTime;
      const currentY = (positions[current.startIndex * 3 + 1] ?? 0) - ground.y * current.startTime;
      distance = Math.hypot(currentX - previousX, currentY - previousY);
    }
    if (distance > 1e-6) strides.push(distance);
  }
  return strides.length === 0 ? null : mean(strides);
}

/**
 * Stride of one foot on circular time: the distance between consecutive plant positions,
 * wrapping the last plant to the first plant of the next loop.
 */
function circularStrideForFoot(
  foot: Foot,
  stances: StanceSet,
  input: GaitInput,
  sampleCount: number,
): number | null {
  const onsets = stances.onsets;
  if (onsets.length === 0) return null;
  const root = input.rootPosition;
  const netX = (root[(sampleCount - 1) * 3] ?? 0) - (root[0] ?? 0);
  const netY = (root[(sampleCount - 1) * 3 + 1] ?? 0) - (root[1] ?? 0);
  const positions = input.footPosition[foot];
  const strides: number[] = [];
  for (let index = 0; index < onsets.length; index += 1) {
    const current = onsets[index] as Onset;
    const nextIndex = index + 1 < onsets.length ? index + 1 : 0;
    const next = onsets[nextIndex] as Onset;
    let distance = 0;
    if (input.mode === "root-motion") {
      if (nextIndex !== 0) {
        distance = horizontalDistanceAt(root, current.index, root, next.index);
      } else {
        const nextX = (root[next.index * 3] ?? 0) + netX - (root[current.index * 3] ?? 0);
        const nextY = (root[next.index * 3 + 1] ?? 0) + netY - (root[current.index * 3 + 1] ?? 0);
        distance = Math.hypot(nextX, nextY);
      }
    } else {
      if (input.groundVelocity === null) return null;
      const ground = input.groundVelocity;
      // Ground-frame plant position = world position - groundVelocity * time. The wrapped next
      // plant belongs to the next loop, one clip duration later.
      const currentX = (positions[current.index * 3] ?? 0) - ground.x * current.time;
      const currentY = (positions[current.index * 3 + 1] ?? 0) - ground.y * current.time;
      let nextX: number;
      let nextY: number;
      if (nextIndex !== 0) {
        nextX = (positions[next.index * 3] ?? 0) - ground.x * next.time;
        nextY = (positions[next.index * 3 + 1] ?? 0) - ground.y * next.time;
      } else {
        nextX = (positions[next.index * 3] ?? 0) - ground.x * (next.time + input.durationS);
        nextY = (positions[next.index * 3 + 1] ?? 0) - ground.y * (next.time + input.durationS);
      }
      distance = Math.hypot(nextX - currentX, nextY - currentY);
    }
    if (distance > 1e-6) strides.push(distance);
  }
  return strides.length === 0 ? null : mean(strides);
}

/** Mean onset phase per foot over the circular cycle, in 0..1. */
function circularPhase(stances: StanceSet, cycleDurationS: number): number | null {
  if (stances.onsets.length === 0 || !(cycleDurationS > 0)) return null;
  let total = 0;
  for (const onset of stances.onsets) {
    const phase = ((onset.time % cycleDurationS) + cycleDurationS) % cycleDurationS;
    total += phase / cycleDurationS;
  }
  return total / stances.onsets.length;
}

function computeCircularGait(input: GaitInput, sampleCount: number): GaitMetrics {
  const circular = true;
  const stances: Record<Foot, StanceSet> = {
    left: stanceSet(input.intervals, "left", sampleCount, circular),
    right: stanceSet(input.intervals, "right", sampleCount, circular),
  };
  const totalStances = stances.left.durations.length + stances.right.durations.length;
  const cycles = Math.max(1, Math.round(totalStances / 2));
  const stepFrequencySpm = input.durationS > 0 && totalStances > 0 ? (totalStances / input.durationS) * 60 : null;
  const cycleFrequencyCpm = input.durationS > 0 ? (cycles / input.durationS) * 60 : null;

  const strides: Record<Foot, number | null> = {
    left: circularStrideForFoot("left", stances.left, input, sampleCount),
    right: circularStrideForFoot("right", stances.right, input, sampleCount),
  };
  const availableStrides = FEET.map((foot) => strides[foot]).filter((value): value is number => value !== null);
  const strideLengthM = availableStrides.length > 0 ? mean(availableStrides) : null;
  const stepLengthM = strideLengthM === null ? null : strideLengthM / 2;
  const strideSource: GaitMetrics["strideSource"] =
    strideLengthM === null ? "unavailable" : input.mode === "root-motion" ? "root-motion" : "in-place-estimate";

  const stepLengthDeltaM =
    strides.left !== null && strides.right !== null ? Math.abs(strides.left - strides.right) / 2 : null;

  const durations: Record<Foot, number | null> = {
    left: meanStanceDuration(stances.left),
    right: meanStanceDuration(stances.right),
  };
  const stanceDurationDeltaS =
    durations.left !== null && durations.right !== null ? Math.abs(durations.left - durations.right) : null;

  const ratios: Record<Foot, number | null> = {
    left: stanceRatioOf(stances.left, input.durationS),
    right: stanceRatioOf(stances.right, input.durationS),
  };
  const availableRatios = FEET.map((foot) => ratios[foot]).filter((value): value is number => value !== null);
  const stanceRatio = availableRatios.length > 0 ? mean(availableRatios) : null;

  const cycleDurationS = cycles > 0 ? input.durationS / cycles : input.durationS;
  const leftPhase = circularPhase(stances.left, cycleDurationS);
  const rightPhase = circularPhase(stances.right, cycleDurationS);
  let phaseOffset: number | null = null;
  if (leftPhase !== null && rightPhase !== null) {
    const difference = Math.abs(leftPhase - rightPhase);
    phaseOffset = difference > 0.5 ? 1 - difference : difference;
  }

  return {
    stepFrequencySpm,
    cycleFrequencyCpm,
    strideLengthM,
    stepLengthM,
    strideSource,
    stanceRatio,
    stanceDurationDeltaS,
    stepLengthDeltaM,
    phaseOffset,
  };
}

function computeLinearGait(input: GaitInput): GaitMetrics {
  const order = sortIntervals(input.intervals);
  const starts = order.map((interval) => interval.startTime);
  let stepFrequencySpm: number | null = null;
  if (starts.length >= 2) {
    const first = starts[0] as number;
    const last = starts[starts.length - 1] as number;
    const span = last - first;
    if (span > 0) stepFrequencySpm = ((starts.length - 1) / span) * 60;
  }

  const cycleGaps: number[] = [];
  for (const foot of FEET) {
    const footIntervals = sortFootIntervals(input.intervals, foot);
    for (let index = 1; index < footIntervals.length; index += 1) {
      const gap = (footIntervals[index] as ContactInterval).startTime - (footIntervals[index - 1] as ContactInterval).startTime;
      if (gap > 0) cycleGaps.push(gap);
    }
  }
  const meanCycleGap = mean(cycleGaps);
  const cycleFrequencyCpm = meanCycleGap !== null && meanCycleGap > 0 ? 60 / meanCycleGap : null;

  const strides: Record<Foot, number | null> = {
    left: linearStrideForFoot("left", input.intervals, input),
    right: linearStrideForFoot("right", input.intervals, input),
  };
  const availableStrides = FEET.map((foot) => strides[foot]).filter((value): value is number => value !== null);
  let strideLengthM = availableStrides.length > 0 ? mean(availableStrides) : null;
  let strideSource: GaitMetrics["strideSource"] =
    strideLengthM === null
      ? "unavailable"
      : input.mode === "root-motion"
        ? "root-motion"
        : input.groundVelocity !== null
          ? "in-place-estimate"
          : "unavailable";
  const contactCount = input.intervals.length;
  // A clip can hold a single cycle without a stance that crosses the clip boundary. There is no
  // same-foot pair then, so the stride is estimated from the traveled path and the step count:
  // the path covers half a stride per contact.
  if (strideLengthM === null && contactCount >= 2) {
    if (input.mode === "root-motion") {
      const path = rootPathLength(input.rootPosition);
      if (path > 0.1) {
        strideLengthM = (path * 2) / contactCount;
        strideSource = "root-motion";
      }
    } else if (input.groundVelocity !== null) {
      // In-place: the body travels at the ground speed, so one cycle covers
      // |groundVelocity| * cycleDuration. The cycle duration comes from the same-foot gaps when
      // available, otherwise from the step frequency (two steps per cycle).
      const bodySpeed = Math.hypot(input.groundVelocity.x, input.groundVelocity.y);
      const cycleDurationS =
        meanCycleGap !== null && meanCycleGap > 0
          ? meanCycleGap
          : stepFrequencySpm !== null && stepFrequencySpm > 0
            ? 120 / stepFrequencySpm
            : null;
      if (bodySpeed > 0.05 && cycleDurationS !== null && cycleDurationS > 0) {
        strideLengthM = bodySpeed * cycleDurationS;
        strideSource = "in-place-estimate";
      }
    }
  }
  const stepLengthM = strideLengthM === null ? null : strideLengthM / 2;

  const stepLengthDeltaM =
    strides.left !== null && strides.right !== null ? Math.abs(strides.left - strides.right) / 2 : null;

  const durations: Record<Foot, number | null> = { left: null, right: null };
  for (const foot of FEET) {
    const footIntervals = input.intervals.filter((interval) => interval.foot === foot);
    if (footIntervals.length === 0) continue;
    let total = 0;
    for (const interval of footIntervals) total += interval.durationS;
    durations[foot] = total / footIntervals.length;
  }
  const stanceDurationDeltaS =
    durations.left !== null && durations.right !== null ? Math.abs(durations.left - durations.right) : null;

  const ratios: Record<Foot, number | null> = { left: null, right: null };
  if (input.durationS > 0) {
    for (const foot of FEET) {
      const footIntervals = input.intervals.filter((interval) => interval.foot === foot);
      if (footIntervals.length === 0) continue;
      let total = 0;
      for (const interval of footIntervals) total += interval.durationS;
      ratios[foot] = total / input.durationS;
    }
  }
  const availableRatios = FEET.map((foot) => ratios[foot]).filter((value): value is number => value !== null);
  const stanceRatio = availableRatios.length > 0 ? mean(availableRatios) : null;

  const phaseOffset = computeLinearPhaseOffset(order);
  return {
    stepFrequencySpm,
    cycleFrequencyCpm,
    strideLengthM,
    stepLengthM,
    strideSource,
    stanceRatio,
    stanceDurationDeltaS,
    stepLengthDeltaM,
    phaseOffset,
  };
}

function computeLinearPhaseOffset(order: readonly ContactInterval[]): number | null {
  if (order.length < 3) return null;
  const gaps: number[] = [];
  for (let index = 1; index < order.length; index += 1) {
    const gap = (order[index] as ContactInterval).startTime - (order[index - 1] as ContactInterval).startTime;
    if (gap > 0) gaps.push(gap);
  }
  const meanGap = mean(gaps);
  if (meanGap === null || !(meanGap > 0)) return null;
  const candidates: number[] = [];
  for (let index = 1; index < order.length; index += 1) {
    const previous = order[index - 1] as ContactInterval;
    const current = order[index] as ContactInterval;
    if (previous.foot === current.foot) continue;
    const gap = current.startTime - previous.startTime;
    if (!(gap > 0)) continue;
    candidates.push(Math.min(1, Math.max(0, gap / (2 * meanGap))));
  }
  if (candidates.length === 0) return null;
  return mean(candidates);
}

/** One merged stance phase of an in-place clip. */
interface StancePhase {
  onsetTime: number;
  onsetIndex: number;
  durationS: number;
}

/** Stance phases whose onsets are closer than this count as one step event, s. */
const FLAT_ONSET_EPSILON_S = 0.05;

/**
 * Merge and filter the contact intervals of one foot into stance phases.
 * Contact detection can split one stance into fragments when the sole speed crosses the exit
 * threshold during a heel-to-toe roll; short gaps are merged and very short phases dropped so
 * the gait event statistics follow the real footfalls.
 */
function groupStancePhases(
  intervals: readonly ContactInterval[],
  foot: Foot,
  durationS: number,
): StancePhase[] {
  const mergeGapS = Math.min(0.25, Math.max(0.1, durationS * 0.15));
  const minStanceS = Math.max(0.05, durationS * 0.08);
  const groups: StancePhase[] = [];
  for (const interval of sortFootIntervals(intervals, foot)) {
    const last = groups[groups.length - 1];
    if (last !== undefined) {
      const gap = interval.startTime - (last.onsetTime + last.durationS);
      if (gap <= mergeGapS) {
        last.durationS = Math.max(last.durationS, interval.endTime - last.onsetTime);
        continue;
      }
    }
    groups.push({ onsetTime: interval.startTime, onsetIndex: interval.startIndex, durationS: interval.durationS });
  }
  return groups.filter((group) => group.durationS >= minStanceS);
}

/** Number of distinct step events: stance phases clustered by their onset time. */
function countStepPhases(left: readonly StancePhase[], right: readonly StancePhase[]): number {
  const onsets: number[] = [];
  for (const phase of [...left, ...right]) onsets.push(phase.onsetTime);
  onsets.sort((a, b) => a - b);
  let count = 0;
  let previous = Number.NEGATIVE_INFINITY;
  for (const onset of onsets) {
    if (onset - previous > FLAT_ONSET_EPSILON_S) {
      count += 1;
      previous = onset;
    }
  }
  return count;
}

/**
 * In-place gait statistics. The clip is treated as a loop segment: the virtual ground moves at
 * the body speed, so one cycle covers |groundVelocity| * cycleDuration. Event statistics use the
 * merged stance phases, which keeps them stable when the contact detector splits a stance.
 */
function computeInPlaceGait(input: GaitInput, sampleCount: number): GaitMetrics {
  const phases: Record<Foot, StancePhase[]> = {
    left: groupStancePhases(input.intervals, "left", input.durationS),
    right: groupStancePhases(input.intervals, "right", input.durationS),
  };
  const steps = countStepPhases(phases.left, phases.right);
  const stepFrequencySpm = steps >= 2 && input.durationS > 0 ? (steps / input.durationS) * 60 : null;
  const cycleFrequencyCpm = steps >= 2 && input.durationS > 0 ? (steps / (2 * input.durationS)) * 60 : null;
  const cycles = steps >= 2 ? Math.max(1, Math.round(steps / 2)) : 0;
  const cycleDurationS = cycles > 0 ? input.durationS / cycles : null;

  const strides: Record<Foot, number | null> = { left: null, right: null };
  // A stride needs at least two step events; a single contact cannot define a cycle.
  if (steps >= 2) {
    for (const foot of FEET) {
      const footPhases = phases[foot];
      if (footPhases.length === 0) continue;
      const stanceSetForFoot: StanceSet = {
        onsets: footPhases.map((phase) => ({ time: phase.onsetTime, index: phase.onsetIndex })),
        durations: footPhases.map((phase) => phase.durationS),
      };
      strides[foot] = circularStrideForFoot(foot, stanceSetForFoot, input, sampleCount);
    }
  }
  const availableStrides = FEET.map((foot) => strides[foot]).filter((value): value is number => value !== null);
  let strideLengthM = availableStrides.length > 0 ? mean(availableStrides) : null;
  let strideSource: GaitMetrics["strideSource"] = strideLengthM === null ? "unavailable" : "in-place-estimate";
  // A single stance per foot has no same-foot pair, so fall back to the body speed times one cycle.
  if (strideLengthM === null && input.groundVelocity !== null && cycleDurationS !== null) {
    const bodySpeed = Math.hypot(input.groundVelocity.x, input.groundVelocity.y);
    if (bodySpeed > 0.05) {
      strideLengthM = bodySpeed * cycleDurationS;
      strideSource = "in-place-estimate";
    }
  }
  const stepLengthM = strideLengthM === null ? null : strideLengthM / 2;
  const stepLengthDeltaM =
    strides.left !== null && strides.right !== null ? Math.abs(strides.left - strides.right) / 2 : null;

  const meanDurations: Record<Foot, number | null> = {
    left: phases.left.length === 0 ? null : mean(phases.left.map((phase) => phase.durationS)),
    right: phases.right.length === 0 ? null : mean(phases.right.map((phase) => phase.durationS)),
  };
  const stanceDurationDeltaS =
    meanDurations.left !== null && meanDurations.right !== null
      ? Math.abs(meanDurations.left - meanDurations.right)
      : null;

  const ratios: Record<Foot, number | null> = { left: null, right: null };
  if (input.durationS > 0) {
    for (const foot of FEET) {
      const footPhases = phases[foot];
      if (footPhases.length === 0) continue;
      let total = 0;
      for (const phase of footPhases) total += phase.durationS;
      ratios[foot] = total / input.durationS;
    }
  }
  const availableRatios = FEET.map((foot) => ratios[foot]).filter((value): value is number => value !== null);
  const stanceRatio = availableRatios.length > 0 ? mean(availableRatios) : null;

  let phaseOffset: number | null = null;
  if (cycleDurationS !== null && cycleDurationS > 0) {
    const footPhase = (foot: Foot): number | null => {
      const footPhases = phases[foot];
      if (footPhases.length === 0) return null;
      let total = 0;
      for (const phase of footPhases) {
        const wrapped = ((phase.onsetTime % cycleDurationS) + cycleDurationS) % cycleDurationS;
        total += wrapped / cycleDurationS;
      }
      return total / footPhases.length;
    };
    const leftPhase = footPhase("left");
    const rightPhase = footPhase("right");
    if (leftPhase !== null && rightPhase !== null) {
      const difference = Math.abs(leftPhase - rightPhase);
      phaseOffset = difference > 0.5 ? 1 - difference : difference;
    }
  }

  return {
    stepFrequencySpm,
    cycleFrequencyCpm,
    strideLengthM,
    stepLengthM,
    strideSource,
    stanceRatio,
    stanceDurationDeltaS,
    stepLengthDeltaM,
    phaseOffset,
  };
}

/** Compute every gait metric. Nulls mean the input cannot support the metric. */
export function computeGait(input: GaitInput): GaitMetrics {
  const sampleCount = Math.floor(input.rootPosition.length / 3);
  const loop = input.loop !== false;
  // A repeating in-place clip is a loop segment; its event statistics are stable only in
  // circular time. A one-shot in-place transition uses the linear event statistics instead.
  if (input.mode === "in-place" && loop && sampleCount >= 2) return computeInPlaceGait(input, sampleCount);
  if (input.circular === true && loop && sampleCount >= 2) return computeCircularGait(input, sampleCount);
  return computeLinearGait(input);
}
