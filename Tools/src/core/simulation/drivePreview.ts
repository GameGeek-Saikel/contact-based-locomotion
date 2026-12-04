import type { AnalysisResult } from "../../types/analysis";
import type { Foot } from "../../types/common";
import { FEET } from "../../types/common";
import type { AnimationProfile, ContactSegment } from "../../types/profile";
import { clamp } from "../../lib/misc";
import { logicalContacts } from "../analysis/loop";
import type { LogicalContact } from "../analysis/loop";
import { interpolateScalar } from "../analysis/series";
import { measurePreviewGroundVelocity, resolveGroundVelocity } from "../generate/contactMotion";
import { buildContactBodyTrack } from "../generate/contactBody";
import { isInPlaceTurn } from "../generate/pureAnimation";
import { shapeCumulative } from "../profile/shape";

/** CBL impulse quantum, kg m/s. The kernel quantizes every authored impulse once per plant. */
export const IMPULSE_QUANTUM = 1 / 65536;

/** Smallest tick interval the simulation accepts, s. */
export const MIN_STEP_S = 1e-6;
/** Passes used to iterate a loop cycle onto its closed orbit. */
const CLOSED_ORBIT_MAX_PASSES = 24;
/** Speed change below which a loop cycle counts as closed, m/s. */
const CLOSED_ORBIT_TOLERANCE_MPS = 1e-4;

/** One sampled state of the CBL preview. */
export interface PreviewDriveSample {
  /** Body-center velocity relative to the fixed ground, world XY, m/s. */
  velocity: [number, number];
  /** Body-center displacement relative to the cycle start, world XY, m. */
  displacement: [number, number];
}

/** The CBL drive replayed on the studio preview ground. */
export interface PreviewDriveTrack {
  /** Sample time from the cycle start, s. Length is sampleCount. */
  times: Float32Array;
  /** Packed world XY velocity, 2 floats per sample. */
  velocity: Float32Array;
  /** Packed world XY displacement from the cycle start, 2 floats per sample. */
  displacement: Float32Array;
  sampleCount: number;
  durationS: number;
  tickRateHz: number;
  loop: boolean;
  /** Displacement the body accumulates over one full cycle, world XY, m. */
  cycleDisplacement: [number, number];
  /** Velocity at the cycle start, world XY, m/s. */
  initialVelocity: [number, number];
  /** Velocity at the cycle end, world XY, m/s. */
  finalVelocity: [number, number];
  /**
   * Largest authored sole drift from its own touchdown over this cycle, m.
   *
   * This is heel-to-toe roll and probe hand-off in the source animation, not CBL slip: a rolling
   * foot rotates about its pinned point. The CBL consistency test reads the speed deviation.
   */
  maxSoleDriftM: number;
  /** Largest deviation of the body speed from the cycle-start speed, m/s. */
  maxSpeedDeviationMps: number;
}

/** Body-center motion of the authored clip, measured against the shared ground. */
export interface ReferenceBodyTrack {
  /** Sample times from the clip start, s. */
  times: Float32Array;
  /** Packed world XY body-ground velocity, 2 floats per sample. */
  velocity: Float32Array;
  /** Packed world XY body-ground displacement from the clip start, 2 floats per sample. */
  displacement: Float32Array;
  sampleCount: number;
  durationS: number;
  loop: boolean;
  /** Displacement one full cycle accumulates, world XY, m. */
  cycleDisplacement: [number, number];
}

/** Inputs of one CBL preview simulation. */
export interface PreviewDriveInput {
  analysis: AnalysisResult;
  animation: AnimationProfile;
  mass: number;
  tickRateHz: number;
  /** Explicit start velocity, m/s. Defaults to the measured cycle speed; the preview uses it to
   * iterate a loop to its CBL fixed point. */
  initialVelocity?: [number, number];
  /**
   * Iterate a loop cycle onto its closed orbit before returning it.
   *
   * A loop is one periodic plant sequence. Replaying a single pass from the measured speed
   * leaves any velocity error the rows carry at the seam, which is exactly where a wrapped
   * stance lives. The closed orbit is the cycle the kernel actually repeats, so the generator
   * scores rows on it and the preview shows it.
   */
  periodic?: boolean;
}

/** One contact window of one logical stance, in cycle time. */
export interface DriveInterval {
  foot: Foot;
  contactIndex: number;
  row: ContactSegment | undefined;
  /** Window start, s. Negative for a loop stance that started in the previous cycle. */
  startS: number;
  /** Window end, s. May exceed the clip duration for the next-cycle occurrence. */
  endS: number;
  /** Measured body-ground speed at this logical touchdown, m/s. */
  touchdownSpeed: number;
}

/** Per-tick state of one loaded plant. */
interface PlantState {
  interval: DriveInterval;
  /** Touchdown time; the plant is loaded from here to release. */
  openTimeS: number;
  /** Drive enable time; drive runs from here to release. */
  enableTimeS: number;
  releaseTimeS: number;
  driveEnabled: boolean;
  direction: [number, number];
  driveQuanta: number;
  deliveredQuanta: number;
}

function clamp01(value: number): number {
  return clamp(value, 0, 1);
}

function quantize(impulse: number): number {
  if (!Number.isFinite(impulse) || impulse <= 0) return 0;
  return Math.round(impulse / IMPULSE_QUANTUM);
}

function hasHorizontalMotion(values: Float32Array, sampleCount: number): boolean {
  for (let index = 0; index < sampleCount; index += 1) {
    if (Math.hypot(values[index * 3] ?? 0, values[index * 3 + 1] ?? 0) > 1e-6) return true;
  }
  return false;
}

/** Interpolate one XY component of a packed 3-float series at a time. */
function interpolateHorizontalComponent(
  values: Float32Array,
  analysis: AnalysisResult,
  time: number,
  component: 0 | 1,
): number {
  const series = analysis.series;
  if (series.sampleCount === 0) return 0;
  const raw = Math.max(0, Math.min(series.sampleCount - 1, time * series.sampleRate));
  const before = Math.floor(raw);
  const after = Math.min(series.sampleCount - 1, before + 1);
  const ratio = raw - before;
  const a = values[before * 3 + component] ?? 0;
  const b = values[after * 3 + component] ?? a;
  return a + (b - a) * ratio;
}

/**
 * Horizontal velocity of the model center at a clip time.
 *
 * CBL applies the impulse at the fixed model center, not at the COM and not at a capsule center:
 * the capsule deforms over slopes, and the COM shifts with the limbs. The root bone is that fixed
 * center, so its velocity is the body-ground quantity the inverse solve targets.
 */
function bodyVelocityAt(analysis: AnalysisResult, time: number): [number, number] {
  const series = analysis.series;
  const hipsVelocity = series.hipsVelocity;
  if (hipsVelocity !== undefined) {
    const count = Math.min(series.sampleCount, Math.floor(hipsVelocity.length / 3));
    if (count > 0 && hasHorizontalMotion(hipsVelocity, count)) {
      return [
        interpolateHorizontalComponent(hipsVelocity, analysis, time, 0),
        interpolateHorizontalComponent(hipsVelocity, analysis, time, 1),
      ];
    }
  }
  const hipsPosition = series.hipsPosition;
  const dt = series.sampleRate > 0 ? 1 / series.sampleRate : 0;
  if (hipsPosition !== undefined && dt > 0 && series.sampleCount >= 2) {
    const index = Math.min(series.sampleCount - 2, Math.max(0, Math.round(time * series.sampleRate)));
    return [
      ((hipsPosition[(index + 1) * 3] ?? 0) - (hipsPosition[index * 3] ?? 0)) / dt,
      ((hipsPosition[(index + 1) * 3 + 1] ?? 0) - (hipsPosition[index * 3 + 1] ?? 0)) / dt,
    ];
  }
  const count = Math.min(series.sampleCount, Math.floor(series.rootVelocity.length / 3));
  if (count > 0 && hasHorizontalMotion(series.rootVelocity, count)) {
    return [
      interpolateHorizontalComponent(series.rootVelocity, analysis, time, 0),
      interpolateHorizontalComponent(series.rootVelocity, analysis, time, 1),
    ];
  }
  if (count >= 2 && dt > 0) {
    const index = Math.min(count - 2, Math.max(0, Math.round(time * series.sampleRate)));
    return [
      ((series.rootPosition[(index + 1) * 3] ?? 0) - (series.rootPosition[index * 3] ?? 0)) / dt,
      ((series.rootPosition[(index + 1) * 3 + 1] ?? 0) - (series.rootPosition[index * 3 + 1] ?? 0)) / dt,
    ];
  }
  return [0, 0];
}

/** Ground-relative body velocity at the clip start, world XY, m/s. */
function initialBodyVelocity(
  analysis: AnalysisResult,
  loop: boolean,
  reference: ReferenceBodyTrack | null,
): [number, number] | null {
  if (reference !== null) {
    // A closed loop holds any start speed. The preview starts it at the measured cycle mean, which
    // is the stable display speed; the reference track itself keeps the per-sample profile.
    if (loop && reference.durationS > 0) {
      return [
        reference.cycleDisplacement[0] / reference.durationS,
        reference.cycleDisplacement[1] / reference.durationS,
      ];
    }
    const sample = sampleReferenceBody(reference, 0);
    if (sample !== null) return sample.velocity;
  }
  if (loop) {
    // A loop already carries its cycle inertia. The pinned shared ground is the speed the primary
    // rows solve for, so starting there keeps a correct solve at zero slip through the first plant.
    const ground = measurePreviewGroundVelocity(analysis);
    if (ground !== null) return [-ground[0], -ground[1]];
  }
  const ground = resolveGroundVelocity(analysis) ?? analysis.groundVelocity ?? [0, 0];
  const body = bodyVelocityAt(analysis, 0);
  const velocity: [number, number] = [body[0] - ground[0], body[1] - ground[1]];
  if (!Number.isFinite(velocity[0]) || !Number.isFinite(velocity[1])) return null;
  if (loop && Math.hypot(velocity[0], velocity[1]) < 1e-6) return null;
  return velocity;
}

/** Per-foot logical stances in the same order the generator numbers its contact rows. */
function animationStances(analysis: AnalysisResult, animation: AnimationProfile): Array<{
  stance: LogicalContact;
  row: ContactSegment | undefined;
  contactIndex: number;
}> {
  const result: Array<{ stance: LogicalContact; row: ContactSegment | undefined; contactIndex: number }> = [];
  const stances = logicalContacts(analysis.contacts);
  for (const foot of FEET) {
    const footStances = stances.filter((stance) => stance.foot === foot);
    footStances.forEach((stance, contactIndex) => {
      result.push({
        stance,
        row: animation.contacts.find(
          (contact) => contact.part === foot && contact.contactIndex === contactIndex,
        ),
        contactIndex,
      });
    });
  }
  return result;
}

/** Half-open tick window of one contact interval on the simulation grid. */
export interface TickWindow {
  /** First tick at which the plant is loaded; negative for a seam plant that began last cycle. */
  startTick: number;
  /** First tick at which the plant is released; always after {@link startTick}. */
  endTick: number;
}

/**
 * Tick window of one contact interval.
 *
 * Load, release, and the plant clock must agree on the same tick. Rounding the start time up
 * on its own (`ceil(startS * rate)`) can land one tick after the tick that first loads the plant,
 * so the plant loads on its first tick without delivering any drive. That lost impulse is a
 * visible speed dip at every touchdown whose time is not exactly on the grid, and a wrapped
 * stance carries the dip through its whole single support. Deriving all three from one window
 * keeps a wrapped tail on the same trajectory as a normal plant.
 */
export function intervalTickWindow(startS: number, endS: number, tickRateHz: number): TickWindow {
  const startTick = Math.ceil((startS - MIN_STEP_S) * tickRateHz - 1e-9);
  const endTick = Math.ceil((endS - MIN_STEP_S) * tickRateHz - 1e-9);
  return { startTick, endTick: Math.max(startTick + 1, endTick) };
}

/** Contact windows for one simulated cycle, including the seam plant that started last cycle. */
export function buildIntervals(
  analysis: AnalysisResult,
  animation: AnimationProfile,
  durationS: number,
  loop: boolean,
  reference: ReferenceBodyTrack | null,
): DriveInterval[] {
  const intervals: DriveInterval[] = [];
  for (const entry of animationStances(analysis, animation)) {
    const { stance, row, contactIndex } = entry;
    const anchor = stance.anchor;
    const measured = reference === null ? null : sampleReferenceBody(reference, anchor.startTime);
    const touchdown = measured === null ? bodyVelocityAt(analysis, anchor.startTime) : measured.velocity;
    const ground = analysis.groundVelocity ?? resolveGroundVelocity(analysis) ?? [0, 0];
    const touchdownSpeed = measured === null
      ? Math.hypot(touchdown[0] - ground[0], touchdown[1] - ground[1])
      : Math.hypot(touchdown[0], touchdown[1]);
    if (!loop || !stance.wrapped) {
      intervals.push({
        foot: stance.foot,
        contactIndex,
        row,
        startS: anchor.startTime,
        endS: anchor.endTime,
        touchdownSpeed,
      });
      continue;
    }
    const head = stance.fragments.find((fragment) => fragment.loopWrapContinuation === true);
    if (head === undefined) {
      intervals.push({
        foot: stance.foot,
        contactIndex,
        row,
        startS: anchor.startTime,
        endS: anchor.endTime,
        touchdownSpeed,
      });
      continue;
    }
    // The plant that is already loaded at the cycle start began one full clip before its anchor:
    // shifting the anchor by the clip duration lands on the previous cycle's copy of this stance.
    intervals.push({
      foot: stance.foot,
      contactIndex,
      row,
      startS: anchor.startTime - durationS,
      endS: head.endTime,
      touchdownSpeed,
    });
    // The same plant lays its next tail inside this cycle and continues past the seam.
    intervals.push({
      foot: stance.foot,
      contactIndex,
      row,
      startS: anchor.startTime,
      endS: durationS + head.endTime,
      touchdownSpeed,
    });
  }
  intervals.sort((left, right) => left.startS - right.startS);
  return intervals;
}

/** Advance one plant over a tick and return its world impulse, kg m/s. */
function stepPlant(state: PlantState, timeS: number, stepS: number, yaw: number): [number, number] {
  if (state.releaseTimeS <= timeS + MIN_STEP_S) return [0, 0];
  const row = state.interval.row;
  if (row === undefined) return [0, 0];

  const driveWindow = state.releaseTimeS - state.enableTimeS;
  let driveShare = 0;
  if (!state.driveEnabled && timeS + stepS + MIN_STEP_S >= state.enableTimeS) {
    state.driveEnabled = true;
    const magnitude = Math.hypot(row.impulse[0], row.impulse[1]);
    const cos = Math.cos(yaw);
    const sin = Math.sin(yaw);
    const worldX = row.impulse[0] * cos - row.impulse[1] * sin;
    const worldY = row.impulse[0] * sin + row.impulse[1] * cos;
    const length = Math.hypot(worldX, worldY);
    state.direction = length > 1e-9 ? [worldX / length, worldY / length] : [0, 0];
    state.driveQuanta = quantize(magnitude);
    // The preview is one continuous pass of a single animation, so a plant already loaded at the
    // cycle start (a stance whose fragments wrap the loop seam) has spent part of its delivery
    // window before time zero. Start from that elapsed share instead of zero: the stance then
    // delivers its authored impulse exactly once per cycle, split across its two fragments, and
    // the cycle net stays the sum of the rows. Restarting at zero re-delivers the pre-seam share
    // and inflates a wrapped row, which a fitted row set then has to cancel.
    const elapsedBeforeCycle = Math.max(0, -state.enableTimeS);
    const startShare = driveWindow > MIN_STEP_S ? clamp01(elapsedBeforeCycle / driveWindow) : 0;
    state.deliveredQuanta = Math.round(state.driveQuanta * shapeCumulative(row.shape, startShare));
  }
  if (state.driveEnabled) {
    if (driveWindow > MIN_STEP_S) {
      const u = clamp01((timeS + stepS - state.enableTimeS) / driveWindow);
      const target = Math.round(state.driveQuanta * shapeCumulative(row.shape, u));
      driveShare = target - state.deliveredQuanta;
    }
  }

  state.deliveredQuanta += driveShare;
  const driveImpulse = driveShare * IMPULSE_QUANTUM;
  return [state.direction[0] * driveImpulse, state.direction[1] * driveImpulse];
}
/**
 * Replay the authored contact rows through the CBL plant map on the preview ground.
 *
 * The simulation uses the studio preview conditions: flat ground, no slope gravity, no external
 * resistance, and no power clip. Each plant opens on its analyzed contact, waits for its onset,
 * then delivers its quantized signed drive over the remaining window. The preview shows the
 * authored row without clipping it on a surface; a loop starts from its measured cycle speed and
 * includes the plant that crosses the seam.
 *
 * @returns The cycle track, or null when the clip has no authored rows or is not an in-place
 * motion this preview can drive.
 */
export function buildPreviewDriveTrack(input: PreviewDriveInput): PreviewDriveTrack | null {
  const { analysis, animation, mass } = input;
  const tickRateHz = input.tickRateHz;
  if (!(mass > 0) || !(tickRateHz > 0)) return null;
  if (analysis.rootMotionDetected !== "in-place") return null;
  if (animation.contacts.length === 0) return null;
  const series = analysis.series;
  if (series.sampleCount < 2) return null;
  const durationS = series.times[series.sampleCount - 1] ?? 0;
  if (!(durationS > 0)) return null;
  const loop = analysis.loop.mode === "loop";
  const reference = buildReferenceBodyTrack(analysis);
  const measuredInitial = initialBodyVelocity(analysis, loop, reference);
  if (measuredInitial === null) return null;
  const initialBase = input.initialVelocity ?? measuredInitial;
  const initial: [number, number] = [initialBase[0], initialBase[1]];
  const intervals = buildIntervals(analysis, animation, durationS, loop, reference);
  if (intervals.length === 0) return null;
  const tickWindows = new Map<DriveInterval, TickWindow>();
  for (const interval of intervals) {
    tickWindows.set(interval, intervalTickWindow(interval.startS, interval.endS, tickRateHz));
  }

  const step = 1 / tickRateHz;
  const tickCount = Math.max(1, Math.ceil(durationS / step - 1e-9));
  const sampleCount = tickCount + 1;
  // A loop is one periodic plant sequence. Starting at the measured speed and replaying one pass
  // leaves whatever velocity error the rows carry at the seam, where a wrapped stance lives.
  // Iterate the cycle map to its fixed point; the returned track is the cycle the kernel repeats.
  const closeOrbit = loop && input.periodic === true;
  const maxPasses = closeOrbit ? CLOSED_ORBIT_MAX_PASSES : 1;
  let cycleStartX = initial[0];
  let cycleStartY = initial[1];
  let times = new Float32Array(sampleCount);
  let velocity = new Float32Array(sampleCount * 2);
  let displacement = new Float32Array(sampleCount * 2);
  let velocityX = cycleStartX;
  let velocityY = cycleStartY;
  let positionX = 0;
  let positionY = 0;
  for (let pass = 0; pass < maxPasses; pass += 1) {
    times = new Float32Array(sampleCount);
    velocity = new Float32Array(sampleCount * 2);
    displacement = new Float32Array(sampleCount * 2);
    velocityX = cycleStartX;
    velocityY = cycleStartY;
    positionX = 0;
    positionY = 0;
    times[0] = 0;
    velocity[0] = velocityX;
    velocity[1] = velocityY;
    const plants = new Map<DriveInterval, PlantState>();

    for (let tick = 0; tick < tickCount; tick += 1) {
      const timeS = times[tick] ?? 0;
      const stepS = Math.min(step, durationS - timeS);
      if (!(stepS > MIN_STEP_S)) {
        times[tick + 1] = timeS;
        velocity[(tick + 1) * 2] = velocityX;
        velocity[(tick + 1) * 2 + 1] = velocityY;
        displacement[(tick + 1) * 2] = positionX;
        displacement[(tick + 1) * 2 + 1] = positionY;
        continue;
      }
      // Load one interval per foot. Overlapping windows would be malformed analysis data.
      const active = new Map<Foot, DriveInterval>();
      for (const interval of intervals) {
        const window = tickWindows.get(interval);
        if (window === undefined || tick < window.startTick || tick >= window.endTick) continue;
        if (!active.has(interval.foot)) active.set(interval.foot, interval);
      }
      for (const foot of FEET) {
        const interval = active.get(foot);
        if (interval === undefined) {
          for (const [candidate] of plants) {
            if (candidate.foot === foot && timeS >= candidate.endS) plants.delete(candidate);
          }
          continue;
        }
        if (plants.has(interval)) continue;
        for (const [candidate] of plants) {
          if (candidate.foot === foot) plants.delete(candidate);
        }
        const onsetTicks = interval.row === undefined
          ? 0
          : Math.ceil(Math.max(0, interval.row.onset) * tickRateHz - 1e-9);
        // The limb clock and the load window are the same half-open tick range, so the plant never
        // consumes a tick before its drive clock starts. A seam plant keeps its pre-cycle onset and
        // release fraction: `startTick` is negative and the elapsed share at the cycle start is
        // computed from that negative clock, not restarted at zero.
        const window = tickWindows.get(interval);
        const plantStartTick = window?.startTick ?? 0;
        const releaseTick = window?.endTick ?? plantStartTick + 1;
        plants.set(interval, {
          interval,
          openTimeS: Math.max(0, plantStartTick) / tickRateHz,
          enableTimeS: (plantStartTick + onsetTicks) / tickRateHz,
          releaseTimeS: releaseTick / tickRateHz,
          driveEnabled: false,
          direction: [0, 0],
          driveQuanta: 0,
          deliveredQuanta: 0,
        });
      }
      const activeStates = [...plants.values()];
      let impulseX = 0;
      let impulseY = 0;
      for (const state of activeStates) {
        const midpoint = timeS + stepS * 0.5;
        const yawTime = loop ? ((midpoint % durationS) + durationS) % durationS : Math.min(durationS, Math.max(0, midpoint));
        const yaw = interpolateScalar(series.rootYaw, series, yawTime);
        const impulse = stepPlant(state, timeS, stepS, yaw);
        impulseX += impulse[0];
        impulseY += impulse[1];
      }
      const previousX = velocityX;
      const previousY = velocityY;
      velocityX += impulseX / mass;
      velocityY += impulseY / mass;
      // CBL integrates position with the trapezoid rule over the tick.
      positionX += (previousX + velocityX) * 0.5 * stepS;
      positionY += (previousY + velocityY) * 0.5 * stepS;
      times[tick + 1] = timeS + stepS;
      velocity[(tick + 1) * 2] = velocityX;
      velocity[(tick + 1) * 2 + 1] = velocityY;
      displacement[(tick + 1) * 2] = positionX;
      displacement[(tick + 1) * 2 + 1] = positionY;
    }
    const drift = Math.hypot(velocityX - cycleStartX, velocityY - cycleStartY);
    if (!closeOrbit || drift <= CLOSED_ORBIT_TOLERANCE_MPS) break;
    cycleStartX = velocityX;
    cycleStartY = velocityY;
  }

  const last = sampleCount - 1;
  const cycleDisplacement: [number, number] = [
    displacement[last * 2] ?? 0,
    displacement[last * 2 + 1] ?? 0,
  ];
  const track: PreviewDriveTrack = {
    times,
    velocity,
    displacement,
    sampleCount,
    durationS,
    tickRateHz,
    loop,
    cycleDisplacement,
    initialVelocity: [cycleStartX, cycleStartY],
    finalVelocity: [velocityX, velocityY],
    maxSoleDriftM: 0,
    maxSpeedDeviationMps: 0,
  };
  track.maxSoleDriftM = measureTrackFootSlip(analysis, track);
  track.maxSpeedDeviationMps = measureSpeedDeviation(track);
  return track;
}

/** Sample the track at one cycle time; returns null when the track is malformed. */
export function samplePreviewDrive(track: PreviewDriveTrack, time: number): PreviewDriveSample | null {
  if (!(track.sampleCount > 1) || !(track.durationS > 0)) return null;
  const clamped = clamp(Number.isFinite(time) ? time : 0, 0, track.durationS);
  const raw = clamp(clamped * track.tickRateHz, 0, track.sampleCount - 1);
  const before = Math.floor(raw);
  const after = Math.min(track.sampleCount - 1, before + 1);
  const ratio = raw - before;
  const displacementX = (track.displacement[before * 2] ?? 0) +
    ((track.displacement[after * 2] ?? 0) - (track.displacement[before * 2] ?? 0)) * ratio;
  const displacementY = (track.displacement[before * 2 + 1] ?? 0) +
    ((track.displacement[after * 2 + 1] ?? 0) - (track.displacement[before * 2 + 1] ?? 0)) * ratio;
  const velocityX = (track.velocity[before * 2] ?? 0) +
    ((track.velocity[after * 2] ?? 0) - (track.velocity[before * 2] ?? 0)) * ratio;
  const velocityY = (track.velocity[before * 2 + 1] ?? 0) +
    ((track.velocity[after * 2 + 1] ?? 0) - (track.velocity[before * 2 + 1] ?? 0)) * ratio;
  if (!Number.isFinite(displacementX) || !Number.isFinite(displacementY)) return null;
  return {
    velocity: [velocityX, velocityY],
    displacement: [displacementX, displacementY],
  };
}

/** Body displacement between two cycle times, including the loop seam. */
export function previewDriveDisplacementBetween(
  track: PreviewDriveTrack,
  fromTime: number,
  toTime: number,
): [number, number] | null {
  const from = samplePreviewDrive(track, fromTime);
  const to = samplePreviewDrive(track, toTime);
  if (from === null || to === null) return null;
  let x = to.displacement[0] - from.displacement[0];
  let y = to.displacement[1] - from.displacement[1];
  if (track.loop && toTime < fromTime) {
    x += track.cycleDisplacement[0];
    y += track.cycleDisplacement[1];
  }
  return [x, y];
}

/** Largest horizontal drift of a planted sole from its own touchdown, m. */
function measureTrackFootSlip(analysis: AnalysisResult, track: PreviewDriveTrack): number {
  const series = analysis.series;
  let maxSlip = 0;
  for (const stance of logicalContacts(analysis.contacts)) {
    const positions = series.feet[stance.foot].position;
    for (const fragment of stance.fragments) {
      let baseX = 0;
      let baseY = 0;
      let hasBase = false;
      for (let index = fragment.startIndex; index <= fragment.endIndex; index += 1) {
        const timeS = series.times[index] ?? index / Math.max(1, series.sampleRate);
        const sample = samplePreviewDrive(track, timeS);
        if (sample === null) continue;
        const x = (positions[index * 3] ?? 0) + sample.displacement[0];
        const y = (positions[index * 3 + 1] ?? 0) + sample.displacement[1];
        if (!hasBase) {
          baseX = x;
          baseY = y;
          hasBase = true;
          continue;
        }
        maxSlip = Math.max(maxSlip, Math.hypot(x - baseX, y - baseY));
      }
    }
  }
  return maxSlip;
}

/**
 * Largest accumulated slip of the visible sole in the preview replay, m.
 *
 * The analysis keeps the packed sole points next to the probe. Adding the simulated body
 * displacement to each point and taking the smallest frame-to-frame travel gives the same
 * sole-slip quantity the analysis reports, so a row that pins the probe but lets the sole roll
 * cannot pass as still. Falls back to the calibrated probe when a fixture has no sole points.
 */
export function measurePreviewSoleSlipByFoot(
  analysis: AnalysisResult,
  track: PreviewDriveTrack,
): Record<Foot, number> {
  const maximum: Record<Foot, number> = { left: 0, right: 0 };
  for (const stance of logicalContacts(analysis.contacts)) {
    const series = analysis.series.feet[stance.foot];
    const points = series.solePoints;
    const pointCount = Math.max(1, series.solePointCount ?? 1);
    const positions = points ?? series.position;
    const packedStride = points === undefined ? 3 : pointCount * 3;
    for (const fragment of stance.fragments) {
      let previousSole: Float32Array | null = null;
      let previousDisplacement: [number, number] = [0, 0];
      let distance = 0;
      for (let index = fragment.startIndex; index <= fragment.endIndex; index += 1) {
        const time = analysis.series.times[index] ?? 0;
        const sample = samplePreviewDrive(track, time);
        if (sample === null) continue;
        const current = positions.slice(index * packedStride, index * packedStride + pointCount * 3);
        if (previousSole !== null) {
          const bodyX = sample.displacement[0] - previousDisplacement[0];
          const bodyY = sample.displacement[1] - previousDisplacement[1];
          let smallest = Number.POSITIVE_INFINITY;
          for (let point = 0; point < pointCount; point += 1) {
            const base = point * 3;
            const deltaX = (current[base] ?? 0) - (previousSole[base] ?? 0) + bodyX;
            const deltaY = (current[base + 1] ?? 0) - (previousSole[base + 1] ?? 0) + bodyY;
            smallest = Math.min(smallest, Math.hypot(deltaX, deltaY));
          }
          if (Number.isFinite(smallest)) distance += smallest;
        }
        previousSole = current;
        previousDisplacement = [sample.displacement[0], sample.displacement[1]];
      }
      maximum[stance.foot] = Math.max(maximum[stance.foot] ?? 0, distance);
    }
  }
  return maximum;
}

/** Height band in which a probe is considered on the ground, m. */
const PROBE_CONTACT_BAND_M = 0.005;

/**
 * Largest world drift of a grounded foot probe from its touchdown pin, m.
 *
 * Touchdown projects the heel and toe probes straight down to fixed world points. At every
 * contact frame, a probe still inside the contact band must stay within this distance of its own
 * pin. A wrapped stance continues across the loop seam, so its head fragments use the next
 * cycle's body displacement; checking each fragment in isolation would forget the seam and make
 * the left leg look artificially better or worse.
 */
export function measurePreviewProbeSlipByFoot(
  analysis: AnalysisResult,
  track: PreviewDriveTrack,
  options: { primaryOnly?: boolean; supportOnly?: boolean } = {},
): Record<Foot, number> {
  const maximum: Record<Foot, number> = { left: 0, right: 0 };
  for (const stance of logicalContacts(analysis.contacts)) {
    const series = analysis.series.feet[stance.foot];
    const heel = series.heelProbe;
    const toe = series.toeProbe;
    if (heel === undefined || toe === undefined) continue;
    const otherFoot = stance.foot === "left" ? "right" : "left";
    const otherContact = analysis.series.feet[otherFoot].contact;
    let heelPin: [number, number] | null = null;
    let toePin: [number, number] | null = null;
    // Each probe is measured on its own; a rolling or yawing foot keeps one of them planted while
    // the other arcs. The stance is pinned when either probe stays put, so the smaller drift is the
    // quantity that a translational row can still control.
    let heelWorst = 0;
    let toeWorst = 0;
    for (const fragment of stance.fragments) {
      const wrapped = fragment.startTime < stance.anchor.startTime - 1e-6;
      for (let index = fragment.startIndex; index <= fragment.endIndex; index += 1) {
        // During double support the other limb is also driving; its impulse moves this planted
        // foot. That segment is not this limb's fit window. Measure only the single-support
        // phase, where this row alone is responsible for the pin.
        if (options.primaryOnly === true && otherContact[index] === 1) continue;
        const sample = samplePreviewDrive(track, analysis.series.times[index] ?? 0);
        if (sample === null) continue;
        const shiftX = wrapped ? track.cycleDisplacement[0] : 0;
        const shiftY = wrapped ? track.cycleDisplacement[1] : 0;
        const probes: Array<{ values: Float32Array; pin: [number, number] | null }> = [
          { values: heel, pin: heelPin },
          { values: toe, pin: toePin },
        ];
        const heelHeight = heel[index * 3 + 2] ?? 1;
        const toeHeight = toe[index * 3 + 2] ?? 1;
        for (const probe of probes) {
          const isHeel = probe.values === heel;
          if (options.supportOnly === true) {
            const isLower = isHeel ? heelHeight <= toeHeight : toeHeight < heelHeight;
            if (!isLower) {
              probe.pin = null;
              continue;
            }
          }
          const grounded = (probe.values[index * 3 + 2] ?? 1) <= PROBE_CONTACT_BAND_M;
          const x = (probe.values[index * 3] ?? 0) + sample.displacement[0] + shiftX;
          const y = (probe.values[index * 3 + 1] ?? 0) + sample.displacement[1] + shiftY;
          if (!grounded) {
            probe.pin = null;
            continue;
          }
          if (probe.pin === null) {
            probe.pin = [x, y];
          } else {
            const drift = Math.hypot(x - probe.pin[0], y - probe.pin[1]);
            if (isHeel) heelWorst = Math.max(heelWorst, drift);
            else toeWorst = Math.max(toeWorst, drift);
          }
        }
        heelPin = probes[0]!.pin;
        toePin = probes[1]!.pin;
      }
    }
    const planted = Math.min(heelWorst, toeWorst);
    maximum[stance.foot] = Math.max(maximum[stance.foot] ?? 0, planted);
  }
  return maximum;
}

/** Largest accumulated sole slip over both feet, m. */
export function measurePreviewSoleSlip(
  analysis: AnalysisResult,
  track: PreviewDriveTrack,
): number {
  const byFoot = measurePreviewSoleSlipByFoot(analysis, track);
  return Math.max(byFoot.left ?? 0, byFoot.right ?? 0);
}

/** Largest body-speed deviation from the cycle start, m/s. */
function measureSpeedDeviation(track: PreviewDriveTrack): number {
  const startX = track.velocity[0] ?? 0;
  const startY = track.velocity[1] ?? 0;
  let maxDeviation = 0;
  for (let index = 0; index < track.sampleCount; index += 1) {
    const x = track.velocity[index * 2] ?? startX;
    const y = track.velocity[index * 2 + 1] ?? startY;
    maxDeviation = Math.max(maxDeviation, Math.hypot(x - startX, y - startY));
  }
  return maxDeviation;
}

/**
 * Measured body velocity of a one-shot clip, world XY.
 *
 * A one-shot is not one treadmill, so its body motion is a vector at every sample, not a speed on
 * one axis. Each loaded foot supplies the velocity that would keep its grounded point still; in
 * double support both feet are planted and the body has to satisfy both, so their vectors are
 * averaged. Flight holds the velocity the body left with, because CBL has no air impulse. The
 * integral is the travel the authored rows must cover, including a curved entry.
 */
function buildOneShotBodyTrack(analysis: AnalysisResult): ReferenceBodyTrack | null {
  const series = analysis.series;
  const count = series.sampleCount;
  if (count < 2) return null;
  const velocity = new Float32Array(count * 2);
  const known = new Uint8Array(count);
  for (let index = 0; index < count; index += 1) {
    // Every loaded foot is planted, so the body has to satisfy all of them; their translation
    // vectors are averaged and flight holds the last one.
    let sumX = 0;
    let sumY = 0;
    let loaded = 0;
    for (const foot of FEET) {
      if (series.feet[foot].contact[index] !== 1) continue;
      const pivot = series.feet[foot].pivotVelocity;
      if (pivot === undefined) continue;
      const x = pivot[index * 2];
      const y = pivot[index * 2 + 1];
      if (x === undefined || y === undefined || !Number.isFinite(x) || !Number.isFinite(y)) continue;
      sumX -= x;
      sumY -= y;
      loaded += 1;
    }
    if (loaded === 0) continue;
    velocity[index * 2] = sumX / loaded;
    velocity[index * 2 + 1] = sumY / loaded;
    known[index] = 1;
  }
  const firstKnown = known.indexOf(1);
  if (firstKnown < 0) return null;
  let lastKnown = firstKnown;
  for (let index = 0; index < firstKnown; index += 1) {
    velocity[index * 2] = velocity[firstKnown * 2] ?? 0;
    velocity[index * 2 + 1] = velocity[firstKnown * 2 + 1] ?? 0;
  }
  for (let index = firstKnown + 1; index < count; index += 1) {
    if (known[index] === 1) {
      if (index > lastKnown + 1) {
        const fromX = velocity[lastKnown * 2] ?? 0;
        const fromY = velocity[lastKnown * 2 + 1] ?? 0;
        const toX = velocity[index * 2] ?? fromX;
        const toY = velocity[index * 2 + 1] ?? fromY;
        const span = index - lastKnown;
        for (let fill = lastKnown + 1; fill < index; fill += 1) {
          const ratio = (fill - lastKnown) / span;
          velocity[fill * 2] = fromX + (toX - fromX) * ratio;
          velocity[fill * 2 + 1] = fromY + (toY - fromY) * ratio;
        }
      }
      lastKnown = index;
      continue;
    }
    velocity[index * 2] = velocity[lastKnown * 2] ?? 0;
    velocity[index * 2 + 1] = velocity[lastKnown * 2 + 1] ?? 0;
  }
  const displacement = new Float32Array(count * 2);
  let x = 0;
  let y = 0;
  let previousX = velocity[0] ?? 0;
  let previousY = velocity[1] ?? 0;
  for (let index = 1; index < count; index += 1) {
    const vx = velocity[index * 2] ?? 0;
    const vy = velocity[index * 2 + 1] ?? 0;
    const step = (series.times[index] ?? index) - (series.times[index - 1] ?? index - 1);
    x += (previousX + vx) * 0.5 * step;
    y += (previousY + vy) * 0.5 * step;
    displacement[index * 2] = x;
    displacement[index * 2 + 1] = y;
    previousX = vx;
    previousY = vy;
  }
  return {
    times: series.times,
    velocity,
    displacement,
    sampleCount: count,
    durationS: series.times[count - 1] ?? 0,
    loop: false,
    cycleDisplacement: [x, y],
  };
}

/**
 * Build the measured body-ground motion the comparison ghost follows.
 *
 * The reference must follow the axis the authored rows use. A one-shot's shared ground is one
 * stance's pin, so relying on it alone scores a turning entry on the wrong axis; the caller may
 * pass the solved axis instead.
 */
export function buildReferenceBodyTrack(
  analysis: AnalysisResult,
  direction?: readonly [number, number] | null,
): ReferenceBodyTrack | null {
  // A turn in place rotates the body without translating it: the preview character and the ground
  // decals must stay put, and there is no reference displacement to score a row against.
  if (isInPlaceTurn(analysis)) return null;
  // A one-shot is a sequence of plants with its own body velocity vector; it is not a treadmill.
  if (analysis.loop.mode === "once" && analysis.rootMotionDetected === "in-place") {
    const oneShot = buildOneShotBodyTrack(analysis);
    if (oneShot !== null) return oneShot;
  }
  const series = analysis.series;
  if (series.sampleCount < 2) return null;
  const count = series.sampleCount;
  // Use the same pin-resolved ground as the generator; the analyzer's lower-probe estimate can
  // differ on a strafe, and the reference ghost must follow the rows' ground to expose real slip.
  const contactGround = resolveGroundVelocity(analysis) ?? analysis.groundVelocity ?? [0, 0];
  const contactTrack = buildContactBodyTrack(analysis, {
    ground: contactGround,
    direction: direction ?? null,
  });
  if (contactTrack !== null && contactTrack.peakSpeedMps > 0) {
    const last = (count - 1) * 2;
    return {
      times: contactTrack.times,
      velocity: contactTrack.velocity,
      displacement: contactTrack.displacement,
      sampleCount: count,
      durationS: series.times[count - 1] ?? 0,
      loop: analysis.loop.mode === "loop",
      cycleDisplacement: [
        contactTrack.displacement[last] ?? 0,
        contactTrack.displacement[last + 1] ?? 0,
      ],
    };
  }
  const hipsVelocity = series.hipsVelocity;
  const hipsPosition = series.hipsPosition;
  const useHips = hipsVelocity !== undefined && hasHorizontalMotion(hipsVelocity, count);
  const useRoot = !useHips && hasHorizontalMotion(series.rootVelocity, count);
  const ground = analysis.groundVelocity ?? resolveGroundVelocity(analysis) ?? [0, 0];
  const dt = series.sampleRate > 0 ? 1 / series.sampleRate : 0;
  const velocity = new Float32Array(count * 2);
  const displacement = new Float32Array(count * 2);
  let x = 0;
  let y = 0;
  let previousX = 0;
  let previousY = 0;
  for (let index = 0; index < count; index += 1) {
    let vx = 0;
    let vy = 0;
    if (useHips && hipsVelocity !== undefined) {
      vx = hipsVelocity[index * 3] ?? 0;
      vy = hipsVelocity[index * 3 + 1] ?? 0;
    } else if (hipsPosition !== undefined && dt > 0 && index < count - 1) {
      vx = ((hipsPosition[(index + 1) * 3] ?? 0) - (hipsPosition[index * 3] ?? 0)) / dt;
      vy = ((hipsPosition[(index + 1) * 3 + 1] ?? 0) - (hipsPosition[index * 3 + 1] ?? 0)) / dt;
    } else if (useRoot) {
      vx = series.rootVelocity[index * 3] ?? 0;
      vy = series.rootVelocity[index * 3 + 1] ?? 0;
    } else if (dt > 0 && index < count - 1) {
      vx = ((series.rootPosition[(index + 1) * 3] ?? 0) - (series.rootPosition[index * 3] ?? 0)) / dt;
      vy = ((series.rootPosition[(index + 1) * 3 + 1] ?? 0) - (series.rootPosition[index * 3 + 1] ?? 0)) / dt;
    }
    vx -= ground[0];
    vy -= ground[1];
    velocity[index * 2] = vx;
    velocity[index * 2 + 1] = vy;
    if (index > 0) {
      x += (previousX + vx) * 0.5 * dt;
      y += (previousY + vy) * 0.5 * dt;
    }
    displacement[index * 2] = x;
    displacement[index * 2 + 1] = y;
    previousX = vx;
    previousY = vy;
  }
  const durationS = series.times[count - 1] ?? 0;
  const last = (count - 1) * 2;
  return {
    times: series.times,
    velocity,
    displacement,
    sampleCount: count,
    durationS,
    loop: analysis.loop.mode === "loop",
    cycleDisplacement: [displacement[last] ?? 0, displacement[last + 1] ?? 0],
  };
}

/** Sample the measured body motion at one clip time. */
export function sampleReferenceBody(track: ReferenceBodyTrack, time: number): PreviewDriveSample | null {
  if (!(track.sampleCount > 1) || !(track.durationS > 0)) return null;
  const clamped = clamp(Number.isFinite(time) ? time : 0, 0, track.durationS);
  const raw = clamp(clamped * (track.sampleCount - 1) / track.durationS, 0, track.sampleCount - 1);
  const before = Math.floor(raw);
  const after = Math.min(track.sampleCount - 1, before + 1);
  const ratio = raw - before;
  const dx = (track.displacement[before * 2] ?? 0) +
    ((track.displacement[after * 2] ?? 0) - (track.displacement[before * 2] ?? 0)) * ratio;
  const dy = (track.displacement[before * 2 + 1] ?? 0) +
    ((track.displacement[after * 2 + 1] ?? 0) - (track.displacement[before * 2 + 1] ?? 0)) * ratio;
  const vx = (track.velocity[before * 2] ?? 0) +
    ((track.velocity[after * 2] ?? 0) - (track.velocity[before * 2] ?? 0)) * ratio;
  const vy = (track.velocity[before * 2 + 1] ?? 0) +
    ((track.velocity[after * 2 + 1] ?? 0) - (track.velocity[before * 2 + 1] ?? 0)) * ratio;
  return { velocity: [vx, vy], displacement: [dx, dy] };
}
